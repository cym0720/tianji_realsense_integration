"""Own the OpenRAIL whole-body observation resources, never motion."""
from contextlib import ExitStack
from dataclasses import replace
from multiprocessing import current_process
from threading import Event

from robot_integration.camera.manager import CameraManager
from robot_integration.information.whole_body_sync import WholeBodySynchronizer
from robot_integration.parameters.camera import load_settings
from robot_integration.timing.live_clock import ClockMonitor
from robot_integration.timing.ssh_clock import SSHClockSession


class _ClockSession(SSHClockSession):
    def __init__(self, stop):
        super().__init__()
        self._stop = stop

    def exchange(self, timeout_s=20):
        return super().exchange(timeout_s, cancelled=self._stop.is_set)


def start_whole_body(robot, config, stack: ExitStack):
    """Assemble in the worker, borrowing the robot's existing status reader."""
    if current_process().daemon:
        raise RuntimeError('Tianji whole_body requires the non-daemon OpenRAIL worker')
    if not config.get('camera_config'):
        raise ValueError('whole_body requires camera_config')
    settings = load_settings(config['camera_config'], profile=config.get('camera_profile'))
    if settings.roles is None:
        raise ValueError('whole_body requires explicit camera roles')
    names = settings.trial_names()
    if not all(c.enable_color and not c.depth.enabled for c in settings.cameras):
        raise ValueError('OpenRAIL whole_body currently requires the three-camera RGB profile')
    if settings.usb_recovery:
        raise ValueError('OpenRAIL whole_body must not enable USB recovery')
    settings = replace(settings, cameras=tuple(replace(camera, configure_free_run=False)
                                                for camera in settings.cameras))
    stop_clock = Event()
    clock = ClockMonitor(lambda: _ClockSession(stop_clock))
    cameras = CameraManager(settings)
    span = settings.max_camera_span_ms
    synchronizer = WholeBodySynchronizer(
        robot.status_reader, cameras, clock, cameras=names,
        max_age_ns=int(settings.whole_body_max_age_ms * 1e6),
        max_skew_ns=int(settings.whole_body_max_skew_ms * 1e6),
        max_camera_span_ns=None if span is None else int(span * 1e6),
    )
    def close_clock():
        stop_clock.set()
        clock.stop()

    stack.callback(close_clock)
    clock.start()
    stack.callback(cameras.stop)
    cameras.start()
    robot.attach_synchronized_observations(synchronizer, camera_roles=settings.roles)

"""One facade owning the telemetry connection, gripper views and optional cameras.

Lifecycle is explicit: ``connect()`` opens components in dependency order
(robot first, because both gripper views share its cache) and rolls
back in reverse on partial failure; ``close()`` runs the reverse order and is
idempotent. ``__del__`` is deliberately not implemented — garbage collection
cannot join threads reliably — a ``weakref.finalize`` hook only logs a warning
when a connected Rig is collected without ``close()``.

Time alignment follows the v1 receive-time basis documented in
docs/architecture/版本规划.md; ``get_observation()`` reuses ``ObservationSampler`` unchanged.
"""
from __future__ import annotations

import logging
import time
from collections.abc import Sequence
from dataclasses import dataclass
from types import MappingProxyType
from typing import Mapping, Protocol
import weakref

from .body.tianji.config import TianjiConfig
from .information.robot import ArmState, GripperState, same_telemetry_session
from .camera.manager import CameraManager
from .information.observation import Observation, ObservationSampler

logger = logging.getLogger(__name__)


class _Gripper(Protocol):
    """The gripper surface Rig relies on (DHGripper or a test fake)."""
    def connect(self) -> None: ...
    def close(self) -> None: ...
    def read_state(self) -> GripperState: ...
    def set_position(self, position_raw: int) -> None: ...
    def initialize(self, mode: str | None = None) -> None: ...
    def wait_for_initialization(self, timeout_s: float = 10.0,
                                poll_interval_s: float = 0.05) -> None: ...


def _warn_unreleased(class_name: str) -> None:
    logger.warning(
        "%s was garbage collected without close(); threads or the SDK "
        "connection may still be held — always close() or use a context manager",
        class_name,
    )


@dataclass(frozen=True)
class WholeBodyStatus:
    timestamp_ns: int
    arms: Mapping[str, ArmState]        # stale arms are omitted, see health
    grippers: Mapping[str, GripperState]
    health: Mapping[str, object]        # component health plus per-arm read errors
    read_only: bool


@dataclass(frozen=True)
class MoveResult:
    arms: Mapping[str, ArmState]        # arm -> ArmState at arrival
    grippers: Mapping[str, GripperState]  # read back after the move
    duration_s: float


class Rig:
    """Composes a robot status source, two gripper views and optional cameras.

    Construction never connects or moves anything; ``Rig`` takes ownership of
    the given components' lifecycles and they must not be closed separately.
    """

    def __init__(self, robot, grippers: Mapping[str, _Gripper],
                 cameras: CameraManager | None = None, *, read_only: bool = True):
        if set(grippers) != {"left", "right"}:
            raise ValueError("both left and right grippers are required")
        if type(read_only) is not bool:
            raise ValueError("read_only must be boolean")
        self.robot = robot
        self.grippers: dict[str, _Gripper] = dict(grippers)
        self.cameras = cameras
        self.read_only = read_only
        self._connected = False
        self._ever_connected = False
        self._sampler: ObservationSampler | None = None
        self._gripper_errors: dict[str, str] = {}
        self._finalizer: weakref.finalize | None = None

    @classmethod
    def create(cls, config: TianjiConfig, *, cameras_settings=None) -> "Rig":
        """Compatibility entry point. A writable request must not silently downgrade."""
        if not config.read_only:
            raise PermissionError("Writable Rig.create is retired; use a controller motion session")
        return cls.from_controller(config.ip, 5761, cameras_settings=cameras_settings,
                                   max_age_s=config.max_state_age_s, history_size=config.state_buffer_size,
                                   arms=config.arms)

    @classmethod
    def from_controller(cls, host: str, port: int, *, cameras_settings=None,
                        max_age_s: float = 1.0, history_size: int = 128,
                        arms: tuple[str, ...] = ("A", "B")) -> "Rig":
        """Read-only telemetry through the controller status service."""
        from .controller_client.adapter import RemoteGripper, RemoteRobot

        robot = RemoteRobot(host, port, max_age_s=max_age_s, history_size=history_size, arms=arms)
        cameras = CameraManager(cameras_settings) if cameras_settings is not None else None
        return cls(robot, {side: RemoteGripper(robot, side) for side in ('left', 'right')},
                   cameras, read_only=True)

    # ------------------------------------------------------------------ #
    # lifecycle
    # ------------------------------------------------------------------ #
    @property
    def connected(self) -> bool:
        return self._connected

    def connect(self) -> "Rig":
        if self._connected:
            raise RuntimeError("Rig already connected")
        self._ever_connected = True
        opened = []
        try:
            self.robot.connect()
            opened.append(self.robot)
            for side in sorted(self.grippers):
                self.grippers[side].connect()
                opened.append(self.grippers[side])
            if self.cameras is not None:
                self.cameras.start()
                opened.append(self.cameras)
        except BaseException:
            for component in reversed(opened):
                try:
                    component.close()
                except Exception:
                    logger.exception("rollback close failed for %s", type(component).__name__)
            raise
        self._connected = True
        self._finalizer = weakref.finalize(self, _warn_unreleased, type(self).__name__)
        return self

    def close(self) -> None:
        if not self._ever_connected:
            return
        first_error: BaseException | None = None
        # Release cameras and gripper views before their telemetry source.
        components = []
        if self.cameras is not None:
            components.append(self.cameras)
        components.extend(self.grippers[side] for side in sorted(self.grippers))
        components.append(self.robot)
        for component in components:
            try:
                component.close()
            except Exception as exc:
                if first_error is None:
                    first_error = exc
                logger.exception("close failed for %s", type(component).__name__)
        self._connected = False
        self._sampler = None
        if first_error is not None:
            # Keep the finalizer: something may still be open.
            raise first_error
        self._ever_connected = False  # a second close() is a no-op
        if self._finalizer is not None:
            self._finalizer.detach()
            self._finalizer = None

    def __enter__(self) -> "Rig":
        return self.connect()

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def _require_connected(self) -> None:
        if not self._connected:
            raise RuntimeError("Rig is not connected")

    def _require_writable(self) -> None:
        self._require_connected()
        if self.read_only:
            raise PermissionError("Rig is configured read-only")

    # ------------------------------------------------------------------ #
    # reads (gdk-style aggregation)
    # ------------------------------------------------------------------ #
    def get_joint_states(self) -> Mapping[str, ArmState]:
        """{arm: ArmState} for every configured arm; raises if feedback is stale."""
        self._require_connected()
        return MappingProxyType({arm: self.robot.get_state(arm) for arm in self.robot.config.arms})

    def _read_grippers(self) -> tuple[dict[str, GripperState], dict[str, str]]:
        states, errors = {}, {}
        for side, gripper in sorted(self.grippers.items()):
            try:
                states[side] = gripper.read_state()
            except Exception as exc:
                error = f"{type(exc).__name__}: {exc}"
                errors[side] = str(exc)
                if self._gripper_errors.get(side) != error:
                    logger.warning("gripper %s state unavailable: %s", side, error)
                    self._gripper_errors[side] = error
            else:
                if self._gripper_errors.pop(side, None) is not None:
                    logger.info("gripper %s state recovered", side)
        return states, errors

    def get_end_state(self) -> Mapping[str, GripperState]:
        """Return readable grippers; failures are logged and isolated by side."""
        self._require_connected()
        states, _ = self._read_grippers()
        return MappingProxyType(states)

    def get_whole_body_status(self) -> WholeBodyStatus:
        self._require_connected()
        arms: dict[str, ArmState] = {}
        health: dict[str, object] = dict(self.robot.get_health())
        if self.cameras is not None:
            health["cameras"] = self.cameras.get_health()
        for arm in self.robot.config.arms:
            try:
                arms[arm] = self.robot.get_state(arm)
            except TimeoutError as exc:
                health[f"arm.{arm}_error"] = str(exc)
        grippers, errors = self._read_grippers()
        health.update({f"gripper.{side}_error": error for side, error in errors.items()})
        if 'generation' in health:
            current = self.robot.get_health()
            if not same_telemetry_session(health, current):
                # Do not return a partial set from a superseded connection.
                arms.clear()
                grippers.clear()
                health.update(current)
                health['status_error'] = 'telemetry unavailable or changed during read'
        return WholeBodyStatus(
            timestamp_ns=time.monotonic_ns(),
            arms=MappingProxyType(arms),
            grippers=MappingProxyType(grippers),
            health=MappingProxyType(health),
            read_only=self.read_only,
        )

    def get_latest_image(self, name: str):
        """Latest cached frame of one camera; None when no frame arrived yet."""
        self._require_connected()
        if self.cameras is None:
            raise RuntimeError("cameras are not configured on this Rig")
        return self.cameras.latest_frame(name)

    def get_latest_frameset(self):
        """Reference-camera matched frame group, or None when not matchable."""
        self._require_connected()
        if self.cameras is None:
            raise RuntimeError("cameras are not configured on this Rig")
        return self.cameras.latest_frameset()

    def get_observation(self) -> Observation | None:
        """One aligned observation of cameras + both arms + both grippers."""
        self._require_connected()
        if self.cameras is None:
            raise RuntimeError("observation requires cameras")
        if self._sampler is None:
            self._sampler = ObservationSampler(self.robot, self.grippers, self.cameras)
        return self._sampler.sample()

    # ------------------------------------------------------------------ #
    # basic control (v1: position mode only)
    # ------------------------------------------------------------------ #
    def move(self, arms: Mapping[str, Sequence[float]] | None = None,
             grippers: Mapping[str, int] | None = None,
             timeout_s: float | None = None) -> MoveResult:
        """Issue gripper targets first, then the arm batch.

        Structural validation and position-mode preparation happen before any
        write; joint-limit checks live in ``move_arms`` and run after the
        gripper writes, so a limit rejection can leave the grippers moved.
        Gripper writes require initialized grippers (enforced by the driver).
        Command timing is not synchronized, and gripper readback does not
        by itself confirm that the fingers have reached their targets.
        """
        self._require_writable()
        if not arms and not grippers:
            raise ValueError("arm or gripper targets are required")
        arms = dict(arms or {})
        grippers = dict(grippers or {})
        for side in grippers:
            if side not in self.grippers:
                raise ValueError(f"unknown gripper {side!r}")
        for arm, values in arms.items():
            if arm not in self.robot.config.arms:
                raise ValueError(f"arm {arm!r} is not configured")
            if len(values) != 7:
                raise ValueError(f"arm {arm!r} target must contain seven joints")
        start = time.monotonic()
        if arms:
            for arm in arms:
                if self.robot.get_state(arm).mode != 1:
                    self.robot.prepare_position_mode(arm)
        gripper_states: dict[str, GripperState] = {}
        if grippers:
            for side in sorted(grippers):
                self.grippers[side].set_position(grippers[side])
        arm_states: dict[str, ArmState] = {}
        if arms:
            arm_states = dict(self.robot.move_arms(arms, timeout_s=timeout_s))
        if grippers:
            gripper_states = {side: self.grippers[side].read_state() for side in sorted(grippers)}
        return MoveResult(MappingProxyType(arm_states), MappingProxyType(gripper_states),
                          time.monotonic() - start)

    def stop(self) -> None:
        """Soft-stop the configured arms.

        Legacy injected backends only. Controller telemetry rejects this call;
        neither this API nor disconnecting is an emergency stop.
        """
        self._require_connected()
        self.robot.soft_stop()

    def initialize_grippers(self, mode: str = "home", timeout_s: float = 15.0) -> Mapping[str, GripperState]:
        """Home the grippers one side at a time; fingers must be clear first."""
        self._require_writable()
        states: dict[str, GripperState] = {}
        for side in sorted(self.grippers):
            gripper = self.grippers[side]
            gripper.initialize(mode)
            gripper.wait_for_initialization(timeout_s=timeout_s)
            states[side] = gripper.read_state()
        return MappingProxyType(states)

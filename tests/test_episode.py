from dataclasses import replace
from pathlib import Path
import sqlite3
import subprocess
import sys

import numpy as np
import pytest

from robot_integration.information.camera import Frame, FrameSet
from robot_integration.information.episode import Episode, verify
from robot_integration.information.openrail_observation import openrail_observation
from robot_integration.information.whole_body_sync import SyncResult, TimingPoint, WholeBodyObservation
from robot_integration.parameters.camera import load_settings
from test_whole_body_sync import snapshot


def observation():
    t = 2_000_000_000
    frames = {n: Frame(n, np.zeros((2, 2, 3), dtype=np.uint8), 1, 3., 'hardware_clock', t, 1)
              for n in ('head', 'hand_left', 'hand_right')}
    snapshot_row = snapshot(1, t-100_000_000)
    timing = {f'{prefix}.{name}': TimingPoint(t, t, t, 0, 'offline', 1) for prefix, names in
              (('arm', ('left', 'right')), ('gripper', ('left', 'right')), ('camera', frames)) for name in names}
    return WholeBodyObservation(FrameSet('head', frames, {}),
                                {k: v for k, v in snapshot_row.arms.items() if v is not None},
                                {k: v for k, v in snapshot_row.grippers.items() if v is not None},
                                t, timing, 1, 1, 1, 0)


def test_episode_saves_synchronized_inputs_outputs_and_rejections(tmp_path):
    obs = observation()
    reused = replace(obs, timing=dict(obs.timing, **{'camera.hand_left': replace(obs.timing['camera.hand_left'], reused=True)}))
    assert openrail_observation(reused) is None
    path = tmp_path / 'episode'
    with Episode(path, software_version='test-commit', camera_parameters={'head': {'source': 'offline'}}) as ep:
        assert ep.record(SyncResult(reused)) is None
        sample = ep.record(SyncResult(obs))
        assert sample == 1 and ep.record(SyncResult(obs)) is None
        def policy(inputs, request):
            assert inputs['ref_timestamp'] == obs.reference_time_ns
            assert request == {'prompt': 'offline'} and inputs['cam.head'].shape == (2, 2, 3)
            return {'actions': inputs['obs.state'].reshape(1, 16)}
        assert ep.infer(sample, policy, model='mock-v1', request={'prompt': 'offline'})['actions'].shape == (1, 16)
    report = verify(path)
    assert report['usable'] and report['samples'] == report['inference_complete'] == 1
    assert report['rejected'] == 2
    with sqlite3.connect(path/'episode.sqlite3') as db:
        db.execute("UPDATE samples SET payload=X'00'")
    with pytest.raises(ValueError, match='SHA256'):
        verify(path)


def test_deployed_camera_yaml_maps_pixels_and_timing_to_openrail_roles(tmp_path):
    settings = load_settings(Path(__file__).resolve().parents[1] / 'configs/cameras/cameras.tianji.yaml')
    obs = observation()
    names = dict(zip(('head', 'hand_left', 'hand_right'), settings.trial_names()))
    frames, timing = {}, {k: v for k, v in obs.timing.items() if not k.startswith('camera.')}
    for i, (role, device) in enumerate(names.items(), 1):
        frames[device] = replace(obs.cameras.frames[role], camera=device, image=np.full((2, 2, 3), i, np.uint8))
        timing['camera.'+device] = replace(obs.timing['camera.'+role], frame_number=i)
    deployed = replace(obs, cameras=FrameSet(names['head'], dict(reversed(tuple(frames.items()))), {}), timing=timing)
    with pytest.raises(ValueError, match='camera roles'):
        openrail_observation(deployed)
    mapped = openrail_observation(deployed, camera_roles=settings.roles)
    for i, role in enumerate(names, 1):
        assert np.all(mapped['cam.'+role] == i)
    path = tmp_path / 'field-episode'
    with Episode(path, software_version='offline', camera_parameters={'profile': 'color'}, camera_roles=settings.roles) as ep:
        ep.record(SyncResult(deployed))
    assert verify(path)['metadata']['camera_bindings'] == names
    with sqlite3.connect(path/'episode.sqlite3') as db:
        import json
        evidence = json.loads(db.execute('SELECT timing FROM samples').fetchone()[0])
    assert [evidence['timing']['camera.'+role]['frame_number'] for role in names] == [1, 2, 3]


def test_live_inference_does_not_decode_or_run_on_rejected_input(tmp_path, monkeypatch):
    from robot_integration.information import episode

    def no_decode(*args):
        pytest.fail('live inference read a persisted BLOB')

    sample = SyncResult(observation())
    path = tmp_path / 'live'
    calls = []
    with Episode(path, software_version='v', camera_parameters={'source': 'mock'}) as ep:
        def policy(inputs, request):
            calls.append(inputs['ref_timestamp'])
            assert request == {'prompt': 'test'}
            assert not inputs['cam.head'].flags.writeable
            assert ep.db.execute('SELECT count(*) FROM samples').fetchone() == (1,)
            return {'actions': inputs['obs.state'].reshape(1, 16)}

        with monkeypatch.context() as m:
            m.setattr(episode, '_decode', no_decode)
            assert ep.record_and_infer(SyncResult(None, ('clock_stale',)), policy, model='mock') == (None, None)
            sample_id, result = ep.record_and_infer(sample, policy, model='mock', request={'prompt': 'test'})
            assert sample_id == 1
            assert result['actions'].shape == (1, 16)
            assert ep.record_and_infer(sample, policy, model='mock') == (None, None)
    report = verify(path)
    assert report['inference_complete'] == 1 and report['rejected'] == 2
    assert calls == [sample.observation.reference_time_ns]


def test_live_inference_failure_is_not_publishable(tmp_path):
    path = tmp_path / 'live-failed'
    def backend(*_):
        raise TimeoutError('mock backend')
    with Episode(path, software_version='v', camera_parameters={'source': 'mock'}) as ep:
        with pytest.raises(TimeoutError):
            ep.record_and_infer(SyncResult(observation()), backend, model='mock')
    report = verify(path)
    assert report['samples'] == report['inference_failed'] == 1
    assert report['lifecycle'] == 'aborted' and not report['usable']


def test_episode_exception_and_abrupt_exit_never_publish(tmp_path):
    failed = tmp_path/'failed'
    with pytest.raises(TimeoutError), Episode(failed, software_version='v', camera_parameters={'source': 'mock'}) as ep:
        sample = ep.record(SyncResult(observation()))
        def fail(*args):
            raise TimeoutError('backend timeout')
        ep.infer(sample, fail, model='mock')
    assert verify(failed)['inference_failed'] == 1
    assert verify(failed)['lifecycle'] == 'aborted'
    interrupted = tmp_path/'interrupted'
    subprocess.run([sys.executable, '-c', 'import os,sys; from robot_integration.information.episode import Episode; '
                    'Episode(sys.argv[1], software_version="v", camera_parameters={"source":"mock"}); os._exit(7)',
                    str(interrupted)], timeout=10, check=False)
    report = verify(interrupted)
    assert report['lifecycle'] == 'open' and not report['usable']

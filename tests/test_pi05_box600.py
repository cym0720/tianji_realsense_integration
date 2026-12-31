import numpy as np
import pytest

from adapters.openrail.pi05_box600 import make_input, decode, load_contract, load_reset


def cfg():
    return {'camera': dict(mode='crop', top=37, source='fixture'),
            'joints': dict(source='fixture', signs=[-1]+[1]*13, zeros_rad=[.1]+[0]*13,
                           limits_rad=[[-2.,2.]]*14, jump_rad=[.2]*14),
            'grippers': {s: dict(source='fixture', raw=[100,900], meters=m)
                         for s,m in [('left',[0.,.08]),('right',[.08,0.])]}}


def test_mapping_and_diagnostics():
    c = load_contract(cfg())
    img = np.broadcast_to(np.arange(480,dtype=np.uint8)[:,None,None],(480,640,3))
    obs = {'obs.state': np.r_[.3,np.zeros(13),.3,.3], **{'cam.'+r:img for r in ('head','hand_left','hand_right')}}
    state, rgb = make_input(obs,c)
    assert state.tolist() == pytest.approx([-.2]+[0]*13+[.02,.06])
    assert rgb.shape == (3,360,640,3) and (rgb[:,0] == 37).all()
    raw = np.tile(state,(50,1)); raw[2,3] = 2.1; raw[3,14] = .15
    converted, report = decode(raw, state, c)
    assert report['first_delta_rad'][0] == pytest.approx(0)
    assert converted[0,0] == pytest.approx(.3)
    assert converted[0,14:] == pytest.approx([300,300])
    assert np.isnan(converted[3,14])
    assert report['joint_limit_violations'] == [[2,3]]
    assert report['joint_jump_flags'] == [[2,3],[3,3]]


def test_native_rgb_passes_through_without_crop_or_resize():
    c = cfg()
    c['camera'] = dict(mode='native_640x360', source='fixture')
    contract = load_contract(c)
    rgb = np.arange(360*640*3, dtype=np.uint8).reshape(360, 640, 3)
    obs = {'obs.state': np.r_[np.zeros(14), .3, .3],
           **{'cam.'+role: rgb + i for i, role in enumerate(('head', 'hand_left', 'hand_right'))}}
    _, images = make_input(obs, contract)
    for i in range(3):
        np.testing.assert_array_equal(images[i], rgb+i)
    obs['cam.head'] = np.zeros((480, 640, 3), dtype=np.uint8)
    with pytest.raises(ValueError, match='head'):
        make_input(obs, contract)


def test_no_unverified_grippers_or_camera_rules():
    c = cfg(); del c['grippers']['right']
    with pytest.raises(ValueError,match='gripper'):
        load_contract(c)
    c = cfg(); del c['camera']['source']
    with pytest.raises(ValueError,match='camera'):
        load_contract(c)


def test_readonly_exchange_preserves_same_inputs_and_outputs(tmp_path):
    import json
    import subprocess
    import sys
    import time
    from types import SimpleNamespace
    from adapters.openrail.pi05_box600 import run

    # Exercise the package wire format using an offline protocol fixture.
    child = ('import sys; i=sys.stdin.buffer; face, seed=i.readline().split(); '
             'assert face==b"F5" and seed==b"42"; s=i.read(64); '
             'assert len(i.read(3*360*640*3))==3*360*640*3; '
             'sys.stdout.buffer.write(s*50); sys.stdout.buffer.flush()')
    stamp = time.monotonic_ns()
    obs = {'ref_timestamp':stamp,'obs.state':np.r_[np.zeros(14),.3,.3], 'obs.velocity':np.zeros(14),
           'readonly_evidence': {'timing': {'camera.head': {'reused': False}}},
           **{'cam.'+r:np.zeros((480,640,3),np.uint8) for r in ('head','hand_left','hand_right')}}
    proxy = SimpleNamespace(retrieve_observation=lambda:obs)
    with subprocess.Popen([sys.executable,'-c',child],stdin=subprocess.PIPE,stdout=subprocess.PIPE) as p:
        run(proxy,p,load_contract(cfg()),tmp_path,1,42,5)
        assert p.wait(timeout=5) == 0
    record = json.loads((tmp_path/'records.jsonl').read_text())
    with np.load(tmp_path/(record['file_prefix']+'.input.npz')) as a, np.load(tmp_path/(record['file_prefix']+'.output.npz')) as b:
        assert int(a['ref_timestamp_ns']) == int(b['ref_timestamp_ns']) == record['ref_timestamp_ns'] == stamp
        np.testing.assert_array_equal(b['model_output'],np.tile(a['state'],(50,1)))
    assert abs(record['first_delta_rad'][0]) < 1e-8


def test_reset_uses_first_control_sample_not_qpos(tmp_path):
    import json
    (tmp_path/'meta.json').write_text(json.dumps({'schema':'marvin-manual-v1','arms':['L','R'],
                           'actuators':[f'a{i}_{s}' for s in 'LR' for i in range(1,8)]}))
    np.savez(tmp_path/'trajectory.npz',time=[0,.1,.2],ctrl=np.arange(32).reshape(2,16),qpos=np.zeros((3,33)))
    assert load_reset(tmp_path)['joints_rad'] == list(range(14))

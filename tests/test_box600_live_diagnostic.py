import json
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest

from adapters.openrail.box600_live_diagnostic import LABEL, TIMING, diagnostic_input, exchange
from adapters.openrail.box600_reset_preview import preview, render
from pathlib import Path


def test_readonly_wire_and_separate_preview(tmp_path):
    cfg = json.loads((Path(__file__).resolve().parents[1]/'configs/robots/tianji/box600-diagnostic.json').read_text())
    spec = dict(width=640, height=360, fps=30, format='format.rgb8')
    roles = ('head', 'hand_left', 'hand_right')
    evidence = dict(timing={k: dict(reused=False) for k in TIMING},
                    active_profiles={r: dict(color=spec) for r in roles})
    stamp = time.monotonic_ns()
    obs = {'ref_timestamp': stamp, 'readonly_evidence': evidence, 'obs.state': np.r_[np.arange(14)/10, .33, .77],
           'obs.velocity': np.zeros(14), **{'cam.'+r: np.full((360,640,3), i, np.uint8) for i,r in enumerate(roles)}}
    wire = ('import sys; i=sys.stdin.buffer; assert i.readline()==b"F5 200002000\\n"; '
            's=i.read(64); assert len(i.read(2073600))==2073600; sys.stdout.buffer.write(s*50)')
    with subprocess.Popen([sys.executable,'-c',wire],stdin=subprocess.PIPE,stdout=subprocess.PIPE) as child:
        exchange(SimpleNamespace(retrieve_observation=lambda:obs), child, cfg, tmp_path, 1, 3)
    rec = json.loads((tmp_path/'records.jsonl').read_text())
    assert rec['label'] == LABEL and rec['executable'] is False
    evidence['timing']['camera.head']['reused'] = True
    with pytest.raises(ValueError, match='reused'):
        diagnostic_input(obs, cfg)
    with np.load(tmp_path/(rec['file_prefix']+'.input.npz')) as a:
        assert a['state'][-2:] == pytest.approx([.095,.095])
        assert a['openrail_state'][-2:] == pytest.approx([.33,.77])
    t = tmp_path/'trajectory'; t.mkdir()
    (t/'meta.json').write_text(json.dumps(dict(schema='marvin-manual-v1', arms=['L','R'], units='rad',
        actuators=[f'a{i}_{side}' for side in 'LR' for i in range(1,8)])))
    ctrl = np.zeros((1,16)); ctrl[0,7] = 1.5
    np.savez(t/'trajectory.npz', time=[0.,1.], ctrl=ctrl)
    ini = tmp_path/'robot.ini'
    ini.write_text(''.join(f'[R.A{a}.L{j}.BASIC]\nLimitNeg=-60\nLimitPos=60\n' for a in range(2) for j in range(7)))
    result = preview(t, ini, tmp_path)
    assert result['executable'] is False and result['observation_timestamp_ns'] == stamp
    assert len(result['axes']) == 14 and result['axes'][7]['axis'] == 'RJ1'
    assert result['axes'][7]['direct_numeric_limit_check'] is False
    page = render(result)
    assert '不可执行' in page and '<button' not in page and '<script' not in page

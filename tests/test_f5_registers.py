import os
from pathlib import Path
import numpy as np
import pytest
from adapters.openrail.box600_field import BUNDLE,field_contract
from adapters.openrail.pi05_box600 import decode,load_contract


def test_wire_rounding():
    from test_box600_scheduler_backend import fixture
    cfg,_=fixture()
    for g in cfg['grippers'].values(): g.update(raw=[0,1000],meters=[0,.095])
    a=np.zeros((50,16))
    a[0,14]=np.nextafter(np.float32(.095),np.float32(np.inf))
    a[1,14]=np.nextafter(np.float32(a[0,14]),np.float32(np.inf))
    a[2,15]=.095001
    a[3,14]=-.000001
    out,check=decode(a,np.zeros(16),load_contract(cfg))
    assert out[0,14]==1000 and check['gripper_uncalibrated_targets']==[[1,0],[2,1],[3,0]]


def test_real_f5_responses():
    root=Path(os.environ.get('F5_BUNDLE',BUNDLE))
    if not root.is_dir(): pytest.skip('MD recorded responses not mounted')
    contract=load_contract(field_contract((root/'live-box600.MHbEW50V/robot.live.ini').read_bytes()))
    counts=[]
    for p in sorted((root/'live-F5-verify-20261231-174745').glob('*.response.bin')):
        a=np.fromfile(p,dtype='<f4').reshape(50,16)
        counts.append(int((a[:,14:].astype(float)>.095).sum()))
        out,checks=decode(a,a[0],contract)
        assert not checks['gripper_uncalibrated_targets'] and np.all((out[:,14:]>=0)&(out[:,14:]<=1000))
    assert counts==[16,2,4]
    print('wire beyond nominal -> rejected',counts,'-> [0, 0, 0]')

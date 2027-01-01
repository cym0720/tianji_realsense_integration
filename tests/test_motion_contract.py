import pytest
import numpy as np
from adapters.openrail.motion_limits import settings,checked_profiles,bounds
from adapters.openrail.tianji_reset import route
from types import SimpleNamespace as NS


def test_rolling_does_not_use_the_legacy_policy_cap():
    cfg = settings()
    del cfg['policy']
    axes = [(180,450)]*14
    assert checked_profiles(cfg, axes, reset_only=True) == {'reset':cfg['reset']}
    cfg['reset']['speed_deg_s'] = 6
    with pytest.raises(ValueError, match='reset'):
        checked_profiles(cfg, axes, reset_only=True)


def test_contract_and_long_profile():
    cfg=settings();axes=[(180,450)]*4+[(180,900)]*10
    profiles=checked_profiles(cfg,axes)
    m=NS(bounds={k:bounds(v) for k,v in profiles.items()},_MIN_SEND_INTERVAL_S=.04)
    p=dict(mapping_source='fixture',limits_source='fixture',route_source='fixture',lower_rad=[-3]*14,upper_rad=[3]*14,start_rad=[-2.67]*14,start_tolerance_rad=[0]*14,waypoints_rad=[],target_rad=[1.855]*14,durations_s=[100.])
    with pytest.raises(ValueError,match='RPC'):route(p,np.array(p['start_rad']),m)
    ts,qs=route(p,np.array(p['start_rad']),m,asynchronous=True)[0]
    assert len(ts)==2001 and np.max(np.degrees(np.diff(qs,axis=0))/.05)<4
    p['durations_s']=[95.]
    with pytest.raises(ValueError):route(p,np.array(p['start_rad']),m,asynchronous=True)
    for mode in ('policy','reset'):
        for name,bad in [('speed_deg_s',10),('accel_deg_s2',8),('speed_deg_s',float('nan'))]:
            c=settings();c[mode][name]=bad
            with pytest.raises(ValueError):checked_profiles(c,axes)
    cfg['service']['speed_percent']=7
    with pytest.raises(ValueError):checked_profiles(cfg,axes)

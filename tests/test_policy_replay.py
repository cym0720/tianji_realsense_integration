import numpy as np
import pytest
from robot_integration.motion.policy_replay import plan_joint_replay


def test_replay_scales_time_and_keeps_sampled_limits():
    p=plan_joint_replay([0.],[[.3],[.1],[.2]],raw_fps=25,speed=1,period_s=.04,
                        velocity_limit=.4,acceleration_limit=.8,lower=[-1],upper=[1])
    np.testing.assert_allclose(p.positions_rad[[0,-1],0],[0,.2])
    v=np.diff(p.positions_rad[:,0])/.04
    a=np.diff(np.r_[0,v,0])/.04
    assert max(abs(v)) <= .4+1e-9
    assert max(abs(a)) <= .8+1e-9
    assert p.speed_scale>1


def test_replay_rejects_invalid_inputs_and_spline_overshoot():
    kw=dict(raw_fps=25,speed=1,period_s=.04,velocity_limit=1,acceleration_limit=2,lower=[-1],upper=[1])
    with pytest.raises(ValueError): plan_joint_replay([0],[[1.1]],**kw)
    with pytest.raises(ValueError): plan_joint_replay([0],[[float('nan')]],**kw)
    with pytest.raises(ValueError): plan_joint_replay([0],[[.2]],**{**kw,'velocity_limit':0})


def test_runtime_profile_must_fit_actual_service_envelope():
    from robot_integration.motion.recorded_policy_replay import check_profile
    check_profile(1.,2.,1.01,2.08)
    for v,a in [(1.1,2.),(1.,2.1),(float('nan'),1.),(1.,0.)]:
        with pytest.raises(ValueError,match='controller envelope'):
            check_profile(v,a,1.01,2.08)

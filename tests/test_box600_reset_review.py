import numpy as np
import pytest

from adapters.openrail.box600_reset_review import reviewed_route


def fixture():
    report = {'preset': {'sha256': 'a'*64, 'joints_rad': [.1]*14},
              'controller_limit_sha256': 'b'*64, 'observation_timestamp_ns': 100,
              'feedback_kind': 'live',
              'axes': [dict(axis=str(i), current_rad=.01, limit_min_rad=-1, limit_max_rad=1)
                       for i in range(14)]}
    mapping = {'source': 'offline fixture', 'source_order': list(range(14)),
               'signs': [1]*14, 'zeros_rad': [0]*14}
    review = {'source': 'offline fixture', 'preset_sha256': 'a'*64,
              'controller_limit_sha256': 'b'*64, 'mapping_sha256': 'c'*64,
              'start_rad': [0]*14, 'start_tolerance_rad': [.02]*14,
              'target_rad': [.1]*14, 'waypoints_rad': [[.03]*14],
              'segment_duration_s': 1., 'fps': 10}
    return report, mapping, review


def test_reviewed_interpolation_starts_at_fresh_pose_and_passes_waypoint():
    result = reviewed_route(*fixture(), mapping_sha256='c'*64, now_ns=110)
    assert not result['executable']
    first, second = result['segments']
    np.testing.assert_allclose(first['joint_samples_rad'][0], [.01]*14)
    np.testing.assert_allclose(first['joint_samples_rad'][-1], [.03]*14)
    np.testing.assert_allclose(second['joint_samples_rad'][0], [.03]*14)
    np.testing.assert_allclose(second['joint_samples_rad'][-1], [.1]*14)


@pytest.mark.parametrize('failure,message', [('stale','fresh dual-arm'), ('snapshot','fresh dual-arm'),
    ('different limits','controller_limit_sha256'), ('wrong start','starting corridor'),
    ('wrong target','reviewed target'), ('outside waypoint','outside installed limits'), ('missing review','missing path review')])
def test_review_gate_fails_closed(failure, message):
    report, mapping, review = fixture()
    now = 110
    if failure == 'stale': now += 300_000_000
    if failure == 'snapshot': report['feedback_kind'] = 'saved'
    if failure == 'different limits': report['controller_limit_sha256'] = 'd'*64
    if failure == 'wrong start': report['axes'][0]['current_rad'] = .021
    if failure == 'wrong target': review['target_rad'][0] = .101
    if failure == 'outside waypoint': review['waypoints_rad'][0][0] = 1.001
    if failure == 'missing review': review = None
    with pytest.raises(ValueError, match=message):
        reviewed_route(report, mapping, review, mapping_sha256='c'*64, now_ns=now)

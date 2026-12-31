import numpy as np
import pytest

from adapters.openrail.box600_reset_review import review


def test_unmapped_reference_cannot_pass_limits():
    result = review({'joints_rad': [1] * 14}, [0] * 14, [[-2, 2]] * 14, None)
    assert not result['executable']
    assert result['axes'][0]['controller_target_rad'] is None
    assert result['axes'][0]['target_in_limits'] is None


def test_mapping_and_limits_are_only_preview():
    mapping = {'source': 'unit test', 'source_order': list(range(13, -1, -1)),
               'signs': [-1] * 14, 'zeros_rad': [.25] * 14}
    result = review({'joints_rad': list(range(14))}, np.zeros(14), [[-2, 2]] * 14, mapping)
    assert result['axes'][0]['controller_target_rad'] == -12.75
    assert result['axes'][0]['target_in_limits'] is False
    assert result['axes'][-1]['delta_rad'] == .25
    assert not result['executable']


def test_malformed_feedback_is_rejected():
    with pytest.raises(ValueError, match='finite'):
        review({'joints_rad': [1] * 14}, [float('nan')] * 14, [[-2, 2]] * 14, None)

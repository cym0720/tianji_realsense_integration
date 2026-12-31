import io
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest

from adapters.openrail import box600_scheduler_backend as backend
from adapters.openrail.box600_openrail_request import Box600OpenRAILRequest
from adapters.openrail.box600_reset_plan import plan
from test_box600_scheduler_backend import fixture


def test_request_publication_and_timeout(monkeypatch):
    now = [10_000_000_000]
    monkeypatch.setattr(backend.time, 'monotonic_ns', lambda: now[0])
    config, frame = fixture()
    server = SimpleNamespace(stdin=io.BytesIO(), stdout=None)
    model = backend.Box600SchedulerBackend(config, server)
    bridge = Box600OpenRAILRequest(model)
    raw = np.tile(np.array([.01] * 14 + [.02, .02], dtype='<f4'), (50, 1))
    monkeypatch.setattr(backend, 'read_exact', lambda *_: raw.tobytes())

    def request():
        frame['ref_timestamp'] = now[0]
        envelope = dict(type='vla_obs', ref_timestamp=now[0], loc_timestamp=1.)
        return bridge.request(frame, envelope, seed=1, timeout_ms=600)

    accepted = []
    assert bridge.publish(request(), accepted.append)
    assert accepted[0]['data']['pred_action'].shape == (50, 16)
    now[0] += 1
    late = request()
    now[0] += 501_000_000
    assert not bridge.publish(late, accepted.append)
    pending = request()
    bridge.invalidate()
    assert not bridge.publish(pending, accepted.append)
    assert len(accepted) == 1
    with pytest.raises(ValueError, match='same observation'):
        bridge.request(frame, dict(type='vla_obs', ref_timestamp=0), seed=1, timeout_ms=600)


def test_reset_plan_mapping_and_limits():
    report: dict[str, Any] = dict(axes=[dict(axis=str(k), current_rad=0., limit_min_rad=-1., limit_max_rad=1.) for k in range(14)],
                  preset={'joints_rad': [.1]*13+[.4]}, controller_limit_sha256='fixture', observation_timestamp_ns=1)
    mapping = dict(source='test only', source_order=list(reversed(range(14))), signs=[1]*13+[-1], zeros_rad=[0]*13+[.1])
    result = plan(report, mapping, 1., 10)
    assert result['executable'] is False
    np.testing.assert_allclose(result['joint_samples_rad'][0], [0]*14)
    np.testing.assert_allclose(result['joint_samples_rad'][-1], [-.3]+[.1]*13)
    assert len(result['time_s']) == 11
    report['axes'][0]['limit_min_rad'] = -.2
    with pytest.raises(ValueError, match='outside'):
        plan(report, mapping, 1., 10)
    with pytest.raises(ValueError, match='mapping source'):
        plan(report, {}, 1., 10)

from types import SimpleNamespace as NS
from robot_integration.diagnostics.observe_window import ObserveWindow


def test_poll_and_reuse_are_distinct_from_valid_frames():
    times = iter((0,1,2,3,4))
    stats = ObserveWindow(4,lambda:next(times))
    stats.record(NS(observation=None,reasons=['camera_frameset_missing']))
    for i,frame in enumerate([10,10,12]):
        point = NS(reused=i==1,generation=1,data_epoch=1,frame_number=frame)
        result = stats.record(NS(observation=NS(business_valid=i!=1,timing={'camera.head':point})))
    assert result['counts'] == {'poll:camera_frameset_missing':1,'evaluated':3,'accepted':2,'reuse:camera.head':1}
    assert result['frame_span'] == {'camera.head':3} and result['distinct'] == {'camera.head':2}

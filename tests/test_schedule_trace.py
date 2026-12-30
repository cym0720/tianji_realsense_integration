import io

from robot_integration.timing.schedule_trace import summarize_trace


def test_schedule_report_distinguishes_queue_guard_and_socket_write():
    trace = io.StringIO('''# overwritten=3
event,at_us,duration_us,generation,id,sequence
request_enqueued,1000,0,1,1,0
request_dequeued,1200,200,1,1,0
reply_accepted,1250,0,1,1,0
reply_queued,1300,0,1,1,0
reply_socket_written,1800,0,1,1,0
request_enqueued,2000,0,2,1,0
request_dequeued,103000,101000,2,1,0
dispatch_expired,103001,101000,2,1,0
sdk_queue_expired,200000,0,2,2,1
drag_tick,201000,7000,0,0,0
''')
    report = summarize_trace(trace)
    assert report['overwritten'] == 3
    assert report['counts']['dispatch_expired'] == 1
    assert report['counts']['sdk_queue_expired'] == 1
    assert report['duration_us']['request_dequeued']['max'] == 101000
    assert report['duration_us']['request_dequeued']['p50'] == 50600
    assert report['duration_us']['enqueue_to_dequeue']['max'] == 101000
    assert report['duration_us']['dequeue_to_decision']['count'] == 1
    assert report['duration_us']['reply_queue_to_socket']['max'] == 500
    assert report['duration_us']['enqueue_to_socket']['max'] == 800
    assert report['duration_us']['drag_tick']['max'] == 7000
    assert report['unpaired']['enqueued_without_socket_write'] == 1

def test_status_boundaries_distinguish_skips_overwrites_failures_and_connection_epochs():
    trace = io.StringIO('''event,at_us,duration_us,generation,id,sequence
status_sdk_read,100,4,0,12,1
status_snapshot,102,0,0,12,1
status_encode,120,18,0,12,1
status_peer_accepted,122,0,1,12,0
status_write_begin,125,0,1,12,1
status_write_complete,140,15,1,12,1
status_periods_skipped,200,0,0,2,3
status_overwritten,230,0,1,1,3
status_write_begin,230,0,1,12,3
status_write_failed,250,20,1,12,3
status_peer_accepted,260,0,2,12,3
status_write_complete,300,15,2,12,4
''')
    report = summarize_trace(trace)
    assert report['status']['skip_events'] == 1
    assert report['status']['skipped_periods'] == 2
    assert report['status']['superseded_frames'] == 1
    assert report['status']['complete_frames'] == 2
    assert report['status']['failed_writes'] == 1
    assert report['status']['complete_without_begin'] == 1
    assert report['duration_us']['status_snapshot_to_write_begin']['p999'] == 23
    assert 'status_write_interval' not in report['duration_us']

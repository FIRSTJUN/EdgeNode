import json
from types import SimpleNamespace
import pytest
from edgenode_dynamic_overtake.tracking_node import RoadTrackingNode


@pytest.mark.parametrize('error',[KeyError('missing input'),ValueError('invalid pair'),TypeError('invalid source type')])
def test_exact_pair_exception_is_retained_without_changing_original_failure_or_clock(error):
    lines=[]
    def fail():raise error
    node=SimpleNamespace(source_pairs=SimpleNamespace(add=lambda *a:None,take=fail),last_source=123,
        pair_fault_diagnostics=True,last_pair_failure=None,_pair_fault_log_ns=0,errors=0,
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=2_000_000_000)),
        get_logger=lambda:SimpleNamespace(error=lines.append))
    guard=SimpleNamespace(frame=lambda *a:None,reason=lambda *a:'')
    payload=json.dumps(dict(status=dict(source_stamp_ns=456,state='READY_OBSTACLES')))
    RoadTrackingNode.add_source(node,'roof',SimpleNamespace(data=payload),guard)
    assert node.reason=='D_FIXED_SENSOR_PAIR_INVALID'and node.errors==1 and node.last_source==123
    assert node.last_pair_failure['error_type']==type(error).__name__
    assert node.last_pair_failure['error']==str(error)
    assert node.last_pair_failure['incoming_status']['source_stamp_ns']==456
    assert node.last_pair_failure['source_clocks_and_safety_unchanged']
    assert 'fail' in node.last_pair_failure['traceback']and len(lines)==1

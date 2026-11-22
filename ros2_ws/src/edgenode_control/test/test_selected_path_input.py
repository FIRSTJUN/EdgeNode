import pytest
from edgenode_control.selected_path_input import SelectedPathInput,digest
NORMAL=[[0.,0.,0.],[10.,0.,0.]]


def packet(state='NORMAL_PATH'):
    return dict(control_integration_enabled=True,safety_gate_armed=True,safety_gate_state='NORMAL',state=state,stamp_s=100.,valid_until_s=100.1,frame_id='map',route_id='r',
        normal_path_hash=digest(NORMAL),selected_points_xyz=NORMAL,selected_path_hash=digest(NORMAL),
        stop_required=False,execution_status='EXECUTION_AUTHORIZED',execution_authorized=True,
        tracking_limits=dict(verified=True,max_lateral_error_m=.05,max_heading_error_rad=.05))


def choose(core,now=100.,enabled=True,owner=True,pose=(0.,0.,0.)):
    return core.select(enabled=enabled,now=now,monotonic_s=now,normal_points=NORMAL,pose=pose,owner_valid=owner)


def test_disabled_legacy_then_missing_input_or_disabled_after_arm_stops():
    c=SelectedPathInput()
    assert choose(c,enabled=False)[0]==NORMAL
    assert choose(c)[0] is None
    assert choose(c,enabled=False)[0] is None


@pytest.mark.parametrize('state',['STOP_REQUIRED','OVERTAKE_CANDIDATE','BLOCKED'])
def test_no_candidate_is_passed_to_pursuit(state):
    c=SelectedPathInput();c.receive(packet(state),100.)
    assert choose(c)[0] is None


def test_active_stale_deviation_and_unverified_return_stop():
    c=SelectedPathInput();c.receive(packet('OVERTAKE_ACTIVE'),100.)
    assert choose(c)[1]=='OVERTAKE_ACTIVE'
    assert choose(c,pose=(0.,1.,0.))[0] is None
    assert choose(c,now=100.2)[0] is None
    p=packet();p.update(stamp_s=100.2,valid_until_s=100.3);c.receive(p,100.2)
    assert choose(c,now=100.2)[0] is None
    p['reasons']=['VERIFIED_RETURN_COMPLETE'];c.receive(p,100.2)
    assert choose(c,now=100.2)[0]==NORMAL


def test_duplicate_owner_and_reference_change_block():
    c=SelectedPathInput();c.receive(packet(),100.)
    assert choose(c,owner=False)[0] is None
    p=packet();p['normal_path_hash']='old';c.receive(p,100.)
    assert choose(c)[0] is None


def test_control_mux_cannot_enable_motion_when_planning_safety_gate_is_disabled():
    c=SelectedPathInput();p=packet();p['control_integration_enabled']=False;c.receive(p,100.)
    assert choose(c)==(None,'PLANNING_SAFETY_GATE_NOT_READY')


def test_malformed_tracking_limits_fail_stop_without_exception():
    c=SelectedPathInput();p=packet('OVERTAKE_ACTIVE');p['tracking_limits']=['invalid']
    c.receive(p,100.)
    assert choose(c)==(None,'MALFORMED_SELECTION')

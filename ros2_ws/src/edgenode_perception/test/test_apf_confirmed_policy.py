"""Confirmed policy keeps all old gates and makes STOP terminal."""
from edgenode_perception.apf_confirmed_policy import ConfirmedShadowPolicy
from lane_maneuver_fixtures import frame


def test_normal_is_original_local_path_and_successful_cycle_is_preserved():
    p=ConfirmedShadowPolicy();f=frame(tracks=[]);r=p.evaluate(f)
    assert r['state']=='NORMAL' and r['selected_points']==f['local_path']
    assert p.evaluate(frame(100.1))['state']=='AVOIDANCE_CHECK'
    assert p.evaluate(frame(100.2))['state']=='LANE_CHANGE_OUT'
    for t in [101.,101.1,101.2]:r=p.evaluate(frame(t,25,4.5))
    assert r['state']=='ADJACENT_LANE_FOLLOW'
    assert p.evaluate(frame(102.,38,4.5))['state']=='ADJACENT_LANE_FOLLOW'
    assert p.evaluate(frame(103.,50,4.5))['state']=='LANE_RETURN'
    for t in [104.,104.1,104.2]:r=p.evaluate(frame(t,80,0))
    assert r['state']=='NORMAL' and r['selected_points'][0]==[80.,0.]
    assert not r['approved'] and not r['actuation_enabled']


def test_uncertainty_stops_and_never_calls_core_or_recovers_again():
    p=ConfirmedShadowPolicy();f=frame();f['context']={}
    r=p.evaluate(f);assert r['state']=='STOP' and not r['selected_points']
    assert r['stop_latched'] and p.evaluation_calls==1
    for t in [101.,102.,103.]:
        r=p.evaluate(frame(t,tracks=[]))
        assert r['state']=='STOP' and r['stop_candidate']['target_speed_mps']==0
        assert not r['new_inputs_evaluated'] and r['candidates']=={}
    assert p.evaluation_calls==1


def test_avoidance_permission_failure_stops_terminally():
    p=ConfirmedShadowPolicy();p.evaluate(frame())
    f=frame(100.1);f['evidence']['permissions']=[]
    assert p.evaluate(f)['state']=='STOP'
    count=p.evaluation_calls
    assert p.evaluate(frame(101.))['state']=='STOP' and p.evaluation_calls==count


def test_return_failure_stops_instead_of_continuing_adjacent_lane():
    p=ConfirmedShadowPolicy();p.evaluate(frame());p.evaluate(frame(100.1))
    for t in [101.,101.1,101.2]:p.evaluate(frame(t,25,4.5))
    f=frame(102.,50,4.5);f['evidence']['permissions']=f['evidence']['permissions'][:1]
    r=p.evaluate(f)
    assert r['state']=='STOP' and not r['selected_points']
    assert 'RETURN_UNAVAILABLE_REQUIRES_STOP' in r['rejection_reasons']
    count=p.evaluation_calls
    assert p.evaluate(frame(103.,50,4.5))['state']=='STOP' and p.evaluation_calls==count


def test_invalid_input_is_terminal_stop_without_recovery():
    p=ConfirmedShadowPolicy();r=p.evaluate(None)
    assert r['state']=='STOP' and r['stop_latched']
    calls=p.evaluation_calls
    assert p.evaluate(frame(tracks=[]))['state']=='STOP' and p.evaluation_calls==calls

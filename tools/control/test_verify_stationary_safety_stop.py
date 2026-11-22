"""Offline preconditions for the live, brake-only verifier. No ROS invocation."""
import copy
import pytest
from verify_stationary_safety_stop import require_stationary


def inputs():
    plan=dict(enable_drive=False,overtake_execution_enabled=False,target_speed_topic='/target')
    control=dict(command_timeout_sec=.6,ctrl_cmd_topic='/cmd')
    rows=[dict(kind=k,receipt_mono_s=100.) for k in ('ego','odom','local','target','cmd','safety')]
    rows[0]['speed_mps']=0.;rows[2].update(points=2,frame_id='map')
    rows[3]['value']=0.;rows[4].update(accel=0.,brake=.65)
    return plan,control,rows,{'/target':['planning_node'],'/cmd':['control_node']}


def test_valid_stationary_chain_is_observation_only():
    data=inputs();before=copy.deepcopy(data)
    require_stationary(*data)
    assert data==before


@pytest.mark.parametrize('fault',['drive','overtake','moving','nonzero_target','accel',
                                 'no_brake','duplicate','missing','stale','path','timeout','nan_speed','nan_target','nan_brake'])
def test_no_fault_injection_is_allowed_before_stationary_stop_is_verified(fault):
    p,c,r,o=inputs()
    if fault=='nan_speed':r[0]['speed_mps']=float('nan')
    if fault=='nan_target':r[3]['value']=float('nan')
    if fault=='nan_brake':r[4]['brake']=float('nan')
    if fault=='drive':p['enable_drive']=True
    if fault=='overtake':p['overtake_execution_enabled']=True
    if fault=='moving':r[0]['speed_mps']=.1
    if fault=='nonzero_target':r[3]['value']=2.
    if fault=='accel':r[4]['accel']=.1
    if fault=='no_brake':r[4]['brake']=0.
    if fault=='duplicate':o['/cmd'].append('other')
    if fault=='missing':r.pop(0)
    if fault=='stale':r[0]['receipt_mono_s']=99.
    if fault=='path':r[2]['points']=0
    if fault=='timeout':c['command_timeout_sec']=0.
    with pytest.raises(ValueError):require_stationary(p,c,r,o)

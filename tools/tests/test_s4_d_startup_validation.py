from copy import deepcopy
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from s4_d_startup_validation import stationary_startup_validation,DepartureObservation

def ready_stationary():
    return {'/planning/fsm_state':'EMERGENCY_STOP','/planning/drive_status':'NOT_READY','/planning/map_match_status':'MATCHED','/planning/target_speed':0.,'/ego_vehicle_status':{'speed_kmh':0.},'/ctrl_cmd':{'accel':0.,'brake':.8},'/planning/s4_sensor_state':{'ready':True,'latched_reason':''},'/planning/avoidance_debug':{'state':'NORMAL','blocked':False,'active':False,'reason':''},'/planning/diagnostics':{'route_error':''},'/planning/local_path':{'points':164}}

def test_only_explicit_bounded_stationary_predeparture_validation_is_classified():
    values=ready_stationary()
    assert stationary_startup_validation(values,1.6,3.,False)
    assert not stationary_startup_validation(values,1.6,0.,False)
    assert not stationary_startup_validation(values,3.01,3.,False)
    assert not stationary_startup_validation(values,1.6,3.,True)

def test_real_motion_command_sensor_fault_or_collision_block_is_never_allowed():
    for topic,field,value in [('/ego_vehicle_status','speed_kmh',.16),('/ctrl_cmd','accel',.01),('/ctrl_cmd','brake',.5),('/planning/s4_sensor_state','ready',False),('/planning/s4_sensor_state','latched_reason','SENSOR_SOURCE_STALE'),('/planning/avoidance_debug','blocked',True),('/planning/avoidance_debug','reason','BRAKING_DISTANCE')]:
        values=ready_stationary();values[topic][field]=value
        assert not stationary_startup_validation(values,1.,3.,False)
    values=ready_stationary();values['/planning/target_speed']=20.
    assert not stationary_startup_validation(values,1.,3.,False)

def test_recorded_three_pose_interlock_withdraws_path_only_before_departure():
    values=ready_stationary()
    values['/planning/avoidance_debug'].update(state='VALIDATING',reason='WAIT_FRESH_VALIDATION',blocked=True)
    values['/planning/local_path']['points']=0
    assert stationary_startup_validation(values,.2,3.,False)
    assert not stationary_startup_validation(values,.2,3.,True)
    assert not stationary_startup_validation(values,3.01,3.,False)
    for field,value in [('state','BLOCKED'),('reason','BRAKING_DISTANCE'),('active',True)]:
        changed=deepcopy(values);changed['/planning/avoidance_debug'][field]=value
        assert not stationary_startup_validation(changed,.2,3.,False)
    values['/planning/s4_sensor_state']['ready']=False
    assert not stationary_startup_validation(values,.2,3.,False)


def test_motion_during_rpc_wait_cannot_be_hidden_by_a_later_stationary_snapshot():
    for topic,value in [('/planning/target_speed',20.),('/ctrl_cmd',{'accel':.01}),('/ego_vehicle_status',{'speed_kmh':.16})]:
        observation=DepartureObservation()
        observation.observe(topic,value)
        observation.observe('/planning/target_speed',0.)
        observation.observe('/ctrl_cmd',{'accel':0.})
        observation.observe('/ego_vehicle_status',{'speed_kmh':0.})
        assert observation.departed
        assert not stationary_startup_validation(ready_stationary(),.1,3.,observation.departed)


def test_recorded_startup_interlock_can_arrive_before_drive_status_but_never_mask_sensor_recovery():
    values=ready_stationary();values['/planning/drive_status']='DISABLED'
    assert not stationary_startup_validation(values,.1,3.,False)
    values['/planning/avoidance_debug'].update(state='VALIDATING',reason='WAIT_FRESH_VALIDATION',blocked=True)
    assert stationary_startup_validation(values,.1,3.,False)
    assert not stationary_startup_validation(values,.1,3.,True)
    values['/planning/s4_sensor_state']['recovery_pending']=True
    assert not stationary_startup_validation(values,.1,3.,False)

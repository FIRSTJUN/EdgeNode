from copy import deepcopy
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from s4_d_departure_admission import (ready_for_departure,
    ready_for_scene_preparation,ready_for_tracking_motion_permission,
    tracking_motion_permission_token,phase_f_raw_normal_motion_permitted)
from s4_d_departure_admission import verify_planning_identity
import pytest


def healthy():
    return {'/planning/fsm_state':'READY','/planning/drive_status':'DISABLED',
        '/planning/map_match_status':'MATCHED','/ego_vehicle_status':{'speed_kmh':0.},
        '/ctrl_cmd':{'accel':0.,'brake':.65},'/planning/target_speed':0.,
        '/planning/local_path':{'points':100},
        '/planning/s4_sensor_state':{'ready':True,'recovery_pending':False,
            'latched_reason':'','matched_source_age_sec':.12,
            'source_stamp_ns':130},
        '/dynamic_tracking/tracks':{'ready':True,'source_stamp_ns':130,
            'tracker_session_id':'tracker-a',
            'fixed_sensor_fusion':{'ready':True}},
        '/planning/phase_d_runtime':{
            'tracking_source_ns':120,'coherent_main_source_ns':120,
            'tracking_hold':{
            'active':False,'validation_required':False,
            'publication_blocked':False,'positive_permission':True,
            'events':4,'generation':4,'highest_unready_source_ns':100,
            'validation_cycles':2,'last_source_ns':100,
            'validation_source_ns':120,'validation_generation':4,
            'validation_session':'tracker-a',
            'released_source_ns':120}}}


def test_recovery_or_stale_original_source_cannot_be_armed_by_observer():
    assert ready_for_departure(healthy())
    for changes in ({'recovery_pending':True},{'ready':False},{'latched_reason':'SENSOR_SOURCE_STALE'},
                    {'matched_source_age_sec':.31},{'matched_source_age_sec':None}):
        values=healthy();values['/planning/s4_sensor_state'].update(changes)
        before=deepcopy(values);assert not ready_for_departure(values);assert values==before


def test_emergency_or_motion_or_incomplete_fusion_cannot_be_armed():
    for topic,changes in [('/planning/fsm_state','EMERGENCY_STOP'),('/planning/drive_status','NOT_READY'),
        ('/ctrl_cmd',{'accel':.1,'brake':0.}),('/ego_vehicle_status',{'speed_kmh':.2}),
        ('/dynamic_tracking/tracks',{'ready':True,'fixed_sensor_fusion':{'ready':False}})]:
        values=healthy();values[topic]=changes;assert not ready_for_departure(values)


def test_original_mission_path_missing_can_prepare_new_scene_but_cannot_depart():
    values=healthy();values['/planning/fsm_state']='WAIT_FOR_GLOBAL_PATH'
    values['/planning/local_path']={'points':0};before=deepcopy(values)
    assert ready_for_scene_preparation(values,prepare_before_spawn=True,alternate_goal_node='goal')
    assert values==before and not ready_for_departure(values)
    for prepare,goal in ((False,'goal'),(True,None),(True,''),(True,'--output')):
        assert not ready_for_scene_preparation(values,prepare_before_spawn=prepare,alternate_goal_node=goal)


def test_scene_setup_never_accepts_motion_sensor_failure_or_other_fsm_faults():
    for topic,change in [('/planning/fsm_state','EMERGENCY_STOP'),
        ('/planning/fsm_state','SENSOR_HOLD'),('/planning/fsm_state','OBSTACLE_AVOID'),
        ('/planning/drive_status','ENABLED'),('/planning/map_match_status','LOST'),
        ('/ego_vehicle_status',{'speed_kmh':.2}),('/ctrl_cmd',{'accel':.1,'brake':.65}),
        ('/planning/s4_sensor_state',{'ready':True,'recovery_pending':True,'matched_source_age_sec':.1}),
        ('/planning/s4_sensor_state',{'ready':True,'latched_reason':'SENSOR_INPUT_TIMEOUT','matched_source_age_sec':.1}),
        ('/planning/s4_sensor_state',{'ready':True,'matched_source_age_sec':.31}),
        ('/dynamic_tracking/tracks',{'ready':True,'fixed_sensor_fusion':{'ready':False}})]:
        values=healthy();values['/planning/fsm_state']='WAIT_FOR_GLOBAL_PATH';values[topic]=change
        assert not ready_for_scene_preparation(values,prepare_before_spawn=True,alternate_goal_node='goal')


def test_missing_initial_planning_diagnostic_is_pending_until_real_path_identity_verified():
    values=healthy();values['/planning/fsm_state']='WAIT_FOR_GLOBAL_PATH';values['/planning/local_path']={}
    assert verify_planning_identity('fp',None,values,prepare_before_spawn=True,alternate_goal_node='goal') is False
    assert not ready_for_departure(values)
    values['/planning/fsm_state']='READY';values['/planning/local_path']={'points':100}
    with pytest.raises(RuntimeError):verify_planning_identity('fp',None,values)
    with pytest.raises(RuntimeError):verify_planning_identity('fp','wrong',values)
    assert verify_planning_identity('fp','fp',values) and ready_for_departure(values)


def test_actual_identity_mismatch_or_unspecified_scene_is_never_deferred():
    values=healthy();values['/planning/fsm_state']='WAIT_FOR_GLOBAL_PATH'
    for actual,kwargs in [('wrong',dict(prepare_before_spawn=True,alternate_goal_node='goal')),
                           (None,{}),(None,dict(prepare_before_spawn=True))]:
        with pytest.raises(RuntimeError):verify_planning_identity('fp',actual,values,**kwargs)


def test_new_fresh_frames_survive_normal_interframe_age_but_departure_requires_fresh_source(monkeypatch):
    import s4_d_departure_admission as admission
    from types import SimpleNamespace
    class Monitor:
        def __init__(self):self.values=healthy();self.t=0.;self.i=0
        def spin(self,duration):
            self.t+=.1;self.i+=1
            self.values['/planning/s4_sensor_state'].update(matched_source_age_sec=.2 if self.i%2 else .35,
                source_stamp_ns=(self.i+1)//2)
        def get_clock(self):return SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=int(self.t*1e9)))
    monitor=Monitor();monkeypatch.setattr(admission.time,'monotonic',lambda:monitor.t)
    proof=admission.await_departure_admission(monitor)
    assert proof['success'] and monitor.i==5
    assert proof['rows'][-1]['sensor']['matched_source_age_sec']==.2
    assert len({r['sensor']['source_stamp_ns']for r in proof['rows']if r['ready']})==3


def test_tracking_motion_permission_requires_completed_newer_release():
    assert ready_for_tracking_motion_permission(healthy())
    changes=(
        {'active':True}, {'validation_required':True},
        {'publication_blocked':True}, {'positive_permission':False},
        {'released_source_ns':None}, {'released_source_ns':100},
        {'validation_source_ns':119}, {'validation_generation':3},
        {'validation_session':'old-tracker'}, {'generation':3},
    )
    for change in changes:
        values=healthy()
        values['/planning/phase_d_runtime']['tracking_hold'].update(change)
        assert not ready_for_tracking_motion_permission(values)
    values=healthy();values['/dynamic_tracking/tracks']['tracker_session_id']='tracker-b'
    assert not ready_for_tracking_motion_permission(values)
    values=healthy();values['/planning/phase_d_runtime']['coherent_main_source_ns']=119
    assert not ready_for_tracking_motion_permission(values)


def test_tracking_motion_permission_accepts_bounded_newer_raw_source_only():
    values=healthy()
    values['/planning/phase_d_runtime'].update(
        tracking_source_ns=1_000_000_000,
        coherent_main_source_ns=1_250_000_000)
    values['/planning/phase_d_runtime']['tracking_hold'].update(
        released_source_ns=1_000_000_000,
        validation_source_ns=1_000_000_000)
    values['/dynamic_tracking/tracks']['source_stamp_ns']=1_250_000_000
    values['/planning/s4_sensor_state']['source_stamp_ns']=1_250_000_000
    assert ready_for_tracking_motion_permission(values)

    values['/planning/phase_d_runtime']['coherent_main_source_ns']=1_600_000_001
    values['/planning/s4_sensor_state']['source_stamp_ns']=1_600_000_001
    assert not ready_for_tracking_motion_permission(values)


def test_tracking_motion_permission_accepts_only_consistent_never_held_state():
    values=healthy();hold=values['/planning/phase_d_runtime']['tracking_hold']
    hold.update(events=0,generation=0,validation_cycles=0,
                highest_unready_source_ns=None,released_source_ns=None,
                validation_source_ns=None,validation_generation=None,
                validation_session=None,
                last_source_ns=None)
    assert ready_for_tracking_motion_permission(values)
    for change in ({'generation':1},{'events':1},{'validation_cycles':1},
                   {'last_source_ns':99},{'validation_generation':0},
                   {'validation_session':'old'},{'held_session':'old'}):
        candidate=deepcopy(values)
        candidate['/planning/phase_d_runtime']['tracking_hold'].update(change)
        assert not ready_for_tracking_motion_permission(candidate)


def raw_normal():
    values=healthy()
    values.update({
        '/planning/fsm_state':'NORMAL_DRIVE',
        '/planning/drive_status':'ACTIVE',
        '/planning/target_speed':29.9,
        '/ctrl_cmd':{'accel':.6,'brake':0.,'steer':0.},
        '/planning/avoidance_debug':{
            'state':'NORMAL','stage':'NORMAL','blocked':False,
            'selected_strategy':'NORMAL','speed_cap_kmh':30.,
            'dynamic_debug':{'decision':'FOLLOW',
                'reason':'D_TRACKING_UNAVAILABLE_RAW_NORMAL'}},
    })
    values['/planning/phase_d_runtime']['tracking_hold'].update(
        active=True,validation_required=False,stop_required=False,
        publication_blocked=False,lateral_permission_blocked=True,
        positive_permission=True,lateral_permission=False)
    return values


def test_phase_f_raw_normal_motion_accepts_only_bounded_longitudinal_fallback():
    values=raw_normal()
    assert phase_f_raw_normal_motion_permitted(values,
        phase_f_mixed_traffic=True,permission_stale=False)
    assert not phase_f_raw_normal_motion_permitted(values,
        phase_f_mixed_traffic=False,permission_stale=False)
    assert not phase_f_raw_normal_motion_permitted(values,
        phase_f_mixed_traffic=True,permission_stale=True)
    values['/planning/target_speed']=30.01
    assert not phase_f_raw_normal_motion_permitted(values,
        phase_f_mixed_traffic=True,permission_stale=False)


def test_phase_f_raw_normal_motion_accepts_normal_planner_60_without_obstacle_cap():
    values=raw_normal()
    values['/planning/target_speed']=60.
    values['/planning/avoidance_debug']['speed_cap_kmh']=None
    values['/planning/normal_speed_debug']={
        'target_speed_kmh':60.,'published_target_speed_kmh':60.,
        'constraint_speed_kmh':60.,'constraint_reason':'NORMAL_TARGET'}
    assert phase_f_raw_normal_motion_permitted(values,
        phase_f_mixed_traffic=True,permission_stale=False)
    values['/planning/target_speed']=60.01
    assert not phase_f_raw_normal_motion_permitted(values,
        phase_f_mixed_traffic=True,permission_stale=False)
    values['/planning/target_speed']=60.
    values['/planning/normal_speed_debug']['published_target_speed_kmh']=59.
    assert not phase_f_raw_normal_motion_permitted(values,
        phase_f_mixed_traffic=True,permission_stale=False)


@pytest.mark.parametrize('topic,change',[
    ('/planning/fsm_state','OBSTACLE_AVOID'),
    ('/planning/drive_status','DISABLED'),
    ('/planning/map_match_status','LOST'),
    ('/planning/s4_sensor_state',{'ready':False,'reason':'SENSOR_SOURCE_STALE',
        'latched_reason':'','recovery_pending':False}),
    ('/planning/avoidance_debug',{'state':'ENTRY','stage':'ENTRY',
        'blocked':False,'selected_strategy':'DYNAMIC','speed_cap_kmh':30.,
        'dynamic_debug':{'decision':'ENTRY',
            'reason':'D_TRACKING_UNAVAILABLE_RAW_NORMAL'}}),
])
def test_phase_f_raw_normal_motion_rejects_non_normal_or_unsafe_state(topic,change):
    values=raw_normal();values[topic]=change
    assert not phase_f_raw_normal_motion_permitted(values,
        phase_f_mixed_traffic=True,permission_stale=False)


@pytest.mark.parametrize('change',[
    {'stop_required':True}, {'publication_blocked':True},
    {'positive_permission':False},
])
def test_phase_f_raw_normal_motion_never_waives_tracking_stop(change):
    values=raw_normal()
    values['/planning/phase_d_runtime']['tracking_hold'].update(change)
    assert not phase_f_raw_normal_motion_permitted(values,
        phase_f_mixed_traffic=True,permission_stale=False)


def test_phase_f_raw_normal_motion_accepts_open_runtime_diagnostic_gap():
    values=raw_normal();hold=values['/planning/phase_d_runtime']['tracking_hold']
    hold.update(active=False,validation_required=False,
        lateral_permission_blocked=False,lateral_permission=True)
    assert phase_f_raw_normal_motion_permitted(values,
        phase_f_mixed_traffic=True,permission_stale=False)


@pytest.mark.parametrize('reason',[
    'D_TRACKING_LATERAL_PERMISSION_PENDING','D_PASSING_UNPROVEN',
    'D_KINEMATIC_TIME_WARMUP'])
def test_phase_f_raw_normal_motion_reason_change_stays_lateral_only(reason):
    values=raw_normal()
    values['/planning/avoidance_debug']['dynamic_debug']['reason']=reason
    assert phase_f_raw_normal_motion_permitted(values,
        phase_f_mixed_traffic=True,permission_stale=False)


def test_tracking_permission_token_changes_on_session_or_same_key_rerelease():
    values=healthy();baseline=tracking_motion_permission_token(values)
    assert baseline is not None
    restarted=deepcopy(values)
    restarted['/dynamic_tracking/tracks']['tracker_session_id']='tracker-b'
    assert tracking_motion_permission_token(restarted) is None
    rereleased=deepcopy(values)
    hold=rereleased['/planning/phase_d_runtime']['tracking_hold']
    hold.update(validation_cycles=3,highest_unready_source_ns=125,
                released_source_ns=140,validation_source_ns=140)
    rereleased['/planning/phase_d_runtime'].update(
        tracking_source_ns=150,coherent_main_source_ns=150)
    rereleased['/dynamic_tracking/tracks']['source_stamp_ns']=150
    rereleased['/planning/s4_sensor_state']['source_stamp_ns']=150
    assert tracking_motion_permission_token(rereleased)!=baseline


def test_tracking_permission_waits_disabled_and_rejects_motion_or_new_hold(monkeypatch):
    import s4_d_departure_admission as admission
    from types import SimpleNamespace
    class Monitor:
        def __init__(self,fail=None):
            self.values=healthy();self.t=0.;self.i=0;self.fail=fail
            self.received={'/planning/phase_d_runtime':-.1,
                           '/dynamic_tracking/tracks':-.1}
            hold=self.values['/planning/phase_d_runtime']['tracking_hold']
            hold.update(validation_required=True,publication_blocked=True,
                        positive_permission=False,released_source_ns=None)
        def spin(self,duration):
            self.t+=.1;self.i+=1
            tracks=self.values['/dynamic_tracking/tracks']
            tracks['source_stamp_ns']+=1
            self.values['/planning/s4_sensor_state']['source_stamp_ns']=tracks['source_stamp_ns']
            self.received['/dynamic_tracking/tracks']=self.t
            if self.i==2:
                hold=self.values['/planning/phase_d_runtime']['tracking_hold']
                hold.update(validation_required=False,publication_blocked=False,
                            positive_permission=True,released_source_ns=120,
                            validation_source_ns=120,validation_generation=4)
                source=tracks['source_stamp_ns']
                self.values['/planning/phase_d_runtime'].update(
                    tracking_source_ns=source,coherent_main_source_ns=source)
                self.received['/planning/phase_d_runtime']=self.t
            if self.i==12:
                source=tracks['source_stamp_ns']
                if self.fail=='observer_order':
                    source+=1
                    tracks['source_stamp_ns']=source
                self.values['/planning/phase_d_runtime'].update(
                    tracking_source_ns=source,coherent_main_source_ns=source)
                self.received['/planning/phase_d_runtime']=self.t
            if self.fail=='motion' and self.i==1:
                self.values['/planning/target_speed']=1.
            if self.fail=='event' and self.i==1:
                self.values['/planning/phase_d_runtime']['tracking_hold']['events']=5
        def get_clock(self):
            return SimpleNamespace(
                now=lambda:SimpleNamespace(nanoseconds=int(self.t*1e9)))
    monkeypatch.setattr(admission.time,'monotonic',lambda:monitor.t)
    monitor=Monitor();progress=[]
    proof=admission.await_tracking_motion_permission(
        monitor,progress=lambda:progress.append(monitor.i))
    assert proof['success'] and proof['positive_motion_before_permission'] is False
    assert progress==list(range(1,monitor.i+1))
    monitor=Monitor('observer_order')
    monkeypatch.setattr(admission.time,'monotonic',lambda:monitor.t)
    proof=admission.await_tracking_motion_permission(monitor)
    assert proof['success'] and proof['positive_motion_before_permission'] is False
    for failure in ('motion','event'):
        monitor=Monitor(failure)
        monkeypatch.setattr(admission.time,'monotonic',lambda:monitor.t)
        with pytest.raises(admission.MotionPermissionAdmissionError):
            admission.await_tracking_motion_permission(monitor)


def test_tracking_permission_rejects_one_cached_positive_runtime(monkeypatch):
    import s4_d_departure_admission as admission
    from types import SimpleNamespace
    class Monitor:
        def __init__(self):
            self.values=healthy();self.t=0.;self.i=0
            self.received={'/planning/phase_d_runtime':0.,
                           '/dynamic_tracking/tracks':0.}
        def spin(self,duration):
            self.t+=.1;self.i+=1
            self.values['/dynamic_tracking/tracks']['source_stamp_ns']+=1
            self.values['/planning/s4_sensor_state']['source_stamp_ns']=(
                self.values['/dynamic_tracking/tracks']['source_stamp_ns'])
            self.received['/dynamic_tracking/tracks']=self.t
            if self.i==1:self.received['/planning/phase_d_runtime']=self.t
        def get_clock(self):
            return SimpleNamespace(
                now=lambda:SimpleNamespace(nanoseconds=int(self.t*1e9)))
    monitor=Monitor();monkeypatch.setattr(admission.time,'monotonic',lambda:monitor.t)
    with pytest.raises(admission.MotionPermissionAdmissionError):
        admission.await_tracking_motion_permission(monitor,timeout_s=.6)

from copy import deepcopy
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from s4_d_departure_admission import ready_for_departure


def healthy():
    return {'/planning/fsm_state':'READY','/planning/drive_status':'DISABLED',
        '/planning/map_match_status':'MATCHED','/ego_vehicle_status':{'speed_kmh':0.},
        '/ctrl_cmd':{'accel':0.,'brake':.65},'/planning/local_path':{'points':100},
        '/planning/s4_sensor_state':{'ready':True,'recovery_pending':False,'latched_reason':'','matched_source_age_sec':.12},
        '/dynamic_tracking/tracks':{'ready':True,'fixed_sensor_fusion':{'ready':True}}}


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

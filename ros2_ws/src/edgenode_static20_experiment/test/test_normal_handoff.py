import pathlib,runpy
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock
from shapely.geometry import Polygon
from edgenode_static20_experiment.static20_planner import Static20Planner
from edgenode_planning.lane_candidate_planner import LaneCandidatePlanner

fixture=runpy.run_path(str(pathlib.Path(__file__).parents[2]/'edgenode_normal_experiment/test/test_normal_safety.py'))
PATH=fixture['PATH'];box=fixture['box']
def planner(**normal_overrides):
    normal=fixture['planner'](**normal_overrides)
    p=Static20Planner(normal.network,config=replace(normal.config,integrated_strategy=True),weights=normal.weights,body=normal.body,route_provider=lambda:{})
    p._refresh_normal_bank=lambda kwargs:None
    return p

def test_clear_normal_path_keeps_phase_a_guard_and_never_invokes_lateral_planning(monkeypatch):
    def forbidden(*args,**kwargs):raise AssertionError('unexpected lateral planner invocation')
    monkeypatch.setattr(LaneCandidatePlanner,'plan',forbidden);p=planner()
    try:
        result=p.plan(PATH,[],(0.,0.,0.),speed_kmh=60.,now_sec=0.,observation_stamp_ns=1)
        assert not result['blocked'] and not result['active'] and result['points']==PATH
        assert result['phase_a_normal_guard_implementation_sha256'] and result['phase_b_implementation_sha256']
        assert result['phase_a_normal_visibility_authority']
    finally:p.close()


def test_complete_return_handoff_keeps_validated_suffix_and_requests_normal_reacquire(monkeypatch):
    p=planner();path=tuple((float(x),0.,0.) for x in range(61))
    p.state='RETURN';p._control_horizon_m=30.
    p.selected=SimpleNamespace(entry_path=path,return_start_s=20.,return_end_s=40.,complete_offset=True)
    original=tuple((float(x),0.,0.) for x in range(51))
    p.pair=SimpleNamespace(original=original)
    monkeypatch.setattr(p,'_validate_active',lambda *args:'')
    acquired=[]
    monkeypatch.setattr(p,'_acquired',lambda *args:acquired.append(args) or True)
    try:
        result=p._follow_complete_maneuver(path[-5:],(40.,0.,0.),10.,0.,40.,None)
        assert acquired==[((40.,0.,0.),original,40.,40.)]
        assert result['state']=='NORMAL' and result['normal_progress_reacquire']
        assert result['normal_handoff_source']=='PREVALIDATED_COMPLETE_MANEUVER_SUFFIX'
        assert result['speed_cap_kmh']==p.requested_avoidance_kmh
        assert result['points'][0][:2]==[40.,0.]
        assert result['points']!=path[-5:]
    finally:p.close()


def test_complete_offset_future_reveal_replans_from_live_validated_prefix(monkeypatch):
    p=planner();path=tuple((float(x),0.,0.) for x in range(61))
    p.state='AVOID_ENTRY';p._control_horizon_m=30.
    p.selected=SimpleNamespace(entry_path=path,mode='road_offset',side='left',
        return_start_s=45.,return_end_s=55.,complete_offset=True,
        complete_return=True)
    p._collision_context=dict(phase='PATH_SWEEP',first_pose=(30.,0.,0.))
    validations=iter(('BODY_COLLISION',''))
    monkeypatch.setattr(p,'_validate_active',lambda *args:next(validations))
    search=Mock(side_effect=lambda owner,*args:
        owner._result(owner._entry_pending_path,speed_cap=5.))
    try:
        result=p._follow_complete_maneuver(path,(0.,0.,0.),10.,0.,0.,{},
            current='O0',route=('O0','O1'),entry_search=search)
        assert not result['blocked'] and result['points'] and search.call_count==1
        assert result['entry_context']['active_replan_reason']=='BODY_COLLISION'
        assert result['speed_cap_kmh']==5.
        assert result['points'][-1][0]<30.
    finally:p.close()


def test_clear_phase_a_scene_retires_stale_static20_confirmation(monkeypatch):
    def forbidden(*args,**kwargs):raise AssertionError(
        'stale duplicate memory must not invoke lateral planning')
    monkeypatch.setattr(LaneCandidatePlanner,'plan',forbidden);p=planner()
    stale=box(55,-1,2,4)
    p.remembered=(stale,)
    p._normal_tracks=[dict(solid=stale,count=2,misses=0,confirmed=True)]
    p._normal_detection_frames=2;p._confirmed_path_obstacles=1
    try:
        result=p.plan(PATH,[],(0.,0.,0.),speed_kmh=20.,now_sec=0.,
            observation_stamp_ns=1)
        assert not result['blocked'] and not result['active']
        assert p.remembered==() and p._normal_tracks==[]
        assert p._confirmed_path_obstacles==0
    finally:p.close()


def test_b2_diagnostic_is_not_promoted_to_a_phase_b_stop(monkeypatch):
    def forbidden(*args,**kwargs):raise AssertionError('unexpected lateral planner invocation')
    monkeypatch.setattr(LaneCandidatePlanner,'plan',forbidden)
    reason='LANE_BOUNDARY_COLLISION:B219BS011367';p=planner(boundary_reason=reason)
    try:
        result=p.plan(PATH,[],(0.,0.,0.),speed_kmh=20.,now_sec=0.,observation_stamp_ns=1)
        assert not result['blocked'] and result['state']=='NORMAL' and result['points']==PATH
        assert result['boundary_contact_reason']==reason
    finally:p.close()

def test_physical_boundary_is_still_promoted_to_a_phase_b_stop():
    p=planner(boundary_reason='PHYSICAL_BOUNDARY_COLLISION:C3')
    try:
        result=p.plan(PATH,[],(0.,0.,0.),speed_kmh=20.,now_sec=0.,observation_stamp_ns=1)
        assert result['blocked'] and result['reason']=='B_NORMAL_PHYSICAL_BOUNDARY_COLLISION:C3'
    finally:p.close()

def test_current_risk_confirms_sources_before_duplicate_lateral_planning(monkeypatch):
    calls=[]
    def native(self,reference,*args,**kwargs):calls.append(kwargs);return self._result(reference)
    monkeypatch.setattr(LaneCandidatePlanner,'plan',native);p=planner()
    p.config=replace(p.config,normal_obstacle_confirmations=2)
    try:
        first=p.plan(PATH,[box(55,-1,2,4)],(0.,0.,0.),speed_kmh=20.,now_sec=0.,observation_stamp_ns=1)
        assert calls==[] and first['speed_cap_kmh'] is not None
        p.plan(PATH,[box(55,-1,2,4)],(0.,0.,0.),speed_kmh=20.,now_sec=.1,observation_stamp_ns=2)
        assert len(calls)==1
    finally:p.close()


def test_paired_physical_face_stays_in_phase_a_safety_not_b_lateral_dispatch():
    p=planner();solid=Polygon(box(55,-1,2,4))
    p.normal_guard._path_conflict_solid=solid
    try:
        for source in ('MAPPED_CURRENT_RAW','MAPPED_STATIC_HISTORY'):
            p.normal_guard._distance_context=dict(path_conflict=dict(
                solid_metadata=dict(solid_source=source,
                    paired_physical_face_proof=True)))
            assert not p._preparation_source_confirmed(p.normal_guard,
                [box(55,-1,2,4)],dict(observation_stamp_ns=1,now_sec=0.))
        assert p._normal_tracks==[]
    finally:p.close()

def test_vanished_provisional_return_cannot_start_lateral_preparation():
    p=planner()
    try:
        p.normal_guard.plan(PATH,[box(55,-1,2,4)],(0.,0.,0.),speed_kmh=20.,now_sec=0.,observation_stamp_ns=1)
        assert not p._preparation_conflict(PATH,[])
        assert p._preparation_conflict(PATH,[box(55,-1,2,4)])
    finally:p.close()

def test_unconfirmed_static_history_cannot_be_reconfirmed_by_nearby_raw():
    p=planner();solid=Polygon(box(55,-1,2,4))
    p.normal_guard._path_conflict_solid=solid
    try:
        for clear_frames in (0,1):
            p.normal_guard._distance_context=dict(path_conflict=dict(
                solid_metadata=dict(solid_source='STATIC_HISTORY',
                    confirmed=False,count=1,clear_frames=clear_frames)))
            assert not p._preparation_source_confirmed(p.normal_guard,
                [box(55,-1,2,4)],dict(observation_stamp_ns=clear_frames+1,
                    now_sec=float(clear_frames)))
        assert p._normal_tracks==[]
    finally:p.close()

def test_preparation_uses_the_same_observation_uncertainty_as_immediate_normal_risk():
    p=planner()
    try:
        # Raw edge is clear of body+margin, but inside the admitted .1m
        # observation uncertainty. Preparation must not silently drop that
        # uncertainty and wait until the obstruction is much closer.
        edge=p.body.width_m/2+p.config.obstacle_margin_m+.05
        groups=[box(55,edge,.2,4)]
        result=p.normal_guard.plan(PATH,groups,(0.,0.,0.),speed_kmh=20.,now_sec=0.,observation_stamp_ns=1)
        assert result['phase_a_normal_safety']['first_conflict_distance_m'] is not None
        assert p._preparation_conflict(PATH,groups)
    finally:p.close()

def test_imminent_risk_stops_immediately_without_waiting_for_confirmation(monkeypatch):
    def forbidden(*args,**kwargs):raise AssertionError('must stop before lateral dispatch')
    monkeypatch.setattr(LaneCandidatePlanner,'plan',forbidden);p=planner()
    try:
        result=p.plan(PATH,[box(8,-1,2,4)],(0.,0.,0.),speed_kmh=60.,now_sec=0.,observation_stamp_ns=1)
        assert result['blocked'] and result['speed_cap_kmh']==0 and result['reason'].startswith('B_NORMAL_')
    finally:p.close()

def test_search_snapshot_excludes_node_bound_normal_guard_and_its_lambda():
    p=planner()
    try:assert p.__getstate__()['normal_guard'] is None
    finally:p.close()

def test_confirmed_obstacle_survives_occlusion_before_speed_based_detection_trigger(monkeypatch):
    p=planner();p.config=replace(p.config,normal_detection_latency_s=1.6,normal_obstacle_confirmations=2)
    # The original A-only fixture never entered the static map-proof cache.
    # A real network has identity hashing; preserve its fixture geometry here.
    p.network=type('HashableNetwork',(),dict(vars(p.network)))()
    monkeypatch.setattr(p,'_detection_entry_distance',lambda *args:20.)
    try:
        for stamp in (1,2):
            result=p.plan(PATH,[box(55,-1,2,4)],(0.,0.,0.),speed_kmh=0.,now_sec=stamp*.1,observation_stamp_ns=stamp)
            assert result['state']=='NORMAL'
        # Now inside the trigger with the confirmed static face occluded.
        # The planner must prepare from its existing proof, not wait to see
        # the face again after consuming the lateral maneuver's approach.
        result=p.plan(PATH,[],(35.,0.,0.),speed_kmh=0.,now_sec=.3,observation_stamp_ns=3)
        assert result['state']=='DETECT' and result['reason']=='OBSTACLE_DETECTED'
    finally:p.close()

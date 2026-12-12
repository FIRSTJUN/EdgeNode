import math
from types import SimpleNamespace
import numpy as np
import pytest
from edgenode_dynamic_overtake.coverage import RaySupport
from edgenode_dynamic_overtake.trajectory import maneuver
from edgenode_dynamic_overtake.traffic import assess
from edgenode_planning.lane_geometry import LanePair
from edgenode_planning.vehicle_geometry import sonata_geometry

def test_absent_rear_returns_are_unproven_and_old_frames_never_clear_space():
    ray=RaySupport([[10,0,-1],[20,0,-1]],1_000_000_000)
    assert not ray.support((-5,0),now_ns=1_000_000_000)['proven']
    assert not ray.support((5,0),now_ns=1_700_000_000)['proven']
    assert not RaySupport([[-2,0,-.5],[-3,0,-.6]],1_000_000_000).support((-5,0),now_ns=1_000_000_000)['proven']
    assert RaySupport([[-10,0,-1],[-20,0,-2.4]],1_000_000_000).support((-5,0),now_ns=1_000_000_000)['proven']

def test_batched_ray_support_is_exactly_the_scalar_contract():
    ray=RaySupport([
        [10.,0.,-1.],[20.,0.,-2.4],
        [-10.,.002,-1.],[-20.,.004,-2.4],
        [8.,4.,-1.],[16.,8.,-2.4]],1_000_000_000)
    targets=[(5.,0.),(-5.,.001),(4.,2.),(5.,3.),(0.,0.)]
    scalar=[ray.support(target,now_ns=1_000_000_000)
            for target in targets]
    assert ray.support_many(targets,now_ns=1_000_000_000)==scalar
    stale=[ray.support(target,now_ns=1_700_000_001)
           for target in targets]
    assert ray.support_many(targets,now_ns=1_700_000_001)==stale

def lead():return dict(id=1,center_xy=(35.,0.),velocity_xy_mps=(10/3.6,0.),vehicle_length_model_m=4.93,vehicle_width_model_m=2.12,heading_rad=0.,covariance=np.diag((.01,.01,.005,.005)).tolist(),observed_ns=1_000_000_000)

def test_only_fresh_exact_owned_moving_pieces_use_timed_future_occupancy():
    from copy import deepcopy
    from edgenode_dynamic_overtake.motion_occupancy import future_fixed_pieces
    piece=((34.,-.5),(36.,-.5),(36.,.5),(34.,.5))
    wall=((34.,3.),(36.,3.),(36.,4.),(34.,4.))
    track=dict(lead(),usable=True,missed=False,motion='MOVING',road_motion_conditioned=True,lane='native',source_footprints_raw=[piece])
    value=dict(ready=True,source_stamp_ns=1_000_000_000,tracks=[track])
    assert future_fixed_pieces([piece,wall],value,now_ns=1_000_000_000)==(wall,)
    packet=(piece[0],(35.,-.5),piece[1],(36.,0.),piece[2],(35.,.5),piece[3],(34.,0.))
    # The exact same measured solid survives packet-to-hull normalization.
    value['tracks'][0]['source_footprints_raw']=[packet]
    assert future_fixed_pieces([piece,wall],value,now_ns=1_000_000_000)==(wall,)
    value['tracks'][0]['source_footprints_raw']=[piece]
    # No approximate spatial matching, lost observations or unsupported model
    # can turn an unowned raw return into permission to occupy that location.
    shifted=tuple((x+.01,y) for x,y in piece)
    assert future_fixed_pieces([shifted,wall],value,now_ns=1_000_000_000)==(shifted,wall)
    for changes in [dict(motion='UNKNOWN'),dict(motion='STATIONARY'),dict(missed=True),dict(usable=False),dict(observed_ns=900_000_000),dict(road_motion_conditioned=False),dict(lane=None),dict(center_xy=(40.,0.))]:
        unsafe=deepcopy(value);unsafe['tracks'][0].update(changes)
        assert future_fixed_pieces([piece,wall],unsafe,now_ns=1_000_000_000)==(piece,wall)
    assert future_fixed_pieces([piece],value,now_ns=1_600_000_001)==(piece,)


def test_moving_current_position_is_not_frozen_into_a_future_safe_entry():
    from edgenode_dynamic_overtake.motion_occupancy import future_fixed_pieces
    from edgenode_planning.avoidance_geometry import polygon_distance
    piece=((23.,-1.),(27.,-1.),(27.,1.),(23.,1.))
    track=dict(lead(),center_xy=(25.,0.),usable=True,missed=False,motion='MOVING',road_motion_conditioned=True,lane='native',source_footprints_raw=[piece])
    value=dict(ready=True,source_stamp_ns=1_000_000_000,tracks=[track])
    points=[(float(i),0. if i<6 else min(3.8,(i-6)*.25),0.) for i in range(61)]
    # The complete current body is still disjoint; future prediction must
    # continue to carry this vehicle even though fixed occupancy omits it.
    assert polygon_distance(sonata_geometry().polygon(0.,0.,0.),piece)>.25
    assert future_fixed_pieces([piece],value,now_ns=1_000_000_000)==()
    assert assess(points,(0.,0.,0.),20.,[track],sonata_geometry(),now_ns=1_000_000_000,source_ns=1_000_000_000,minimum_speed_kmh=12.,margin_m=.4)['ready']
    track['center_xy']=(5.,0.)
    assert not assess(points,(0.,0.,0.),20.,[track],sonata_geometry(),now_ns=1_000_000_000,source_ns=1_000_000_000,minimum_speed_kmh=12.,margin_m=.4)['ready']


def test_d_prepared_rollout_pp_matches_unchanged_control_for_curves_and_replaced_windows():
    from edgenode_dynamic_overtake.prepared_pp import PreparedPurePursuit
    from edgenode_control.pure_pursuit import PurePursuit
    original=PurePursuit();prepared=PreparedPurePursuit(original)
    rng=np.random.default_rng(61032)
    for phase in (0.,.5,1.7):
        path=[(float(i)*.5,float(2*math.sin(i*.04+phase)),.01*i) for i in range(101)]
        path.insert(20,list(path[19]))
        for _ in range(80):
            x=float(rng.uniform(-2.,48.));y=float(2*math.sin(x*.08+phase)+rng.uniform(-.2,.2));yaw=float(rng.uniform(-.2,.2));look=float(rng.uniform(2.5,12.))
            assert prepared.compute(path,x,y,yaw,look)==original.compute(path,x,y,yaw,look)
    for invalid in ([],[(0.,0.,0.)]*2,[(0.,0.,0.),(float('nan'),0.,0.)]):
        assert prepared.compute(invalid,0.,0.,0.) is None


def test_d_native_geometry_preserves_original_inflations_and_timed_conflict_decisions():
    from edgenode_dynamic_overtake.geometry_ops import inflate
    from edgenode_planning.avoidance_geometry import inflate as reference_inflate
    rng=np.random.default_rng(61033)
    for _ in range(100):
        points=[tuple(p) for p in rng.normal(size=(8,2))+np.array((202.,1450.))]
        assert inflate(points,.1)==reference_inflate(points,.1)


def test_rear_raw_transport_preserves_complete_cdr_source_and_rejects_corruption(tmp_path,monkeypatch):
    import json,struct
    from rclpy.serialization import serialize_message
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Header
    import edgenode_dynamic_overtake.raw_cloud_transport as transport
    monkeypatch.setattr(transport,'ROOT',tmp_path/'clouds')
    header=Header();header.stamp.sec=3;header.stamp.nanosec=123;header.frame_id='d_roof_lidar'
    original=create_cloud_xyz32(header,[[-12.125,3.25,-.75],[-20.,6.,-1.25]])
    raw=serialize_message(original);ns=3_000_000_123
    assert transport.source_stamp(raw)==ns
    assert transport.source_stamp(b'\x00\x00\x00\x00'+struct.pack('>iI',3,123))==ns
    files=transport.RawCloudFiles();ref=files.write(raw,ns)
    restored=transport.read_cloud(json.loads(json.dumps(ref)))
    assert serialize_message(restored)==raw and restored.header.frame_id=='d_roof_lidar'
    with pytest.raises(ValueError,match='source mismatch'):transport.read_cloud(dict(ref,source_ns=ns+1))
    with pytest.raises(ValueError,match='integrity'):transport.read_cloud(dict(ref,sha256='0'*64))
    from pathlib import Path
    Path(ref['path']).write_bytes(b'corrupt')
    with pytest.raises(ValueError,match='integrity'):transport.read_cloud(ref)
    with pytest.raises(ValueError):transport.source_stamp(b'bad')

def test_finite_native_return_reserves_the_moving_lead_and_rejects_short_lane():
    pair=LanePair([(0.,0.,0.),(143.,0.,0.)],[(0.,3.5,0.),(143.,3.5,0.)],[('native','adjacent')],'left',[143.])
    body=sonata_geometry();m=maneuver(pair,(5.,0.,0.),0.,20.,lead(),body)
    at_return=35.+10/3.6*(m['return_start_s']-5.)/(20/3.6)
    assert m['return_start_s']-body.rear_overhang_m-at_return-4.93/2>=9.-1e-6
    assert m['return_end_s']<138. and m['points'][0]==(5.,0.,0.)
    pair=LanePair([(0.,0.,0.),(60.,0.,0.)],[(0.,3.5,0.),(60.,3.5,0.)],[('native','adjacent')],'left',[60.])
    with pytest.raises(ValueError,match='RETURN_SPACE'):maneuver(pair,(5.,0.,0.),0.,20.,lead(),body)

def test_timed_prediction_rejects_actual_body_conflict_and_stale_tracks():
    points=[(float(i),0.,0.) for i in range(81)];body=sonata_geometry();t=lead();t['center_xy']=(5.,0.)
    result=assess(points,(0.,0.,0.),20.,[t],body,now_ns=1_000_000_000,source_ns=1_000_000_000)
    assert not result['ready'] and 'CONFLICT' in result['reason']
    t=lead();assert assess(points,(0.,0.,0.),20.,[t],body,now_ns=1_000_000_000,source_ns=1_000_000_000)['ready']
    assert not assess(points,(0.,0.,0.),20.,[t],body,now_ns=1_700_000_000,source_ns=1_000_000_000)['ready']

def test_stale_track_needs_a_hard_speed_reachability_proof_to_be_irrelevant():
    points=[(float(i),0.,0.) for i in range(151)];body=sonata_geometry()
    source=2_000_000_000;observed=source-993_000_000
    far=dict(lead(),id=3,center_xy=(84.7,0.),
        velocity_xy_mps=(3.922,0.),covariance=np.diag((.64,.64,.1,.1)).tolist(),
        observed_ns=observed,state_source_ns=source,
        missed=True,motion='MOVING',road_motion_conditioned=True,
        velocity_valid=True)
    options=dict(now_ns=source+145_000_000,source_ns=source,horizon_s=2.,
        margin_m=.4,maximum_stale_track_speed_kmh=60.)
    result=assess(points,(0.,0.,0.),30.,[far],body,**options)
    assert result['ready']
    proof=result['stale_track_reachability_proofs'][0]
    assert proof['reason']=='D_STALE_TRACK_OUTSIDE_PHYSICAL_REACH'
    assert not proof['stale_prediction_used_as_free_space']
    assert proof['filter_translation_m']==pytest.approx(3.894546,abs=1e-6)
    assert proof['unrestricted_physical_reach_m']==pytest.approx(
        60/3.6*(1.138+2.),abs=1e-6)
    near=dict(far,center_xy=(75.,0.))
    blocked=assess(points,(0.,0.,0.),30.,[near],body,**options)
    assert not blocked['ready']
    assert blocked['reason']=='D_TRAFFIC_TRACK_STALE'
    assert blocked['stale_track_reachability']['reason']==\
        'D_STALE_TRACK_CAN_REACH_TIMED_SWEEP'
    too_fast=dict(far,velocity_xy_mps=(20.,0.))
    assert not assess(points,(0.,0.,0.),30.,[too_fast],body,**options)['ready']
    uncertain=dict(far,covariance=np.diag((16.,16.,.1,.1)).tolist())
    assert not assess(points,(0.,0.,0.),30.,[uncertain],body,**options)['ready']
    protected=assess(points,(0.,0.,0.),30.,[far],body,
        **dict(options,protected_track_ids=(3,)))
    assert not protected['ready']
    assert protected['stale_track_reachability']['reason']==\
        'D_STALE_TRACK_PROTECTED'
    # The packet source itself never receives this exception.
    assert assess(points,(0.,0.,0.),30.,[far],body,now_ns=source+145_000_000,
        source_ns=source-700_000_000,
        maximum_stale_track_speed_kmh=60.)['reason']==\
        'D_TRAFFIC_SOURCE_STALE'

def test_road_motion_keeps_acceleration_response_but_reduces_lateral_noise_and_accepts_a_real_turn():
    from edgenode_dynamic_overtake.road_kinematics import RoadObstacleTracking
    from edgenode_dynamic_tracking.kinematics import Observation
    tracker=RoadObstacleTracking(heading_provider=lambda center:0.)
    def observation(x,y):return Observation((x,y),(((x-2,y-1),(x+2,y-1),(x+2,y+1),(x-2,y+1)),))
    for i in range(41):tracks=tracker.update(1_000_000_000+i*100_000_000,[observation(i*.2777778,0.)])
    t=tracks[0];assert t.speed_mps==pytest.approx(10/3.6,abs=.1)
    assert t.covariance[2,2]>t.covariance[3,3]*2
    for i in range(41,71):tracks=tracker.update(1_000_000_000+i*100_000_000,[observation(i*.2777778,(i-40)*.15)])
    observed=[t for t in tracks if t.observed_ns==8_000_000_000]
    assert observed and any(t.state[3]>.7 for t in observed)

def test_disarmed_planner_warms_native_geometry_without_starting_static_search(monkeypatch):
    import time
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    from edgenode_static20_experiment.static20_planner import Static20Planner
    planner=DynamicPlanner.__new__(DynamicPlanner);planner.coverage_provider=lambda:{};planner.state='NORMAL';planner.dynamic=None
    planner.lateral_admission_allowed=True
    planner.traffic_provider=lambda:dict(ready=True,source_stamp_ns=time.time_ns(),tracks=[])
    planner._lead=lambda *args:None;events=[]
    planner._refresh_normal_bank=lambda kwargs:events.append('geometry_only')
    planner._follow=lambda *args:dict(state='NORMAL',raw_safety_checked=True)
    monkeypatch.setattr(Static20Planner,'plan',lambda *args,**kwargs:pytest.fail('disarmed static preparation must not run'))
    result=planner.plan([(0.,0.,0.),(80.,0.,0.)],[],(0.,0.,0.),observation_valid=True,motion_authorized=False)
    assert events==['geometry_only'] and result['raw_safety_checked']

def test_dynamic_tracker_session_stops_at_static_planner_boundary(monkeypatch):
    import time
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    from edgenode_static20_experiment.static20_planner import Static20Planner
    planner=DynamicPlanner.__new__(DynamicPlanner);planner.coverage_provider=lambda:{}
    planner.state='NORMAL';planner.dynamic=None;planner.lateral_admission_allowed=True
    planner.stationary_body_envelope_enabled=False;planner.dynamic_debug={}
    planner._stationary_history_session=None;planner._stationary_track_history={}
    planner.normal_guard=SimpleNamespace(occupancy=SimpleNamespace(vehicles={}))
    planner.traffic_provider=lambda:dict(ready=True,source_stamp_ns=time.time_ns(),
        tracker_session_id='tracker-session',tracks=[])
    planner._lead=lambda *args:None;seen=[]
    def static_plan(owner,*args,**kwargs):
        assert 'tracker_session_id' not in kwargs
        seen.append(kwargs);return dict(dynamic_debug={})
    monkeypatch.setattr(Static20Planner,'plan',static_plan)
    result=planner.plan([(0.,0.,0.),(80.,0.,0.)],[],(0.,0.,0.),
        observation_valid=True,motion_authorized=True)
    assert seen and result['dynamic_debug']==planner.dynamic_debug

def test_tracking_reset_null_epoch_holds_the_current_path_without_latching_or_changing_lanes():
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    planner=DynamicPlanner.__new__(DynamicPlanner);planner.coverage_provider=lambda:{};planner.state='AVOID_HOLD';fixed=[(0.,3.5,0.),(80.,3.5,0.)];planner.dynamic=dict(points=fixed)
    planner.traffic_provider=lambda:dict(ready=False,source_stamp_ns=None)
    planner._result=lambda path,**kwargs:dict(points=path,**kwargs)
    result=planner.plan([(0.,0.,0.),(80.,0.,0.)],[],(0.,3.5,0.),observation_valid=True,motion_authorized=True)
    assert result['points'] is fixed and result['speed_cap']==0. and planner.state=='AVOID_HOLD'
    assert planner.dynamic_debug['source_age_s'] is None

def test_tracking_gap_revalidates_committed_static_path_instead_of_normal_reference():
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    planner=DynamicPlanner.__new__(DynamicPlanner)
    planner.coverage_provider=lambda:dict(auxiliary_groups=[])
    planner.state='AVOID_ENTRY';planner.dynamic=None;planner.dynamic_debug={}
    planner.traffic_provider=lambda:dict(ready=False,source_stamp_ns=None)
    planner._prepare_mapped_normal_view=lambda reference,groups,value:value
    planner.normal_guard=SimpleNamespace(
        occupancy=SimpleNamespace(timing_ms={}),timing_ms={})
    planner._last_mapped_filter_timing_ms={}
    committed=[(0.,1.,0.),(20.,1.,0.)]
    seen=[]
    def static_plan(reference,groups,pose,value,route_waypoints,kwargs):
        seen.append(kwargs)
        return dict(state='AVOID_ENTRY',stage='AVOID_ENTRY',points=committed,
            blocked=False,active=True,reason='',speed_cap_kmh=20.,
            dynamic_debug={})
    planner._run_static_plan=static_plan
    normal=[(0.,0.,0.),(20.,0.,0.)]

    result=planner.plan(normal,[],(0.,1.,0.),observation_valid=True,
        motion_authorized=True)

    assert seen==[dict(observation_valid=True,motion_authorized=True)]
    assert result['points'] is committed and result['points'] is not normal
    assert result['active'] is True and result['speed_cap_kmh']==0.
    assert result['reason']=='D_COMMITTED_STATIC_TRACKING_SOURCE_HOLD'
    proof=result['dynamic_debug']['committed_static_tracking_source_hold']
    assert proof['complete_static_plan_revalidated'] is True
    assert proof['normal_reference_not_substituted'] is True
    assert proof['next_fresh_source_required'] is True

def test_committed_static_unknown_clear_of_revalidated_path_does_not_abort():
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    planner=DynamicPlanner.__new__(DynamicPlanner)
    planner.state='RETURN';planner.dynamic_debug={}
    planner.normal_guard=SimpleNamespace(occupancy=SimpleNamespace(timing_ms={}),
        timing_ms={})
    planner._last_mapped_filter_timing_ms={}
    path=[(0.,1.,0.),(20.,1.,0.)]
    planner._run_static_plan=lambda *args,**kwargs:dict(
        points=path,blocked=False,active=True,reason='',speed_cap_kmh=20.,
        dynamic_debug={})
    planner._forward_uncertainty=lambda value,memory,pose,reference:False
    result=planner._revalidate_committed_static_unknown(
        [(0.,0.,0.),(20.,0.,0.)],[],(0.,1.,0.),{},(),{},
        SimpleNamespace())
    assert result['points'] is path and result['speed_cap_kmh']==20.
    assert result['reason']=='' and not result['blocked']
    proof=result['dynamic_debug']['committed_static_unknown_revalidation']
    assert proof['route_clear'] and proof['complete_static_plan_revalidated']

def test_committed_static_forward_unknown_holds_without_terminal_latch():
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    planner=DynamicPlanner.__new__(DynamicPlanner)
    planner.state='AVOID_HOLD';planner.dynamic_debug={}
    planner.normal_guard=SimpleNamespace(occupancy=SimpleNamespace(timing_ms={}),
        timing_ms={})
    planner._last_mapped_filter_timing_ms={}
    path=[(0.,1.,0.),(20.,1.,0.)]
    planner._run_static_plan=lambda *args,**kwargs:dict(
        points=path,blocked=False,active=True,reason='',speed_cap_kmh=20.,
        dynamic_debug={})
    planner._forward_uncertainty=lambda value,memory,pose,reference:True
    result=planner._revalidate_committed_static_unknown(
        [(0.,0.,0.),(20.,0.,0.)],[],(0.,1.,0.),{},(),{},
        SimpleNamespace())
    assert result['points'] is path and result['speed_cap_kmh']==0.
    assert not result['blocked']
    assert result['reason']=='D_COMMITTED_STATIC_UNKNOWN_REVALIDATION_HOLD'
    proof=result['dynamic_debug']['committed_static_unknown_revalidation']
    assert proof['zero_speed_required'] and not proof['terminal_latch']

def test_source_owned_vehicle_motion_does_not_leave_static_ghosts_and_unowned_static_history_survives():
    from edgenode_dynamic_overtake.scene_memory import SceneMemory
    from edgenode_planning.lane_geometry import PolylineIndex
    from shapely.geometry import Point
    def piece(x,y):return [(x-1,y-.5),(x,y-.5),(x+1,y-.5),(x+1,y),(x+1,y+.5),(x,y+.5),(x-1,y+.5),(x-1,y)]
    value={};memory=SceneMemory(lambda:value);index=PolylineIndex([(0.,0.,0.),(80.,0.,0.)]);wall=piece(20,3.5)
    for i in range(4):
        ns=1_000_000_000+i*100_000_000;car=piece(10+3*i,0.);pieces=wall+car if i<2 else car
        value=dict(source_stamp_ns=ns,tracker_session_id='sensor',observation_scene=dict(source_ns=ns,points=pieces),tracks=[dict(id=1,observed_ns=ns,state_source_ns=ns,source_footprints_raw=[car],missed=False)])
        geometry=memory.update(([wall] if i<2 else [])+[car],index,0.,1.,.1,pose=(0.,0.,0.),stamp=ns,now=ns/1e9)
    assert geometry.intersects(Point(20,3.5)) and not geometry.intersects(Point(10,0.))
    assert memory.static.tracks[0]['confirmed'] and len(memory.vehicles)==1
    value=dict(source_stamp_ns=2_000_000_000,tracker_session_id='sensor',observation_scene=dict(source_ns=2_000_000_000,points=[]),tracks=[])
    geometry=memory.update([],index,0.,1.,.1,pose=(0.,0.,0.),stamp=2_000_000_000,now=2.)
    assert not geometry.intersects(Point(19,0.)) and geometry.intersects(Point(20,3.5))
    assert memory.debug['stale_vehicle_tracks_retired']==[1]

def test_rear_permission_uses_the_existing_road_polygon_sequence_contract():
    import time
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    planner=DynamicPlanner.__new__(DynamicPlanner);planner.body=sonata_geometry();planner.config=SimpleNamespace(avoid_speed_kmh=20.)
    checked=[]
    def covers(polygon):
        assert isinstance(polygon,tuple) and len(polygon)==4
        checked.append(polygon);return True
    planner.network=SimpleNamespace(road_corridor=SimpleNamespace(covers=covers));ns=time.time_ns()
    planner.coverage_provider=lambda:dict(ray=SimpleNamespace(source_ns=ns,support=lambda *args,**kwargs:dict(proven=True)),ego_source_pose=(100.,0.,0.))
    pair=LanePair([(0.,0.,0.),(143.,0.,0.)],[(0.,3.5,0.),(143.,3.5,0.)],[('native','adjacent')],'left',[143.])
    # Keep the required 38 m rear interval inside the current paired link.
    # A pose only 10 m from its start correctly fails closed unless a unique
    # directed predecessor is available.
    assert planner._rear_proof(pair,(100.,0.,0.),dict(source_stamp_ns=ns))['proven'] and checked

def test_actual_overlapping_lidar_collection_has_exact_stable_visibility_predicates():
    import pathlib,json
    from shapely import wkt
    from shapely.ops import unary_union
    from edgenode_dynamic_overtake.scene_memory import collision_parts
    data=json.loads((pathlib.Path(__file__).parent/'data/actual-scene-predicate-failure.json').read_text())
    ray=wkt.loads(data['first_wkt']);original=wkt.loads(data['second_wkt']);parts=collision_parts(original)
    assert parts and all(p.geom_type!='GeometryCollection' for p in parts)
    exact=unary_union(list(original.geoms))
    assert unary_union(parts).symmetric_difference(exact).area<1e-10
    assert any(ray.intersects(piece) for piece in parts)==ray.intersects(exact)

def test_missed_moving_track_never_falls_through_to_static_lateral_search(monkeypatch):
    import time
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    from edgenode_static20_experiment.static20_planner import Static20Planner
    planner=DynamicPlanner.__new__(DynamicPlanner);planner.coverage_provider=lambda:{};planner.state='NORMAL';planner.dynamic=None
    planner.lateral_admission_allowed=True
    planner.traffic_provider=lambda:dict(ready=True,source_stamp_ns=time.time_ns(),tracks=[dict(motion='MOVING',missed=True)])
    planner._lead=lambda *args:None;planner._forward_uncertainty=lambda *args:True
    planner._follow=lambda *args,**kwargs:dict(state='NORMAL',reason=kwargs['reason'])
    monkeypatch.setattr(Static20Planner,'plan',lambda *args,**kwargs:pytest.fail('missed mover must not start static search'))
    result=planner.plan([(0.,0.,0.),(80.,0.,0.)],[],(0.,0.,0.),observation_valid=True,motion_authorized=True)
    assert result['reason']=='D_MOVING_OR_UNKNOWN_OBSERVATION_UNCERTAIN'

def test_uncommitted_static_preparation_is_cancelled_without_resetting_safety_history(monkeypatch):
    import time
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    from edgenode_planning.lane_candidate_planner import LaneCandidatePlanner
    planner=DynamicPlanner.__new__(DynamicPlanner);planner.state='DETECT';planner.dynamic=None;planner.dynamic_completed=2
    planner.lateral_admission_allowed=True
    memory=SimpleNamespace(vehicles={'retained':dict(motion='MOVING')});guard=SimpleNamespace(occupancy=memory);planner.normal_guard=guard
    planner.coverage_provider=lambda:{};planner.traffic_provider=lambda:dict(ready=True,source_stamp_ns=time.time_ns(),tracks=[])
    planner._lead=lambda *args:None;planner._forward_uncertainty=lambda *args:True
    planner._follow=lambda *args,**kwargs:dict(state=planner.state)
    def reset_core(p):p.state='NORMAL'
    monkeypatch.setattr(LaneCandidatePlanner,'reset',reset_core)
    result=planner.plan([(0.,0.,0.),(80.,0.,0.)],[],(0.,0.,0.),observation_valid=True,motion_authorized=True)
    assert result['state']=='NORMAL' and planner.dynamic_completed==2 and planner.normal_guard is guard and planner.normal_guard.occupancy is memory
    assert memory.vehicles['retained']['motion']=='MOVING'

def test_uncommitted_static_search_survives_unknown_ownership_frame(monkeypatch):
    import time
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    from edgenode_planning.lane_candidate_planner import LaneCandidatePlanner
    planner=DynamicPlanner.__new__(DynamicPlanner);planner.state='DETECT';planner.dynamic=None
    planner.dynamic_completed=2;planner.dynamic_debug={};planner.lateral_admission_allowed=True
    memory=SimpleNamespace(vehicles={'retained':dict(motion='UNKNOWN')})
    guard=SimpleNamespace(occupancy=memory);planner.normal_guard=guard
    planner.coverage_provider=lambda:{}
    planner.traffic_provider=lambda:dict(ready=True,source_stamp_ns=time.time_ns(),tracks=[])
    planner._forward_uncertainty=lambda *args:True
    def follow(*args,**kwargs):
        planner.state='NORMAL'
        return dict(state='NORMAL',blocked=False,active=False,dynamic_debug={})
    planner._follow=follow
    monkeypatch.setattr(LaneCandidatePlanner,'reset',
        lambda *args:pytest.fail('UNKNOWN frame cancelled isolated static search'))
    result=planner.plan([(0.,0.,0.),(80.,0.,0.)],[],(0.,0.,0.),
        observation_valid=True,motion_authorized=True)
    assert planner.state==result['state']=='DETECT'
    assert result['stage']=='DETECT' and result['active'] is False
    assert result['static_entry_search_preserved']['future_result_not_published'] is True
    assert result['static_entry_search_preserved']['current_raw_collision_safety_preserved'] is True


def test_dynamic_reset_restores_scene_memory_after_base_normal_reset(monkeypatch):
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    from edgenode_dynamic_overtake.scene_memory import SceneMemory
    from edgenode_static20_experiment.static20_planner import Static20Planner
    planner=DynamicPlanner.__new__(DynamicPlanner)
    planner._proposal_generation=0;planner._proposal_future=None
    planner.normal_guard=SimpleNamespace(occupancy=object())
    planner.traffic_provider=lambda:{}
    planner.cached_observation_properties=False
    planner._static_history_filter=None
    monkeypatch.setattr(Static20Planner,'reset',lambda self:None)
    planner.reset()
    assert isinstance(planner.normal_guard.occupancy,SceneMemory)
    assert planner._stationary_track_history=={}
    assert planner._committed_static_traffic_envelope is None

def test_auxiliary_rear_source_failure_stops_an_active_maneuver_even_with_fresh_primary():
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    planner=DynamicPlanner.__new__(DynamicPlanner);planner.state='AVOID_ENTRY';planner.dynamic={'points':[(0.,0.,0.),(80.,3.5,0.)]}
    planner.coverage_provider=lambda:dict(auxiliary_ready=False)
    planner.stop=lambda reason:dict(blocked=True,reason=reason)
    result=planner.plan([(0.,0.,0.),(80.,0.,0.)],[],(0.,0.,0.),observation_valid=True,motion_authorized=True)
    assert result['blocked'] and result['reason']=='D_AUXILIARY_REAR_SENSOR_STALE'

def test_rear_cloud_waits_for_later_source_pose_and_attitude_without_inventing_an_epoch():
    import base64
    from collections import deque
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Header
    from edgenode_dynamic_tracking.ego_history import EgoHistory
    from edgenode_dynamic_overtake.rear_sensing import RearSensingNode,decode_scene
    worker=RearSensingNode.__new__(RearSensingNode);ns=2_000_000_000
    worker.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=ns+100_000_000))
    worker.ego=EgoHistory();worker.pending={};worker.prepared={};worker.frames={};worker.attitudes=deque();worker.errors=0
    h=Header();h.stamp.sec=2;h.frame_id='d_roof_lidar';cloud=create_cloud_xyz32(h,[[-10.,3.,-2.],[-20.,6.,-4.]])
    worker.cloud('roof',cloud);worker.process();assert ('roof',ns) in worker.pending and not worker.frames
    worker.attitudes.append((ns,0.,0.));worker.process()
    assert ('roof',ns) in worker.pending and ('roof',ns) in worker.prepared and not worker.frames
    worker.ego.add(ns-20_000_000,(10.,20.,0.),5.);worker.ego.add(ns+20_000_000,(10.2,20.,0.),5.)
    worker.process();assert not worker.pending and not worker.prepared and worker.errors==0
    row=worker.frames['roof'];assert row['source_ns']==ns and row['ego_source_pose']==pytest.approx((10.1,20.,0.))
    assert row['azimuth_sorted'] is True
    restored=decode_scene(dict(sensors=[row],auxiliary_ready=True));ray=restored['rear_sensors'][0]['ray']
    assert ray.source_ns==ns and np.array_equal(ray.xyz,np.array([[-10.,3.,-2.],[-20.,6.,-4.]])[np.argsort(np.arctan2([3.,6.],[-10.,-20.]))])

def test_on_demand_rear_ray_processing_requires_a_fresh_positive_request():
    import json
    from std_msgs.msg import String
    from edgenode_dynamic_overtake.rear_sensing import RearSensingNode
    worker=RearSensingNode.__new__(RearSensingNode);now=[2_000_000_000]
    worker.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=now[0]))
    worker.on_demand=True;worker.request_required=False
    worker.request_received_ns=None;worker.request_published_ns=None
    worker.pending={('roof',1_900_000_000):object()};worker.frames={'roof':dict(source_ns=1_900_000_000)};worker.errors=0
    worker.process()
    assert not worker.frames and worker.pending and not worker.evidence_active(now[0])
    worker.request(String(data=json.dumps(dict(published_ns=now[0],required=True))))
    assert worker.evidence_active(now[0])
    now[0]+=600_000_001
    assert not worker.evidence_active(now[0])
    worker.request(String(data=json.dumps(dict(published_ns=now[0],required=False))))
    assert not worker.evidence_active(now[0]) and not worker.frames

def test_on_demand_main_cdr_is_deserialized_only_after_a_fresh_request():
    import json
    from collections import deque
    from rclpy.serialization import serialize_message
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Header,String
    from edgenode_dynamic_tracking.ego_history import EgoHistory
    from edgenode_dynamic_overtake.rear_sensing import RearSensingNode
    worker=RearSensingNode.__new__(RearSensingNode);ns=2_000_000_000
    worker.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=ns+100_000_000))
    worker.on_demand=True;worker.request_required=False
    worker.request_received_ns=None;worker.request_published_ns=None
    worker.main_raw_latest=None;worker.roof_reference_latest=None
    worker.ego=EgoHistory();worker.attitudes=deque();worker.pending={};worker.frames={}
    worker.frame_faults={};worker.errors=0
    h=Header();h.stamp.sec=2;h.frame_id='/map'
    raw=serialize_message(create_cloud_xyz32(h,[[-10.,0.,-1.],[-20.,1.,-2.]]))
    worker.main_raw(raw);worker.process()
    assert worker.main_raw_latest is not None and not worker.pending and not worker.frames
    worker.ego.add(ns-20_000_000,(10.,20.,0.),5.)
    worker.ego.add(ns+20_000_000,(10.2,20.,0.),5.)
    worker.attitudes.append((ns,0.,0.))
    worker.request(String(data=json.dumps(dict(
        published_ns=ns+100_000_000,required=True))))
    events=[];worker.pub=object()
    worker.publish=lambda **kwargs:events.append(kwargs)
    worker.process()
    assert worker.main_raw_latest is None and not worker.pending
    assert worker.frames['main']['source_ns']==ns and worker.errors==0
    assert events==[dict(archive=False,drain=True)]

def test_speed_envelope_also_rejects_a_rear_vehicle_which_only_conflicts_at_lower_ego_speed():
    body=sonata_geometry();points=[(float(i),0.,0.) for i in range(81)];track=lead()
    track.update(center_xy=(-8.,0.),velocity_xy_mps=(15/3.6,0.),covariance=np.eye(4).tolist(),road_motion_conditioned=True)
    track['covariance']=(np.eye(4)*.001).tolist()
    fast=assess(points,(0.,0.,0.),20.,[track],body,now_ns=1_000_000_000,source_ns=1_000_000_000,acceleration_std=0.)
    interval=assess(points,(0.,0.,0.),20.,[track],body,now_ns=1_000_000_000,source_ns=1_000_000_000,acceleration_std=0.,minimum_speed_kmh=5.)
    assert fast['ready'] and not interval['ready'] and interval['reason']=='D_PREDICTED_TRAFFIC_CONFLICT'

def test_passed_vehicle_behind_does_not_limit_native_cruise_but_missing_or_ahead_location_remains_uncertain():
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    planner=DynamicPlanner.__new__(DynamicPlanner);pose=(10.,0.,0.)
    behind=dict(tracks=[dict(motion='MOVING',center_xy=(0.,0.))]);ahead=dict(tracks=[dict(motion='MOVING',center_xy=(20.,0.))])
    assert not planner._forward_uncertainty(behind,None,pose)
    assert planner._forward_uncertainty(ahead,None,pose)
    assert planner._forward_uncertainty(dict(tracks=[dict(motion='MOVING',missed=True)]),None,pose)
    from shapely.geometry import Polygon
    raw=[(20.,2.),(20.4,2.),(20.5,2.1),(20.5,2.4),
        (20.4,2.5),(20.,2.5),(19.9,2.4),(19.9,2.1)]
    current_raw_only=dict(tracker_session_id='session',tracks=[dict(
        id=2,motion='UNKNOWN',center_xy=(20.,2.),missed=False,
        usable=False,velocity_valid=False,age_s=.1,
        source_footprints_raw=[raw])])
    assert not planner._forward_uncertainty(current_raw_only,None,pose)
    # A missed UNKNOWN can use normal speed only when SceneMemory already
    # owns its exact retained raw surface.  Missing proof stays fail-closed.
    missed_raw_only=dict(current_raw_only)
    missed_raw_only['tracks']=[dict(current_raw_only['tracks'][0],missed=True)]
    assert planner._forward_uncertainty(missed_raw_only,None,pose)
    retained_raw=SimpleNamespace(vehicles={('session',2):dict(
        motion='UNKNOWN',shape=Polygon(raw),
        unclassified_raw_collision_only=True)})
    assert not planner._forward_uncertainty(missed_raw_only,retained_raw,pose)
    raw_only=SimpleNamespace(vehicles={('session',1):dict(
        motion='UNKNOWN',shape=Polygon([(20.,-1.),(21.,-1.),
            (21.,1.),(20.,1.)]),
        mapped_physical_infrastructure_raw_only=True)})
    assert not planner._forward_uncertainty({'tracks':[]},raw_only,pose)


def test_exact_unknown_shape_outside_route_does_not_apply_legacy_five_kmh_cap():
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    planner=DynamicPlanner.__new__(DynamicPlanner)
    planner.body=sonata_geometry()
    planner.config=SimpleNamespace(observation_padding_m=.1,
        obstacle_margin_m=.25,tracking_limit_m=.15)
    planner.dynamic_debug={};pose=(10.,0.,0.)
    route=[(float(x),0.,0.) for x in range(81)]
    outside=[(20.,2.),(20.4,2.),(20.5,2.1),(20.5,2.4),
        (20.4,2.5),(20.,2.5),(19.9,2.4),(19.9,2.1)]
    owner=dict(id=8,motion='UNKNOWN',center_xy=(20.2,2.25),
        missed=False,usable=True,velocity_valid=False,age_s=.1,
        source_footprints_raw=[outside])
    value=dict(tracker_session_id='session',tracks=[owner])
    assert not planner._forward_uncertainty(value,None,pose,route)
    proof=planner.dynamic_debug['forward_unknown_route_clear']
    assert proof['moving_traffic_not_relaxed']
    assert proof['rows'][0]['route_distance_m']>=\
        proof['rows'][0]['required_clearance_m']
    # The same exact UNKNOWN close to the route remains fail-closed.
    near=[(x,y-1.3) for x,y in outside]
    owner=dict(owner,center_xy=(20.2,.95),source_footprints_raw=[near])
    assert planner._forward_uncertainty(
        dict(value,tracks=[owner]),None,pose,route)
    # A current raw-only track uses the same exact corridor proof.  It may
    # preserve NORMAL speed off-route, but a same-lane shape must keep the
    # conservative reacquisition cap until motion classification matures.
    raw_only=dict(owner,motion='UNKNOWN',usable=False,velocity_valid=False,
        center_xy=(20.2,2.25),source_footprints_raw=[outside])
    assert not planner._forward_uncertainty(
        dict(value,tracks=[raw_only]),None,pose,route)
    raw_only=dict(raw_only,center_xy=(20.2,.95),
        source_footprints_raw=[near])
    assert planner._forward_uncertainty(
        dict(value,tracks=[raw_only]),None,pose,route)
    # A MOVING actor never consumes the UNKNOWN-only relaxation.
    owner=dict(owner,motion='MOVING',center_xy=(20.2,2.25),
        source_footprints_raw=[outside])
    assert planner._forward_uncertainty(
        dict(value,tracks=[owner]),None,pose,route)

def test_prepared_geometry_is_not_permission_and_current_rear_or_new_raw_hazard_rejects_it():
    import time
    from collections import OrderedDict
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    planner=DynamicPlanner.__new__(DynamicPlanner);planner._proposal_generation=1;planner.dynamic=None;planner.state='NORMAL';planner.dynamic_debug={}
    planner.config=SimpleNamespace(tracking_limit_m=.15,avoid_speed_kmh=20.,observation_padding_m=.1);planner.body=sonata_geometry()
    planner._map_sweep_cache=OrderedDict();planner._fixed_sweep_cache=OrderedDict();planner._inflate=lambda p,m:p
    planner.normal_guard=SimpleNamespace(plan=lambda *args,**kwargs:dict(blocked=False),occupancy=SimpleNamespace(static=SimpleNamespace(tracks=[])))
    path=[(float(i),0.,0.) for i in range(61)]
    probe=SimpleNamespace(dynamic=dict(points=path,approach_end_s=8.),pair=SimpleNamespace(side='left',original_index=__import__('edgenode_planning.lane_geometry',fromlist=['PolylineIndex']).PolylineIndex(path)),selected=object(),_road_area=object(),_map_sweep_cache={},_fixed_sweep_cache={})
    planner.network=SimpleNamespace(boundaries=object(),road_corridor=object());planner._geometry_context=lambda:('stable_map',)
    proposal=dict(executable=False,accepted_geometry=True,generation=1,current_link='native',tracker_session='s',lead_id=1,dynamic=probe.dynamic,pair=probe.pair,selected=probe.selected,owner_map_context=planner._map_identity(),config=planner.config,body=planner.body,map_proofs=[],fixed_sweeps=[])
    value=dict(source_stamp_ns=time.time_ns(),tracker_session_id='s',tracks=[]);lead_row=dict(track=dict(id=1));kwargs=dict(current_link_id='native',speed_kmh=18.,actual_curvature=0.)
    planner._rear_proof=lambda *args:dict(proven=False)
    assert not planner._admit_proposal(proposal,path,[],(0.,0.,0.),lead_row,value,kwargs)
    assert planner.dynamic is None and planner.state=='NORMAL'
    planner._rear_proof=lambda *args:dict(proven=True);seen=[]
    def current_hazard(points,obstacles,speed,**kwargs):
        seen.extend(obstacles);return 'BODY_COLLISION'
    planner._path_safety=current_hazard
    planner._body_safety=lambda *args:'' # the new wall is ahead, not at Ego
    # Independent prediction may finish before the joined path check; neither
    # successful prediction nor prepared geometry permits a hazardous path.
    planner._dynamic_rollout=lambda *args:''
    new_wall=[(10.,-1.),(12.,-1.),(12.,1.),(10.,1.)]
    assert not planner._admit_proposal(proposal,path,[new_wall],(0.,0.,0.),lead_row,value,kwargs)
    assert seen and planner.dynamic is None and planner.state=='NORMAL' and planner.selected is None
    assert planner.dynamic_debug['proposal_rejected']=='BODY_COLLISION'


def test_late_lane_position_is_safe_infeasibility_and_native_tail_covers_timed_handoff():
    pair=LanePair([(0.,0.,0.),(143.,0.,0.)],[(0.,3.5,0.),(143.,3.5,0.)],[('native','adjacent')],'left',[143.])
    body=sonata_geometry()
    with pytest.raises(ValueError,match='ENTRY_SPACE'):maneuver(pair,(130.,0.,0.),0.,20.,lead(),body)
    m=maneuver(pair,(5.,0.,0.),0.,20.,lead(),body)
    assert m['native_handoff_tail_m']>=20/3.6*2.+3.
    assert m['points'][-1][0]==pytest.approx(m['return_end_s']+m['native_handoff_tail_m'])


def test_independent_rear_ingress_uses_process_worker_without_mutating_planning_state(monkeypatch):
    import json,threading
    from concurrent.futures import Future
    from std_msgs.msg import String
    import edgenode_dynamic_overtake.node as module
    node=module.DynamicPlanningNode.__new__(module.DynamicPlanningNode)
    node._d_input_lock=threading.RLock();node._d_drained=0;node.traffic={'source_stamp_ns':1_900_000_000,'tracker_session_id':'test'};node.rear={};node.rear_history=module.RearHistory();node.rear_errors=0
    node._d_rear_wire=None;node._d_rear_wire_published_ns=0
    node._d_rear_wire_fault=False;node._d_rear_wire_lock=threading.Lock()
    node._d_rear_decode_future=None;node._d_rear_decode_key=None
    node._d_rear_decode_completed=0;node._d_rear_decode_required=False
    node._d_rear_decode_lock=threading.RLock()
    node._d_rear_decode_condition=threading.Condition(
        node._d_rear_decode_lock)
    node._d_rear_decoded_inbox=None;node._d_rear_ingress_decoding=False
    now=2_000_000_000
    node.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=now))
    monkeypatch.setattr(module,'implementation_sha256',lambda:'test')
    def scene(pub,source):return String(data=json.dumps(dict(implementation_sha256='test',published_ns=pub,auxiliary_source_ns=source,auxiliary_ready=True)))
    monkeypatch.setattr(module,'decode_scene',lambda v:dict(evidence_published_ns=v['published_ns'],auxiliary_source_ns=v['auxiliary_source_ns'],auxiliary_ready=True,auxiliary_groups=[],rear_sensors=[dict(name='d_roof_hdl64',ray=RaySupport([[-10.,0.,-2.]],v['auxiliary_source_ns']))]))
    class Executor:
        def __init__(self):self.values=[]
        def submit(self,fn,value):
            self.values.append(value);future=Future();future.set_result(fn(value));return future
    executor=Executor();node._d_rear_decode_executor=executor
    class ProposalExecutor:
        def submit(self,*args):pytest.fail(
            'rear ingress must not compete with immutable proposal work')
    node.avoidance_planner=SimpleNamespace(_proposal_executor=ProposalExecutor())
    requests=[];node._d_rear_request_pub=SimpleNamespace(
        publish=lambda msg:requests.append(json.loads(msg.data)))
    old=scene(now-300_000_000,now-700_000_000);new=scene(now-10_000_000,now-100_000_000)
    node.rear_scene(old);assert not node.coverage()['auxiliary_ready']
    node.rear_scene(new);node._advance_rear_decode(False)
    assert not node.coverage()['auxiliary_ready'] and not executor.values
    node._d_rear_decode_required=True
    assert node._queue_rear_decode_from_ingress(json.loads(new.data))
    assert node.rear=={} # Decoded mailbox is still private to Planning owner.
    assert node._d_rear_decoded_inbox is not None
    node._advance_rear_decode(True)
    assert node.coverage()['auxiliary_ready'] and node._d_drained==0
    assert executor.values==[json.loads(new.data)]
    # A transport heartbeat over the same immutable source is not another
    # physical frame and must not consume the isolated decode worker.
    heartbeat=scene(now,now-100_000_000)
    node.rear_scene(heartbeat);node._advance_rear_decode(True)
    assert executor.values==[json.loads(new.data)]
    node.rear_scene(old);assert node.rear['auxiliary_source_ns']==now-100_000_000
    node.rear_scene(scene(now+1,now-700_000_000))
    node._advance_rear_decode(True);node._advance_rear_decode(True)
    assert not node.coverage()['auxiliary_ready']
    assert requests[0]['required'] is False and any(
        request['required'] is True for request in requests[1:])


def test_rear_ingress_continues_with_latest_wire_before_owner_collection(monkeypatch):
    import json,threading
    from concurrent.futures import Future
    from std_msgs.msg import String
    import edgenode_dynamic_overtake.node as module
    node=module.DynamicPlanningNode.__new__(module.DynamicPlanningNode)
    node.traffic={'source_stamp_ns':1_900_000_000,
        'tracker_session_id':'test'}
    node.rear={};node.rear_history=module.RearHistory();node.rear_errors=0
    node._d_rear_wire=None;node._d_rear_wire_published_ns=0
    node._d_rear_wire_fault=False;node._d_rear_wire_lock=threading.Lock()
    node._d_rear_decode_future=None;node._d_rear_decode_key=None
    node._d_rear_decode_completed=0;node._d_rear_decode_required=True
    node._d_rear_decode_lock=threading.RLock()
    node._d_rear_decode_condition=threading.Condition(
        node._d_rear_decode_lock)
    node._d_rear_decoded_inbox=None;node._d_rear_ingress_decoding=False
    node._d_rear_commit_wait_after_source_ns=None
    node._d_source_wakeup=None
    node.get_clock=lambda:SimpleNamespace(
        now=lambda:SimpleNamespace(nanoseconds=2_000_000_000))
    monkeypatch.setattr(module,'implementation_sha256',lambda:'test')
    def decoded(value):
        return dict(evidence_published_ns=value['published_ns'],
            auxiliary_source_ns=value['auxiliary_source_ns'],
            auxiliary_ready=True,auxiliary_groups=[],rear_sensors=[dict(
                name='d_roof_hdl64',ray=RaySupport([[-10.,0.,-2.]],
                    value['auxiliary_source_ns']))])
    class Executor:
        def __init__(self):self.jobs=[]
        def submit(self,fn,value):
            future=Future();self.jobs.append((future,value));return future
    executor=Executor();node._d_rear_decode_executor=executor
    node.avoidance_planner=SimpleNamespace(_proposal_executor=None)
    node._d_rear_request_pub=SimpleNamespace(publish=lambda msg:None)
    def scene(pub,source):
        return String(data=json.dumps(dict(implementation_sha256='test',
            published_ns=pub,auxiliary_source_ns=source,
            auxiliary_ready=True)))
    first=scene(1_950_000_000,1_940_000_000)
    latest=scene(1_990_000_000,1_980_000_000)
    node.rear_scene(first)
    assert len(executor.jobs)==1
    node.rear_scene(latest)
    assert len(executor.jobs)==1
    first_future,first_value=executor.jobs[0]
    first_future.set_result(decoded(first_value))
    assert len(executor.jobs)==2
    assert node.rear=={}
    latest_future,latest_value=executor.jobs[1]
    assert latest_value==json.loads(latest.data)
    latest_future.set_result(decoded(latest_value))
    assert node._d_rear_decoded_inbox['auxiliary_source_ns']==1_980_000_000
    node._advance_rear_decode(True)
    assert node.rear['auxiliary_source_ns']==1_980_000_000


def test_lane_clearance_uses_more_space_without_shrinking_vehicle_or_uncertainty():
    from edgenode_dynamic_overtake.lane_clearance import clearance_pair,parallel_clearance
    from edgenode_planning.lattice_path import curvatures
    pair=LanePair([(0.,0.,0.),(143.,0.,0.)],[(0.,3.5,0.),(143.,3.5,0.)],[('native','adjacent')],'left',[143.])
    track=lead();track.update(road_motion_conditioned=True,covariance=np.diag((.025,.01,.15,.005)).tolist())
    body=sonata_geometry();center=parallel_clearance(pair,track,body);shifted=clearance_pair(pair,.35);reserved=parallel_clearance(shifted,track,body)
    assert not center['proven'] and reserved['minimum_gap_m']>center['minimum_gap_m']+.34
    assert pair.adjacent[0][1]==3.5 and shifted.adjacent[0][1]==pytest.approx(3.85)
    assert shifted.ids==pair.ids and shifted.original==pair.original
    m=maneuver(shifted,(5.,0.,0.),0.,20.,track,body)
    assert max(map(abs,curvatures(m['points'])))*(20/3.6)**2<1.5
    with pytest.raises(ValueError):clearance_pair(pair,.8)


def test_dynamic_input_admission_is_before_source_and_observation_decisions():
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    p=DynamicPlanner.__new__(DynamicPlanner);p.state='NORMAL';p.dynamic=None;p.input_admitter=lambda:events.append('take_complete_source')
    events=[];p.coverage_provider=lambda:(events.append('read_coverage') or {})
    p.traffic_provider=lambda:(events.append('read_tracks') or dict(ready=False,source_stamp_ns=None))
    p._result=lambda points,**kwargs:dict(points=points,**kwargs)
    # This contract concerns admission order, not the retained NORMAL safety
    # implementation reached by an unavailable tracking snapshot.
    p._follow=lambda reference,*args,**kwargs:p._result(reference)
    p.plan([(0.,0.,0.),(80.,0.,0.)],[],(0.,0.,0.),observation_valid=False)
    assert events==['take_complete_source','read_coverage','read_tracks']


def test_lossless_ray_pointer_retains_exact_coordinates_epoch_and_detects_corruption(tmp_path,monkeypatch):
    import edgenode_dynamic_overtake.ray_transport as transport
    from edgenode_dynamic_overtake.rear_sensing import decode_scene
    monkeypatch.setattr(transport,'ROOT',tmp_path/'owned')
    xyz=np.array([[-10.125,3.4,-2.1],[-21.,6.7,-4.2]],dtype='<f8');files=transport.RayFiles();ref=files.write(xyz.tobytes(),2_000_000_000,'roof')
    assert np.array_equal(transport.read(ref,2_000_000_000),xyz)
    with pytest.raises(ValueError,match='immutable'):files.write((xyz+1).tobytes(),2_000_000_000,'roof')
    with pytest.raises(ValueError,match='epoch'):transport.read(ref,2_000_000_001)
    transport.verify_inline(xyz.tobytes(),2_000_000_000,ref)
    with pytest.raises(ValueError,match='archive'):transport.verify_inline((xyz+1).tobytes(),2_000_000_000,ref)
    from pathlib import Path
    Path(ref['path']).write_bytes(b'bad')
    with pytest.raises(ValueError,match='integrity'):transport.read(ref,2_000_000_000)
    Path(ref['path']).unlink()
    with pytest.raises(FileNotFoundError):transport.read(ref,2_000_000_000)


def test_maneuver_tail_can_reserve_the_full_control_rollout_plus_lookahead():
    pair=LanePair([(0.,0.,0.),(143.,0.,0.)],[(0.,3.5,0.),(143.,3.5,0.)],[('native','adjacent')],'left',[143.])
    m=maneuver(pair,(5.,0.,0.),0.,20.,lead(),sonata_geometry(),minimum_handoff_tail_m=19.)
    assert m['native_handoff_tail_m']>=19. and m['points'][-1][0]==pytest.approx(m['return_end_s']+19.)


def test_deadline_deferral_keeps_source_clock_and_never_defers_fault_or_expired_input():
    from edgenode_dynamic_overtake.deadline import should_defer
    ns=2_000_000_000;source=ns-450_000_000
    status=dict(source_stamp_ns=source,frame_received_ns=source,published_ns=ns-10_000_000)
    guard=SimpleNamespace(max_age_ns=600_000_000,timeout_ns=600_000_000,matched=(status,[],ns-100_000_000,ns-100_000_000),status=status,steady_time_ns=lambda:ns)
    node=SimpleNamespace(sensor_guard=guard,latest_pose_stamp_ns=ns-20_000_000,traffic=dict(ready=True,source_stamp_ns=ns-100_000_000),_sensor_pause=None,sensor_reason=lambda now:'',coverage=lambda:dict(auxiliary_ready=True,auxiliary_source_ns=ns-100_000_000,evidence_published_ns=ns-10_000_000,rear_sensors=[]))
    deferred,remaining=should_defer(node,ns,.25);assert deferred and remaining==pytest.approx(.15)
    assert guard.matched[0]['source_stamp_ns']==source
    status['source_stamp_ns']=status['frame_received_ns']=ns-100_000_000
    assert not should_defer(node,ns,.25)[0]
    node.sensor_reason=lambda now:'SENSOR_FRAME_IDENTITY_CHANGED'
    assert not should_defer(node,ns,.25)[0]
    node.sensor_reason=lambda now:'';status['source_stamp_ns']=ns-610_000_000
    assert not should_defer(node,ns,.25)[0]


def test_auxiliary_new_complete_frame_emits_immediately_but_heartbeat_never_renews_source():
    import json
    from edgenode_dynamic_overtake.auxiliary_frame import AuxiliaryAdmission
    from edgenode_dynamic_overtake.rear_sensing import RearSensingNode
    from edgenode_planning.sensor_readiness import footprint_digest
    from std_msgs.msg import String
    ns=2_000_000_000;now=[ns+100_000_000]
    status=dict(schema_version=1,clock='ros',session_id='a'*32,status_seq=1,frame_seq=1,fault_seq=0,state='READY_EMPTY',source_stamp_ns=ns,frame_received_ns=ns,published_ns=now[0],cluster_count=0,obstacle_digest=footprint_digest('map',ns,[]),fault_history=[])
    def message():return String(data=json.dumps(dict(schema_version=1,frame_id='map',status=dict(status),points=[])))
    worker=RearSensingNode.__new__(RearSensingNode);worker.auxiliary=AuxiliaryAdmission();events=[]
    worker.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=now[0]))
    worker.publish=lambda **kwargs:events.append(kwargs)
    worker.rear_frame(message());assert events==[dict(archive=False,drain=False)] and worker.auxiliary.snapshot(now[0])['ready']
    now[0]+=100_000_000;status.update(status_seq=2,published_ns=now[0]);worker.rear_frame(message());assert len(events)==1
    assert worker.auxiliary.snapshot(now[0])['source_ns']==ns
    now[0]+=100_000_000;status.update(status_seq=3,frame_seq=2,source_stamp_ns=now[0],frame_received_ns=now[0],published_ns=now[0],obstacle_digest=footprint_digest('map',now[0],[]));worker.rear_frame(message());assert len(events)==2
    prior=now[0];now[0]+=50_000_000;status.update(status_seq=4,fault_seq=1,state='LOCALIZATION_UNAVAILABLE',published_ns=now[0],fault_history=[dict(seq=1,state='LOCALIZATION_UNAVAILABLE')]);worker.rear_frame(message())
    snapshot=worker.auxiliary.snapshot(now[0]);assert snapshot['ready'] and snapshot['source_ns']==prior
    now[0]=prior+610_000_000;assert not worker.auxiliary.snapshot(now[0])['ready']


def test_auxiliary_digest_corruption_latches_and_cannot_be_hidden_by_a_later_good_frame():
    import json
    from edgenode_dynamic_overtake.auxiliary_frame import AuxiliaryAdmission
    from edgenode_planning.sensor_readiness import footprint_digest
    ns=2_000_000_000;gate=AuxiliaryAdmission()
    status=dict(schema_version=1,clock='ros',session_id='b'*32,status_seq=1,frame_seq=1,fault_seq=0,state='READY_EMPTY',source_stamp_ns=ns,frame_received_ns=ns,published_ns=ns,cluster_count=0,obstacle_digest='0'*64,fault_history=[])
    def value():return json.dumps(dict(schema_version=1,frame_id='map',status=dict(status),points=[]))
    gate.accept(value(),ns);assert not gate.snapshot(ns)['ready']
    status.update(status_seq=2,obstacle_digest=footprint_digest('map',ns,[]));gate.accept(value(),ns)
    assert not gate.snapshot(ns)['ready'] and gate.snapshot(ns)['reason']=='INVALID_SENSOR_FRAME'


def test_more_lateral_clearance_reserves_more_transition_distance_without_raising_acceleration():
    from edgenode_dynamic_overtake.lane_clearance import clearance_pair
    from edgenode_dynamic_overtake.trajectory import transition_length
    from edgenode_planning.lattice_path import curvatures
    pair=LanePair([(0.,0.,0.),(143.,0.,0.)],[(0.,3.5,0.),(143.,3.5,0.)],[('native','adjacent')],'left',[143.])
    shifted=clearance_pair(pair,.5);pose=(5.,0.,0.)
    assert transition_length(shifted,pose,20.)>transition_length(pair,pose,20.)
    m=maneuver(shifted,pose,0.,20.,lead(),sonata_geometry())
    assert max(map(abs,curvatures(m['points'])))*(20/3.6)**2<1.4


def test_view_consistent_partial_face_rejects_prediction_on_the_wrong_side_of_visible_surface():
    from edgenode_dynamic_overtake.vehicle_observation import vehicle_observation
    from edgenode_dynamic_tracking.vehicle_observation import vehicle_observation as completed_c
    from edgenode_dynamic_tracking.kinematics import Observation
    matcher=SimpleNamespace(links=[dict(idx='native',points=[(0.,0.,0.),(100.,0.,0.)],_bbox=(0.,-2.,100.,2.))],bbox_candidate=lambda *args:True)
    for side in (-1.,1.):
        face=((20.,.6*side),(24.6,.6*side),(24.6,1.06*side),(20.,1.06*side))
        raw=Observation((22.3,.83*side),(face,));arguments=dict(predicted_centers=[(22.3,1.66*side)])
        before,_=completed_c(raw,(40.,5.*side,0.),matcher,**arguments)
        after,debug=vehicle_observation(raw,(40.,5.*side,0.),matcher,**arguments)
        assert abs(before.center_xy[1])>1. and abs(after.center_xy[1])<1e-8
        assert after.footprints is before.footprints and after.model_width_m==before.model_width_m
        assert debug['view_constraints'] and debug['raw_collision_solids_unchanged']


def test_joint_visible_parts_keep_one_existing_vehicle_id_but_separate_adjacent_cars():
    from edgenode_dynamic_overtake.view_tracker import ViewConsistentTracker,joint_surface_support
    from edgenode_dynamic_overtake.road_kinematics import RoadObstacleTracking
    from edgenode_dynamic_tracking.kinematics import Observation
    def rect(x0,x1,y0,y1):return ((x0,y0),((x0+x1)/2,y0),(x1,y0),(x1,(y0+y1)/2),(x1,y1),((x0+x1)/2,y1),(x0,y1),(x0,(y0+y1)/2))
    p=ViewConsistentTracker.__new__(ViewConsistentTracker);p.matcher=SimpleNamespace(links=[dict(idx='native',points=[(0.,0.,0.),(100.,0.,0.)],_bbox=(0.,-2.,100.,8.))],bbox_candidate=lambda *args:True)
    p.filter=RoadObstacleTracking(heading_provider=lambda center:0.);p.length_prior=4.93;p.width_prior=2.12;p.reset()
    def frame(ns,parts):return dict(status=dict(source_stamp_ns=ns),points=[v for part in parts for v in part],objects=[dict(center_xy=np.asarray(part).mean(axis=0).tolist(),footprint_indices=[i],point_count=50) for i,part in enumerate(parts)])
    for i in range(30):
        center=20.+i*.2;p.update(frame(1_000_000_000+i*100_000_000,[rect(center-2.465,center+2.465,-1.06,1.06)]),(center+7.,6.,0.))
    center+=.2;parts=[rect(center+2.,center+2.45,.5,1.06),rect(center-2.4,center+.9,-1.06,1.06)]
    p.update(frame(4_000_000_000,parts),(center+7.,6.,0.));assert len(p.filter.tracks)==1
    track=next(iter(p.filter.tracks.values()));assert track.identifier==1 and len(track.observation.footprints)==2 and track.observed_ns==4_000_000_000
    first=Observation((center,0.),(rect(center-2.465,center+2.465,-1.06,1.06),));adjacent=Observation((center,3.5),(rect(center-2.465,center+2.465,2.44,4.56),))
    assert not joint_surface_support(first,adjacent,p.matcher,4.93,2.12)
    ahead=Observation((center+7.,0.),(rect(center+4.535,center+9.465,-1.06,1.06),))
    assert not joint_surface_support(first,ahead,p.matcher,4.93,2.12)


def test_partial_side_support_does_not_invent_front_face_or_shrink_unobserved_position_covariance():
    from edgenode_dynamic_overtake.vehicle_observation import PartialVehicleObservation
    from edgenode_dynamic_overtake.road_kinematics import RoadObstacleTracking
    from edgenode_dynamic_tracking.kinematics import Observation
    tracker=RoadObstacleTracking(heading_provider=lambda center:0.)
    for i in range(30):tracker.update(1_000_000_000+i*100_000_000,[Observation((20.+i*.2,0.),(),model_length_m=4.93,model_width_m=2.12)])
    track=tracker.tracks[1];predicted=track.state[0]+track.state[2]*.1;before=track.covariance.copy();history=len(track.history)
    partial=PartialVehicleObservation((predicted,0.),(),None,4.93,2.12,((0.,1.),),(((1.,0.),predicted-1.,predicted+1.),))
    tracker.update(4_000_000_000,[partial]);track=tracker.tracks[1]
    assert len(tracker.tracks)==1 and track.state[0]==pytest.approx(predicted,abs=1e-8)
    assert track.covariance[0,0]>before[0,0] and len(track.history)==history
    assert track.observed_ns==4_000_000_000 and np.linalg.eigvalsh(track.covariance).min()>0.


def test_single_observed_axis_motion_never_claims_hidden_lateral_certainty_or_static_proof():
    from edgenode_dynamic_overtake.road_kinematics import RoadObstacleTracking
    from edgenode_dynamic_overtake.vehicle_observation import PartialVehicleObservation
    moving=RoadObstacleTracking(heading_provider=lambda center:0.)
    parked=RoadObstacleTracking(heading_provider=lambda center:0.)
    for i in range(41):
        ns=1_000_000_000+i*100_000_000
        for model,speed in [(moving,10/3.6),(parked,0.)]:
            x=20.+speed*i*.1
            observation=PartialVehicleObservation((x,0.),(),None,4.93,2.12,((1.,0.),),(((0.,1.),-.3,.3),))
            model.update(ns,[observation])
    car=moving.tracks[1];still=parked.tracks[1]
    assert car.motion=='MOVING' and not car.history and car.state[2]==pytest.approx(10/3.6,abs=.1)
    assert car.covariance[3,3]>=9. and car.covariance[1,1]>=moving.measurement_var
    assert car.axis_motion_evidence['basis'].startswith('OBSERVED_POSITION_AXIS')
    assert still.motion=='UNKNOWN' and not still.history
    assert np.linalg.eigvalsh(car.covariance).min()>0.


def test_fixed_sensor_pairs_never_reuse_or_pair_different_source_epochs():
    from edgenode_dynamic_overtake.shared_view import SourcePairs
    pair=SourcePairs()
    def frame(ns):return dict(status=dict(source_stamp_ns=ns),points=[])
    pair.add('main',frame(1_000_000_000));pair.add('roof',frame(1_040_000_000));assert pair.take() is None
    pair.add('roof',frame(1_001_000_000));result=pair.take()
    assert result['status']['source_stamp_ns']==1_000_000_000 and result['d_roof_source_frame']['status']['source_stamp_ns']==1_001_000_000
    pair.add('main',frame(1_000_000_000));assert pair.take() is None
    for i in range(20):pair.add('main',frame(2_000_000_000+i*100_000_000))
    assert len(pair.pending['main'])==8


def test_shared_sensor_surface_union_keeps_every_raw_piece_and_separates_two_actual_car_sizes():
    from edgenode_dynamic_overtake.shared_view import join_shared_surfaces
    from edgenode_dynamic_tracking.kinematics import Observation
    def rectangle(x,y,length,width):return ((x-length/2,y-width/2),(x+length/2,y-width/2),(x+length/2,y+width/2),(x-length/2,y+width/2))
    matcher=SimpleNamespace(links=[dict(idx='native',points=[(0.,0.,0.),(100.,0.,0.)],_bbox=(0.,-2.,100.,2.))],bbox_candidate=lambda *args:True)
    main=Observation((18.8,0.),(rectangle(18.8,0.,.4,1.2),))
    roof=Observation((20.,0.),(rectangle(20.,0.,4.93,2.12),))
    adjacent=Observation((20.,3.8),(rectangle(20.,3.8,4.93,2.12),))
    ahead=Observation((26.,0.),(rectangle(26.,0.,4.93,2.12),))
    joined=join_shared_surfaces([main],[roof,adjacent,ahead],matcher,4.93,2.12)
    assert len(joined)==3 and joined[0].footprints==main.footprints+roof.footprints
    assert adjacent in joined and ahead in joined
def test_validation_budget_expires_without_execution_and_follow_deferral_never_admits():
    from edgenode_dynamic_overtake.deadline import ValidationBudget
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    budget=ValidationBudget(.27,.25)
    budget.record(10.,.5)
    assert budget.estimate(11.)==pytest.approx(.52)
    assert budget.estimate(12.1)==pytest.approx(.29)
    planner=object.__new__(DynamicPlanner);planner.lateral_admission_allowed=False;planner.dynamic_debug={}
    assert not planner._try_entry(None,None,None,None,None,{})
    assert planner.dynamic_debug['lateral_admission_deferred_for_safe_follow']

def test_return_space_reservation_includes_measured_acceleration_delay():
    pair=LanePair([(0.,0.,0.),(200.,0.,0.)],[(0.,3.5,0.),(200.,3.5,0.)],[('native','adjacent')],'left',[200.])
    body=sonata_geometry();target=lead()
    constant=maneuver(pair,(5.,0.,0.),0.,20.,target,body)
    accelerating=maneuver(pair,(5.,0.,0.),0.,20.,target,body,initial_speed_kmh=10.)
    assert accelerating['nominal_return_start_s']>constant['nominal_return_start_s']+3.
    def gap(plan,penalty):
        elapsed=(plan['nominal_return_start_s']-5.)/(20/3.6)+penalty
        return plan['nominal_return_start_s']-body.rear_overhang_m-35.-10/3.6*elapsed-4.93/2
    reserve=accelerating['return_time_uncertainty_reserve_m']
    assert gap(constant,accelerating['acceleration_time_penalty_s'])<8.+reserve
    assert gap(accelerating,accelerating['acceleration_time_penalty_s'])>=9.+reserve-1e-6

def test_fixed_user_sensor_origin_and_same_physical_body_belt_reject_legacy(tmp_path):
    from edgenode_dynamic_overtake.fixed_sensor_calibration import sensor_profiles
    sensors=sensor_profiles();rear=sensors['roof']
    assert rear['offset_x_m']==pytest.approx(.431) and rear['offset_z_m']==pytest.approx(1.078)
    assert rear['minimum_belt_z']==pytest.approx(-.868) and rear['maximum_belt_z']==pytest.approx(-.368)
    for row in sensors.values():
        assert row['minimum_belt_z']+row['offset_z_m']==pytest.approx(.21)
        assert row['maximum_belt_z']+row['offset_z_m']==pytest.approx(.71)
    target=np.array((-12.-rear['offset_x_m'],3.8));ray=RaySupport([[*(2*target),-1.2],[*(3*target),-1.8]],2_000_000_000)
    assert ray.support(target,now_ns=2_000_000_000,minimum_belt_z=rear['minimum_belt_z'],maximum_belt_z=rear['maximum_belt_z'])['proven']
    assert not ray.support((-12.,3.8),now_ns=2_000_000_000,minimum_belt_z=rear['minimum_belt_z'],maximum_belt_z=rear['maximum_belt_z'])['proven']
    legacy=tmp_path/'old.json';legacy.write_text('{}')
    with pytest.raises(ValueError,match='snapshot integrity'):sensor_profiles(legacy)

def test_changed_sensor_frame_latches_and_never_reuses_old_ray_permission():
    from edgenode_dynamic_overtake.rear_sensing import RearSensingNode
    from sensor_msgs.msg import PointCloud2
    worker=RearSensingNode.__new__(RearSensingNode);worker.frames={'roof':{'source_ns':1}};worker.errors=0;worker.pending={};worker.frame_faults={}
    msg=PointCloud2();msg.header.frame_id='old_roof';worker.cloud('roof',msg)
    assert worker.frame_faults['roof']=='FIXED_SENSOR_FRAME_MISMATCH' and not worker.frames
    msg.header.frame_id='d_roof_lidar';worker.cloud('roof',msg)
    assert worker.frame_faults and not worker.pending

def test_inferred_vehicle_center_requires_native_support_but_lane_crossing_remains_possible():
    from edgenode_dynamic_overtake.vehicle_observation import vehicle_observation
    from edgenode_dynamic_tracking.kinematics import Observation
    def link(y):return dict(idx=str(y),points=[(0.,y,0.),(100.,y,0.)],_bbox=(0.,y-2.2,100.,y+2.2))
    matcher=SimpleNamespace(links=[link(0.)],bbox_candidate=lambda *args:True)
    wall=Observation((22.,2.0),(((20.,1.98),(24.,1.98),(24.,2.03),(20.,2.03)),))
    fitted,debug=vehicle_observation(wall,(10.,-4.,0.),matcher)
    assert fitted is None and debug['reason']=='D_INFERRED_VEHICLE_CENTER_HAS_NO_NATIVE_TRAFFIC_SUPPORT' and debug['raw_collision_solids_unchanged']
    matcher.links.append(link(3.8));car=Observation((22.,1.9),(((19.535,.84),(24.465,.84),(24.465,2.96),(19.535,2.96)),))
    fitted,_=vehicle_observation(car,(10.,-4.,0.),matcher)
    assert fitted is not None and fitted.center_xy==pytest.approx((22.,1.9)) and fitted.footprints is car.footprints



def test_d_dynamic_command_bound_limits_physical_acceleration_with_speed_overshoot():
    from edgenode_dynamic_overtake.command_envelope import command_limit
    for speed in (0.,10.,20.,20.6395458,25.,30.):
        bound=command_limit(speed,20.,2.84,.610865,.7)
        assert 0.<bound<=.7
        assert ((max(speed,20.)+1.)/3.6)**2*math.tan(bound*.610865)/2.84<=1.35+1e-12
    for invalid in (math.nan,math.inf):
        with pytest.raises(ValueError):command_limit(invalid,20.,2.84,.610865,.7)


def test_d_rollout_command_clip_matches_actual_sign_conversion_without_changing_geometry():
    from edgenode_dynamic_overtake.command_envelope import BoundedPurePursuit,command_limit
    from edgenode_control.pure_pursuit import PurePursuit
    from edgenode_control.steering_command import to_morai_front_steer
    pp=PurePursuit();limit=command_limit(20.64,20.,pp.wheelbase_m,pp.max_wheel_angle_rad,.7)
    for side in (-1.,1.):
        path=[(i*.3,side*.03*(i*.3)**2,0.) for i in range(100)]
        original=pp.compute(path,0.,0.,0.,3.)
        clipped=BoundedPurePursuit(pp,limit).compute(path,0.,0.,0.,3.)
        assert original is not None and abs(original['steering_normalized'])>limit
        assert to_morai_front_steer(original['steering_normalized'],-1.,limit)==to_morai_front_steer(clipped['steering_normalized'],-1.,.7)
        for key in original.keys()-{'steering_normalized'}:assert clipped[key]==original[key]


def test_d_control_cap_is_scoped_to_dynamic_control_cycle_and_preserves_normal_static(monkeypatch):
    import json,rclpy
    from std_msgs.msg import String
    from edgenode_control.control_node import ControlNode
    from edgenode_dynamic_overtake.guarded_control import GuardedControl
    rclpy.init();node=GuardedControl();seen=[]
    try:
        node.current_speed_kmh=20.64;node.target_speed_kmh=20.
        def observe(self):
            seen.append((self._avoidance_state,self.get_parameter('max_front_steer_normalized').value,self.get_parameter('command_timeout_sec').value))
        monkeypatch.setattr(ControlNode,'control_loop',observe)
        for state,strategy in [('NORMAL','NORMAL'),('AVOID_ENTRY','LANE_CANDIDATES'),('NORMAL','DYNAMIC_OVERTAKE')]:
            node._avoidance_state=state;node.d_debug(String(data=json.dumps(dict(selected_strategy=strategy))))
            node.control_loop();assert node._avoidance_state==state
            assert node.get_parameter('max_front_steer_normalized').value==.7
        assert seen[:2]==[('NORMAL',.7,.6),('AVOID_ENTRY',.7,.6)]
        assert seen[2][0]=='DYNAMIC_OVERTAKE' and 0.<seen[2][1]<.7 and seen[2][2]==.6
        hold_targets=[]
        monkeypatch.setattr(ControlNode,'control_loop',
            lambda self:hold_targets.append(self.target_speed_kmh))
        node.current_speed_kmh=1.4;node.target_speed_kmh=0.
        node.d_debug(String(data=json.dumps(dict(selected_strategy='DYNAMIC_OVERTAKE',
            state='RETURN',blocked=False,kinematic_time_hold=True,
            committed_path_braking_hold=True))))
        node.control_loop()
        assert hold_targets==[.051] and node.target_speed_kmh==0.
        node.d_debug(String(data=json.dumps(dict(
            selected_strategy='DYNAMIC_OVERTAKE',state='AVOID_ENTRY',
            blocked=False,kinematic_time_hold=False,
            committed_path_braking_hold=True))))
        node.control_loop()
        assert hold_targets[-1]==.051 and node.target_speed_kmh==0.
        node.current_speed_kmh=.1;node.control_loop()
        assert hold_targets[-1]==0. and node.target_speed_kmh==0.
        node.d_debug(String(data='invalid'));assert node._d_active
        node.d_debug(String(data='{"selected_strategy":"NORMAL"}'));assert not node._d_active
        assert not node._d_time_hold_path_steering
        assert not node._d_committed_path_braking_hold
    finally:node.destroy_node();rclpy.shutdown()


def test_phase_f_preparation_brake_settles_without_weakening_safety_braking():
    from edgenode_dynamic_overtake.guarded_control import (\
        phase_f_preparation_brake_limit)
    assert phase_f_preparation_brake_limit(30.,30.9,.8)==.08
    assert phase_f_preparation_brake_limit(30.,33.7,.8)==.08
    assert .08<phase_f_preparation_brake_limit(30.,35.,.8)<.8
    assert phase_f_preparation_brake_limit(30.,36.,.8)==.8
    assert phase_f_preparation_brake_limit(30.,29.,.8)==.8


def test_time_reacquisition_brake_damps_only_mild_overspeed():
    from edgenode_dynamic_overtake.guarded_control import (\
        time_reacquisition_brake_limit)
    assert time_reacquisition_brake_limit(4.,5.36,.2)==.10
    assert time_reacquisition_brake_limit(4.,3.9,.2)==.2
    assert time_reacquisition_brake_limit(4.,6.,.2)==.2


def test_phase_f_preparation_brake_scope_requires_exact_nonblocked_normal_target(monkeypatch):
    import json,rclpy
    from std_msgs.msg import String
    from edgenode_control.control_node import ControlNode
    from edgenode_dynamic_overtake.guarded_control import GuardedControl
    rclpy.init();node=GuardedControl();seen=[]
    try:
        def observe(self):
            seen.append(self.get_parameter('max_brake_cmd').value)
        monkeypatch.setattr(ControlNode,'control_loop',observe)
        node.current_speed_kmh=33.7;node.target_speed_kmh=30.
        node.d_debug(String(data=json.dumps(dict(selected_strategy='NORMAL',
            state='NORMAL',blocked=False,
            phase_f_longitudinal_preparation=True,
            phase_f_preparation_target_kmh=30.))))
        node.control_loop();assert seen[-1]==.08
        node.target_speed_kmh=20.;node.control_loop();assert seen[-1]==.8
        node.target_speed_kmh=30.
        node.d_debug(String(data=json.dumps(dict(selected_strategy='NORMAL',
            state='NORMAL',blocked=True,
            phase_f_longitudinal_preparation=True,
            phase_f_preparation_target_kmh=30.))))
        node.control_loop();assert seen[-1]==.8
    finally:node.destroy_node();rclpy.shutdown()


def test_time_reacquisition_brake_scope_is_dynamic_nonblocked_only(monkeypatch):
    import json,rclpy
    from std_msgs.msg import String
    from edgenode_control.control_node import ControlNode
    from edgenode_dynamic_overtake.guarded_control import GuardedControl
    rclpy.init();node=GuardedControl();seen=[]
    try:
        normal=node.get_parameter('low_speed_max_brake_cmd').value
        monkeypatch.setattr(ControlNode,'control_loop',lambda self:seen.append(
            self.get_parameter('low_speed_max_brake_cmd').value))
        node.current_speed_kmh=5.36;node.target_speed_kmh=4.
        node.d_debug(String(data=json.dumps(dict(
            selected_strategy='DYNAMIC_OVERTAKE',state='AVOID_ENTRY',
            blocked=False,time_reacquisition=True))))
        node.control_loop();assert seen[-1]==.10
        node.d_debug(String(data=json.dumps(dict(
            selected_strategy='DYNAMIC_OVERTAKE',state='AVOID_ENTRY',
            blocked=True,time_reacquisition=True))))
        node.control_loop();assert seen[-1]==normal
        node.d_debug(String(data=json.dumps(dict(
            selected_strategy='NORMAL',state='NORMAL',blocked=False,
            time_reacquisition=True))))
        node.control_loop();assert seen[-1]==normal
    finally:node.destroy_node();rclpy.shutdown()


@pytest.mark.parametrize('controller_brake',[0.,.1,.65,.8,1.])
def test_d_time_hold_steering_publisher_uses_proven_stop_command(controller_brake):
    from edgenode_dynamic_overtake.guarded_control import _HoldBrakePublisher
    rows=[];publisher=SimpleNamespace(publish=lambda message:rows.append(message))
    message=SimpleNamespace(accel=.7,brake=controller_brake,front_steer=.2)
    _HoldBrakePublisher(publisher).publish(message)
    assert rows==[message]
    assert message.accel==0. and message.brake==.65 and message.front_steer==.2


def test_budget_recovers_from_isolated_slow_callback_without_renewing_input_clocks():
    from edgenode_dynamic_overtake.deadline import ValidationBudget
    budget=ValidationBudget(.20,.22)
    for t,cost in [(1.,.17),(1.2,.16),(1.4,.32),(1.6,.18)]:budget.record(t,cost)
    assert budget.estimate(1.7)==.22
    # Sustained overload still raises the estimated cost; expiry is wall-time.
    for t in (1.8,1.9,2.):budget.record(t,.4)
    assert budget.estimate(2.1)>.3
    assert budget.estimate(5.)==.22


def test_async_proposal_cannot_admit_after_its_actuator_preparation_distance_is_consumed():
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    from edgenode_planning.lane_geometry import PolylineIndex
    planner=object.__new__(DynamicPlanner);planner._proposal_generation=4;planner.dynamic_debug={}
    path=[(float(i),0.,0.) for i in range(50)]
    pair=SimpleNamespace(original_index=PolylineIndex(path))
    proposal=dict(generation=4,current_link='native',tracker_session='session',lead_id=1,
        accepted_geometry=True,dynamic=dict(points=path,approach_end_s=8.),pair=pair)
    assert not planner._admit_proposal(proposal,path,[],(6.,0.,0.),dict(track=dict(id=1)),dict(tracker_session_id='session'),dict(current_link_id='native'))
    assert planner.dynamic_debug['proposal_rejected']=='D_PREPARED_APPROACH_CONSUMED'


def test_dynamic_actual_prediction_and_prepared_model_match_for_measured_curves():
    from edgenode_control.pure_pursuit import PurePursuit
    from edgenode_dynamic_overtake.command_envelope import PredictiveControlPurePursuit,D_PREDICTION_TIME_SEC
    from edgenode_dynamic_overtake.prepared_pp import PreparedPurePursuit
    path=[(i*.3,.2*math.sin(i*.03),0.) for i in range(220)]
    pp=PurePursuit();prepared=PreparedPurePursuit(pp)
    rng=np.random.default_rng(61042)
    for _ in range(100):
        pose=(float(rng.uniform(0.,55.)),float(rng.uniform(-.15,.15)),float(rng.uniform(-.1,.1)))
        speed=float(rng.uniform(15.,22.));curvature=float(rng.uniform(-.04,.04))
        actual=PredictiveControlPurePursuit(pp,speed,curvature).compute(path,*pose,lookahead_distance_m=4.4)
        model=PurePursuit.compute_compensated(prepared,path,*pose,speed_kmh=speed,measured_curvature=curvature,prediction_time_sec=D_PREDICTION_TIME_SEC,lookahead_distance_m=4.4)
        assert model==actual


def test_dynamic_prediction_retains_measured_tracking_lateral_and_swept_body_gates():
    from edgenode_dynamic_overtake.dynamic_rollout import dynamic_rollout
    from edgenode_dynamic_overtake.prepared_pp import PreparedPurePursuit
    from edgenode_dynamic_overtake.vector_pp import VectorPreparedPurePursuit
    from edgenode_control.pure_pursuit import PurePursuit
    from edgenode_planning.static_obstacle_planner import AvoidanceConfig
    from edgenode_planning.vehicle_geometry import sonata_geometry
    from edgenode_dynamic_overtake.command_envelope import command_limit
    cfg=AvoidanceConfig(avoid_speed_kmh=20.,command_delay_s=.3,steering_slew_limit_radps=.6,tracking_limit_m=.15)
    checks=[]
    obj=SimpleNamespace(config=cfg,pp=PreparedPurePursuit(PurePursuit()),_control_horizon_m=60.,_rollout_distance=lambda speed:20.,
        _d_command_limit=command_limit(20.,20.,2.84,.610865,.7),_body_safety=lambda a,b,obstacles:checks.append((a,b)) or '')
    path=[(float(i),0.,0.) for i in range(81)]
    assert dynamic_rollout(obj,path,(0.,0.,0.),20.,0.,())=='' and len(checks)==60
    assert dynamic_rollout(obj,path,(0.,.3,0.),20.,0.,())=='TRACKING_ERROR'
    assert obj._collision_context['tracking_error_m']>.15
    assert dynamic_rollout(obj,path,(0.,0.,0.),20.,.05,())=='LATERAL_ACCELERATION'
    assert obj._collision_context['lateral_acceleration_mps2']>1.5
    obj._body_safety=lambda *args:'BODY_COLLISION'
    assert dynamic_rollout(obj,path,(0.,0.,0.),20.,0.,())=='BODY_COLLISION'

    # The default 20 km/h validation remains unchanged.  Only an explicit
    # post-HOLD cap may validate the exact speed that will be commanded, and
    # it retains the same 0.15 m limit, delay and steering slew model.
    obj=SimpleNamespace(config=cfg,pp=VectorPreparedPurePursuit(PurePursuit()),
        _control_horizon_m=60.,body=sonata_geometry(),
        _rollout_distance=lambda speed:20.,
        _d_command_limit=command_limit(0.,20.,2.84,.610865,.7),
        _body_safety=lambda *args:'')
    restart_pose=(0.,0.,.055)
    assert dynamic_rollout(obj,path,restart_pose,0.,0.,())=='TRACKING_ERROR'
    assert obj._collision_context['tracking_error_m']>.15
    obj._d_command_limit=command_limit(0.,5.,2.84,.610865,.7)
    assert dynamic_rollout(obj,path,restart_pose,0.,0.,(),
        validation_speed_floor_kmh=5.)==''
    assert cfg.avoid_speed_kmh==20. and cfg.tracking_limit_m==.15


def test_raw_ego_speed_pairing_interpolates_source_time_and_never_extrapolates_or_freshens():
    from edgenode_dynamic_overtake.source_ego_speed import SourceSpeedHistory
    history=SourceSpeedHistory()
    assert history.add(1_000_000_000,2.) and history.add(1_100_000_000,4.)
    assert not history.add(1_050_000_000,100.)
    assert not history.add(1_200_000_000,float('nan'))
    assert history.sample(1_050_000_000)==dict(speed_mps=3.,source_bracket_ns=[1_000_000_000,1_100_000_000])
    assert history.sample(999_999_999) is None and history.sample(1_100_000_001) is None
    assert history.add(1_500_000_000,5.) and history.sample(1_300_000_000) is None


def test_relative_speed_source_correction_preserves_absolute_track_and_covariance_and_missing_pair_holds():
    from copy import deepcopy
    from edgenode_dynamic_overtake.source_ego_speed import apply_source_speed
    value=dict(ready=True,reason='',source_stamp_ns=123,source_age_s=.2,ego_source_pose=[(0.,0.,math.pi/2),1.],
        tracks=[dict(usable=True,center_xy=[0.,10.],velocity_xy_mps=[0.,2.],covariance=np.eye(4).tolist(),observed_ns=123)])
    original=deepcopy(value)
    apply_source_speed(value,dict(speed_mps=5.,source_bracket_ns=[120,130]))
    assert value['tracks'][0]['relative_velocity_xy_mps']==pytest.approx([0.,-3.])
    assert value['tracks'][0]['relative_forward_mps']==pytest.approx(-3.)
    for key in original['tracks'][0]:assert value['tracks'][0][key]==original['tracks'][0][key]
    assert value['source_stamp_ns']==123 and value['source_age_s']==.2 and value['ready']
    apply_source_speed(value,None)
    assert not value['ready'] and not value['tracks'][0]['usable']


def test_exact_radius_forest_preserves_dense_sparse_bridge_and_boundary_components():
    from scipy.spatial import cKDTree
    from edgenode_perception import _geometry_native
    from edgenode_dynamic_overtake.radius_components import ForestKDTree
    rng=np.random.default_rng(61044)
    clouds=[rng.normal(size=(400,3)),rng.normal(scale=.02,size=(1200,3)),
        np.array([(x,0.,0.) for x in (0.,.8,.8+1e-12,1.6+1e-12,3.)]),
        np.r_[rng.normal(scale=.05,size=(200,3)),rng.normal(scale=.05,size=(200,3))+[3.,0.,0.],np.c_[np.arange(.3,2.9,.3),np.zeros((9,2))]]]
    for xyz in clouds:
        xyz=np.ascontiguousarray(xyz)
        full=cKDTree(xyz).query_pairs(.8,output_type='ndarray')
        forest=ForestKDTree(xyz).query_pairs(.8,output_type='ndarray')
        assert len(forest)<len(xyz)
        assert _geometry_native.component_labels(len(xyz),full)==_geometry_native.component_labels(len(xyz),forest)
        assert np.all(np.sum((xyz[forest[:,0]]-xyz[forest[:,1]])**2,axis=1)<=.8**2+1e-14)


def test_exact_forest_keeps_all_observed_points_counts_and_clipped_tiled_bounds():
    from edgenode_perception.lidar_obstacles import LidarObstacleConfig,detect_clusters as original
    from edgenode_dynamic_overtake.radius_components import detect_clusters as fast
    rng=np.random.default_rng(61045)
    xyz=np.r_[rng.uniform([-1.,-1.,-.8],[1.,1.,.2],(2000,3))+[15.,0.,0.],rng.uniform([-1.,-1.,-.8],[1.,1.,.2],(800,3))+[25.,3.8,0.]]
    cfg=LidarObstacleConfig(roi_max_x=50.,roi_min_y=-8.,roi_max_y=8.,ground_z_threshold=-1.,native_geometry=True,oriented_footprints=True,clipped_footprints=True,tiled_minimum_area_bounds=True,footprint_tile_size_m=1.4)
    assert fast(xyz,cfg,footprint_tile_pose=(202.,1450.,-1.56))==original(xyz,cfg,footprint_tile_pose=(202.,1450.,-1.56))


def test_relative_motion_uses_the_source_position_clock_without_mixing_physical_speed():
    from edgenode_dynamic_tracking.ego_history import EgoHistory
    from edgenode_dynamic_overtake.source_ego_speed import source_pose_velocity,apply_source_speed
    history=EgoHistory()
    for i in range(10):history.add(1_000_000_000+i*100_000_000,(0.,-.4*i,-math.pi/2),5.)
    sample=source_pose_velocity(history,1_700_000_000)
    assert sample['velocity_xy_mps']==pytest.approx([0.,-4.])
    assert sample['source_bracket_ns']==[1_400_000_000,1_700_000_000]
    value=dict(ready=True,source_stamp_ns=1_700_000_000,ego_source_pose=[(0.,-2.8,-math.pi/2),5.],tracks=[dict(velocity_xy_mps=[0.,-2.],usable=True)])
    apply_source_speed(value,sample)
    assert value['tracks'][0]['relative_velocity_xy_mps']==pytest.approx([0.,2.])
    assert source_pose_velocity(history,2_100_000_000) is None


def test_coherent_frame_preserves_every_original_point_digest_and_clock_and_rejects_other_source():
    import json
    from copy import deepcopy
    from edgenode_dynamic_overtake.paired_scene import pair_frame,split_frame
    from edgenode_dynamic_overtake.provenance import implementation_sha256
    from edgenode_planning.sensor_readiness import SensorReadiness,footprint_digest
    ns=1_000_000_000;points=[[float(i),float(i%2)] for i in range(8)]
    status=dict(schema_version=1,clock='ros',session_id='a'*32,status_seq=1,frame_seq=1,fault_seq=0,state='READY_OBSTACLES',source_stamp_ns=ns,frame_received_ns=ns,published_ns=ns,cluster_count=1,obstacle_digest=footprint_digest('map',ns,points),fault_history=[])
    original=dict(schema_version=1,frame_id='map',status=status,points=points,objects=[dict(footprint_indices=[0])])
    saved=deepcopy(original);tracks=dict(implementation_sha256=implementation_sha256(),source_stamp_ns=ns,published_ns=ns+50_000_000,ready=True,tracks=[])
    paired=pair_frame(original,tracks);frame,selected=split_frame(json.loads(json.dumps(paired)))
    assert original==saved and frame==original and selected==tracks
    guard=SensorReadiness(steady_time_ns=lambda:ns)
    assert not guard.frame(json.dumps(frame),ns)
    before=guard.matched[2:]
    tracks['published_ns']=ns+700_000_000
    repeated,_=split_frame(pair_frame(original,tracks));guard.frame(json.dumps(repeated),ns+700_000_000)
    assert guard.matched[2:]==before and guard.reason(ns+700_000_000)
    with pytest.raises(ValueError,match='SOURCE_MISMATCH'):pair_frame(original,dict(tracks,source_stamp_ns=ns+1))
    with pytest.raises(ValueError,match='IMPLEMENTATION_MISMATCH'):split_frame(dict(original,d_tracking_snapshot=dict(tracks,implementation_sha256='bad')))


def test_coherent_planning_callback_cannot_use_ready_footprints_without_the_tracking_transaction(monkeypatch):
    import json
    from std_msgs.msg import String
    from edgenode_planning.planning_node import PlanningNode
    from edgenode_dynamic_overtake.node import DynamicPlanningNode
    from edgenode_dynamic_overtake.paired_scene import pair_frame
    from edgenode_dynamic_overtake.provenance import implementation_sha256
    forwarded=[];stops=[];node=SimpleNamespace(traffic={})
    node.stop_for_sensor=stops.append
    monkeypatch.setattr(PlanningNode,'sensor_frame_callback',lambda self,msg:forwarded.append(json.loads(msg.data)))
    original=dict(status=dict(source_stamp_ns=123,state='READY_EMPTY'),points=[],frame_id='map')
    DynamicPlanningNode.sensor_frame_callback(node,String(data=json.dumps(original)))
    assert stops==['D_FRAME_TRACK_SNAPSHOT_MISSING'] and node.traffic=={}
    tracks=dict(source_stamp_ns=123,implementation_sha256=implementation_sha256(),ready=True,tracks=[])
    DynamicPlanningNode.sensor_frame_callback(node,String(data=json.dumps(pair_frame(original,tracks))))
    assert node.traffic==tracks and forwarded[-1]==original


def test_atomic_producer_withholds_old_and_duplicate_status_without_rewriting_source_or_hiding_new_source_fault():
    import json
    from std_msgs.msg import String
    from edgenode_dynamic_overtake.paired_scene import OrderedAtomicPublisher
    emitted=[];publisher=OrderedAtomicPublisher(SimpleNamespace(publish=lambda m:emitted.append(json.loads(m.data))))
    def message(sequence,source):return String(data=json.dumps(dict(status=dict(session_id='a'*32,status_seq=sequence,source_stamp_ns=source))))
    assert publisher.publish(message(10,1000))
    assert not publisher.publish(message(9,900)) and not publisher.publish(message(10,1000))
    assert publisher.publish(message(11,1100))
    # An actually newer producer status with a bad source clock must reach
    # the unchanged C guard, which owns source replay detection.
    assert publisher.publish(message(12,800))
    assert [x['status']['status_seq'] for x in emitted]==[10,11,12]
    assert emitted[-1]['status']['source_stamp_ns']==800 and publisher.withheld==2


def test_tracking_metadata_can_update_only_the_exact_current_raw_footprint_source():
    from edgenode_dynamic_overtake.paired_scene import tracks_match_original_status
    from edgenode_dynamic_overtake.provenance import implementation_sha256
    from edgenode_planning.sensor_readiness import footprint_digest
    points=[[1.,2.],[3.,4.]];status=dict(source_stamp_ns=123,obstacle_digest=footprint_digest('map',123,points))
    tracks=dict(source_stamp_ns=123,implementation_sha256=implementation_sha256(),observation_scene=dict(source_ns=123,points=points+[[5.,6.]],supplemental_start_index=2))
    assert tracks_match_original_status(status,tracks)
    assert not tracks_match_original_status(dict(status,source_stamp_ns=124),tracks)
    tracks['observation_scene']['points'][0]=[1.01,2.]
    assert not tracks_match_original_status(status,tracks)


def test_light_health_cannot_replace_geometry_source_or_tracker_session_or_renew_raw_clock():
    from edgenode_dynamic_overtake.paired_scene import health_matches_snapshot
    status=dict(source_stamp_ns=123,obstacle_digest='abc')
    snapshot=dict(source_stamp_ns=123,tracker_session_id='session',ready=True,published_ns=150)
    health=dict(source_stamp_ns=123,tracker_session_id='session',ready=True,published_ns=999,main_observation_digest='abc')
    assert health_matches_snapshot(status,snapshot,health)
    assert snapshot['source_stamp_ns']==123 and snapshot['published_ns']==150
    for changes in (dict(source_stamp_ns=124),dict(tracker_session_id='new'),dict(main_observation_digest='wrong'),dict(ready=False)):
        assert not health_matches_snapshot(status,snapshot,dict(health,**changes))


def test_vector_pp_proposals_return_exact_original_scalar_controls_for_curves_duplicates_and_ties():
    from edgenode_control.pure_pursuit import PurePursuit
    from edgenode_dynamic_overtake.vector_pp import VectorPreparedPurePursuit
    pp=PurePursuit();vector=VectorPreparedPurePursuit(pp);rng=np.random.default_rng(61050)
    for phase in (0.,.5,1.7):
        path=[(202.+i*.3,1450.+2*math.sin(i*.03+phase),.01*i) for i in range(180)]
        path.insert(20,path[19]);path.insert(70,path[69])
        for _ in range(200):
            x=float(rng.uniform(201.,250.));y=float(1450.+2*math.sin((x-202.)*.1+phase)+rng.uniform(-.3,.3));yaw=float(rng.uniform(-.2,.2));look=float(rng.uniform(2.5,12.))
            assert vector.compute(path,x,y,yaw,look)==pp.compute(path,x,y,yaw,look)
    for path in ([],[(0.,0.,0.)]*2,[(0.,0.,0.),(float('nan'),0.,0.)],[(0.,0.,0.),(1.,0.,0.),(1.,0.,0.),(2.,0.,0.)]):
        for x in (0.,1.,2.):assert vector.compute(path,x,0.,0.)==pp.compute(path,x,0.,0.)


def test_vector_pp_two_pose_batch_returns_60000_exact_scalar_compensated_results():
    from edgenode_control.pure_pursuit import PurePursuit
    from edgenode_dynamic_overtake.command_envelope import D_PREDICTION_TIME_SEC
    from edgenode_dynamic_overtake.vector_pp import VectorPreparedPurePursuit
    pp=PurePursuit();rng=np.random.default_rng(61160);comparisons=0
    for phase in (0.,.7,1.9):
        path=[(202.+i*.3,1450.+2*math.sin(i*.03+phase),.01*i)
              for i in range(180)]
        path.insert(20,path[19]);path.insert(70,path[69])
        vector=VectorPreparedPurePursuit(pp)
        for _ in range(20000):
            x=float(rng.uniform(201.,252.))
            y=float(1450.+2*math.sin((x-202.)*.1+phase)+rng.uniform(-.3,.3))
            yaw=float(rng.uniform(-.2,.2));look=float(rng.uniform(2.5,12.))
            speed=float(rng.uniform(0.,24.));curvature=float(rng.uniform(-.06,.06))
            kwargs=dict(speed_kmh=speed,measured_curvature=curvature,
                        prediction_time_sec=D_PREDICTION_TIME_SEC,
                        lookahead_distance_m=look)
            expected=pp.compute_compensated(path,x,y,yaw,**kwargs)
            actual=vector.compute_compensated_exact_batch(path,x,y,yaw,**kwargs)
            assert actual==expected
            comparisons+=1
    assert comparisons==60000


def test_vector_pp_two_pose_batch_falls_back_exactly_for_ties_large_coordinates_and_invalid_paths():
    from edgenode_control.pure_pursuit import PurePursuit
    from edgenode_dynamic_overtake.vector_pp import VectorPreparedPurePursuit
    pp=PurePursuit()
    cases=[
        ([(-3.,-1.,0.),(3.,-1.,0.),(3.,1.,0.),(-3.,1.,0.)],
         (0.,0.,0.,20.,.02,.3,3.)),
        ([(0.,0.,0.),(1.,0.,0.),(1.,0.,0.),(2.,0.,0.)],
         (1.,0.,0.,20.,0.,.3,2.5)),
        ([(1_000_001.,2_000_001.,0.),(1_000_101.,2_000_001.,0.)],
         (1_000_010.,2_000_001.,0.,20.,0.,.3,4.)),
        ([],(0.,0.,0.,20.,0.,.3,2.5)),
        ([(0.,0.,0.),(float('nan'),0.,0.)],(0.,0.,0.,20.,0.,.3,2.5)),
    ]
    for path,(x,y,yaw,speed,curvature,prediction,lookahead) in cases:
        vector=VectorPreparedPurePursuit(pp)
        kwargs=dict(speed_kmh=speed,measured_curvature=curvature,
                    prediction_time_sec=prediction,
                    lookahead_distance_m=lookahead)
        assert (vector.compute_compensated_exact_batch(path,x,y,yaw,**kwargs)
                ==pp.compute_compensated(path,x,y,yaw,**kwargs))


def test_vector_pp_two_pose_batch_preserves_rollout_reason_and_failure_context():
    from edgenode_control.pure_pursuit import PurePursuit
    from edgenode_dynamic_overtake.command_envelope import command_limit
    from edgenode_dynamic_overtake.dynamic_rollout import dynamic_rollout
    from edgenode_dynamic_overtake.prepared_pp import PreparedPurePursuit
    from edgenode_dynamic_overtake.vector_pp import VectorPreparedPurePursuit
    from edgenode_planning.static_obstacle_planner import AvoidanceConfig
    cfg=AvoidanceConfig(avoid_speed_kmh=20.,command_delay_s=.3,
        steering_slew_limit_radps=.6,tracking_limit_m=.15)
    paths=[
        [(i*.3,0.,0.) for i in range(260)],
        [(i*.3,.15*math.sin(i*.015),0.) for i in range(260)],
    ]
    cases=[((0.,0.,0.),0.,lambda a,b,o:''),
           ((0.,.16,0.),0.,lambda a,b,o:''),
           ((0.,0.,0.),.05,lambda a,b,o:''),
           ((0.,0.,0.),0.,lambda a,b,o:'BODY_COLLISION' if b[0]>4. else '')]
    for path in paths:
        for pose,curvature,body_safety in cases:
            owners=[]
            for pursuit in (PreparedPurePursuit(PurePursuit()),
                            VectorPreparedPurePursuit(PurePursuit())):
                owners.append(SimpleNamespace(config=cfg,pp=pursuit,
                    _control_horizon_m=60.,_rollout_distance=lambda speed:20.,
                    _d_command_limit=command_limit(20.,20.,2.84,.610865,.7),
                    _body_safety=body_safety))
            expected=dynamic_rollout(owners[0],path,pose,20.,curvature,())
            actual=dynamic_rollout(owners[1],path,pose,20.,curvature,())
            assert actual==expected
            assert getattr(owners[1],'_collision_context',None)==getattr(
                owners[0],'_collision_context',None)


def test_prepared_heading_bound_returns_exact_lookahead_and_falls_back_for_tight_turns():
    from edgenode_control.dynamic_lookahead import path_lookahead_distance
    from edgenode_dynamic_overtake.vector_pp import PreparedLookahead
    for scale in (.01,.1,1.):
        path=[(i*.2,scale*math.sin(i*.08),0.) for i in range(150)]
        for budget in (.05,.25,1.6):
            prepared=PreparedLookahead(path,2.5,12.,.8,budget)
            for x in np.arange(0.,20.,.3):
                pose=(float(x),0.,0.)
                assert prepared.get(20.,pose)==path_lookahead_distance(20.,path,pose,2.5,12.,.8,budget)


def test_d_normal_geometry_cache_preserves_swept_polygons_lines_and_exact_buffers():
    from shapely.geometry import Polygon,LineString
    from edgenode_planning.avoidance_geometry import swept_body
    from edgenode_dynamic_overtake.cached_normal import polygon,line,swept
    body=sonata_geometry();rng=np.random.default_rng(61051)
    for _ in range(100):
        a=(float(rng.uniform(200.,220.)),float(rng.uniform(1400.,1500.)),float(rng.uniform(-2.,2.)));b=(a[0]+.3,a[1]-.2,a[2]+.01)
        points=swept_body(body,a,b);cached=polygon(points);original=Polygon(points)
        assert tuple(swept(body,a,b))==tuple(points) and cached.wkb==original.wkb
        assert cached.buffer(.250000001).wkb==original.buffer(.250000001).wkb
        segment=(a[:2],b[:2]);assert line(segment).wkb==LineString(segment).wkb
        assert line(segment).buffer(1.200000001).wkb==LineString(segment).buffer(1.200000001).wkb
        assert polygon(points) is cached


def test_rear_history_selects_one_real_source_per_sensor_and_never_renews_age_or_crosses_reset():
    from edgenode_dynamic_overtake.rear_history import RearHistory
    history=RearHistory();now=10_000_000_000
    def frame(name,stamp):return dict(name=name,ray=SimpleNamespace(source_ns=stamp),ego_source_pose=(1.,2.,0.))
    old=frame('roof',now-350_000_000);new=frame('roof',now-50_000_000);main=frame('main',now-360_000_000)
    history.update([old,main],now-300_000_000,'one');history.update([new],now,'one')
    chosen=history.select(now-340_000_000,now,'one')
    assert {row['name'] for row in chosen}=={'roof','main'} and old in chosen and new not in chosen
    # Inside the unchanged 200 ms correlation window, preserve the existing
    # .4 s active reserve first and then choose the source closest to tracking.
    # The tracking source itself is not copied or renewed.
    bounded_old=frame('bounded',now-250_000_000)
    bounded_new=frame('bounded',now-50_000_000)
    history.update([bounded_old,bounded_new],now,'one')
    bounded=history.select(now-150_000_000,now,'one',
        minimum_remaining_s=.4,maximum_age_s=.6)
    assert bounded_new in bounded and bounded_old not in bounded
    aligned=frame('aligned',now-180_000_000)
    merely_newer=frame('aligned',now-50_000_000)
    history.update([aligned,merely_newer],now,'one')
    bounded=history.select(now-170_000_000,now,'one',
        minimum_remaining_s=.4,maximum_age_s=.6)
    assert aligned in bounded and merely_newer not in bounded
    # A final physical sweep can request its measured compute headroom in
    # addition to the unchanged .4 s commit reserve. The same exact tracking
    # correlation and .6 s freshness bounds then select the newer real epoch.
    proof_ready=history.select(now-170_000_000,now,'one',
        minimum_remaining_s=.46,maximum_age_s=.6)
    assert merely_newer in proof_ready and aligned not in proof_ready
    assert history.select(now-340_000_000,now,'two')==[]
    # Repeated delivery of the same old source cannot extend its .6s life.
    history.update([old],now+300_000_000,'one')
    assert all(row['name']!='roof' for row in history.select(
        old['ray'].source_ns,now+300_000_000,'one'))
    history.update([new],now,'two')
    assert history.select(old['ray'].source_ns,now,'two')==[]


def test_actual_passing_nose_patch_uses_fixed_lidar_origins_and_keeps_longitudinal_uncertainty():
    from edgenode_dynamic_overtake.vehicle_observation import vehicle_observation
    from edgenode_dynamic_tracking.kinematics import Observation
    matcher=SimpleNamespace(links=[dict(idx='native',points=[(202.7,1500.,0.),(202.7,1400.,0.)],_bbox=(200.,1400.,205.,1500.))],bbox_candidate=lambda *args:True)
    piece=((202.20284,1429.65187),(202.63757,1429.65204),(203.07230,1429.65221),(203.31750,1429.89761),(203.31748,1429.96177),(202.70690,1429.96152),(202.09633,1429.96128),(202.09641,1429.75821))
    raw=Observation((202.7069,1429.8068),(piece,))
    ego=(206.80209155,1430.7217637,-1.56555933);prior=(202.78277668,1432.03745822)
    fitted,debug=vehicle_observation(raw,ego,matcher,predicted_centers=[prior])
    assert math.dist(fitted.center_xy,prior)<.1 and fitted.footprints is raw.footprints
    along=next(c for c in debug['view_constraints'] if c['axis']=='longitudinal')
    assert along['kind']=='VISIBLE_SUPPORT_INTERVAL' and len(along['sensor_origin_projections'])==2
    assert all(abs(axis[1])<.1 for axis in fitted.point_axes)
    # A small patch supported by two priors cannot pick either identity.
    ambiguous,_=vehicle_observation(raw,ego,matcher,predicted_centers=[prior,(prior[0]+.1,prior[1])])
    assert abs(ambiguous.center_xy[1]-prior[1])>1.


def test_coordinated_sources_preserve_bytes_and_wait_for_both_real_detector_results():
    from edgenode_dynamic_overtake.paired_clouds import CloudPairSchedule
    schedule=CloudPairSchedule();now=100_000_000_000;raw=b'original complete point cloud';reference=dict(source_ns=now+1_000_000)
    schedule.add('main',now,raw);schedule.add('roof',now+1_000_000,reference)
    stamp,delivered,roof=schedule.take(now+5_000_000)
    assert stamp==now and delivered is raw and roof is reference
    schedule.add('main',now+100_000_000,b'next');schedule.add('roof',now+101_000_000,dict(source_ns=now+101_000_000))
    schedule.acknowledge('main',stamp,True)
    schedule.acknowledge('roof',now+1_000_000,False)
    assert schedule.take(now+110_000_000) is None
    schedule.acknowledge('roof',now+1_000_000,True)
    assert schedule.take(now+115_000_000)[0]==now+100_000_000
    assert schedule.timeouts==0


def test_coordinator_does_not_reclock_stale_sources_or_deadlock_after_a_detector_failure():
    from edgenode_dynamic_overtake.paired_clouds import CloudPairSchedule
    schedule=CloudPairSchedule();now=100_000_000_000
    schedule.add('main',now,b'a');schedule.add('roof',now,{'source_ns':now})
    assert schedule.take(now)[0]==now
    schedule.add('main',now+300_000_000,b'b');schedule.add('roof',now+300_000_000,{'source_ns':now+300_000_000})
    assert schedule.take(now+349_000_000) is None
    assert schedule.take(now+351_000_000)[0]==now+300_000_000 and schedule.timeouts==1
    schedule.acknowledge('main',now+300_000_000,True);schedule.acknowledge('roof',now+300_000_000,True)
    schedule.add('main',now+500_000_000,b'c');schedule.add('roof',now+530_000_000,{'source_ns':now+530_000_000})
    assert schedule.take(now+550_000_000) is None # unchanged 20ms pair bound
    schedule.add('roof',now+501_000_000,{'source_ns':now+501_000_000})
    assert schedule.take(now+700_000_000) is None # original source too old for dispatch


def test_coordinated_main_transport_preserves_complete_ros_message_and_rejects_changed_bytes(tmp_path,monkeypatch):
    import array,struct
    from pathlib import Path
    from sensor_msgs.msg import PointCloud2,PointField
    from rclpy.serialization import serialize_message
    import edgenode_dynamic_overtake.paired_clouds as module
    monkeypatch.setattr(module,'MAIN_ROOT',tmp_path/'main')
    cloud=PointCloud2();cloud.header.frame_id='/map';cloud.header.stamp.sec=100;cloud.header.stamp.nanosec=1
    cloud.height=cloud.width=1;cloud.point_step=cloud.row_step=12;cloud.is_dense=True
    cloud.fields=[PointField(name=name,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,name in enumerate(('x','y','z'))]
    cloud.data=array.array('B',struct.pack('<fff',-1.,2.,-.5));raw=serialize_message(cloud)
    reference=module.MainCloudFiles().write(raw,100_000_000_001)
    assert module.read_main_cloud(reference)==cloud and Path(reference['path']).read_bytes()==raw
    Path(reference['path']).write_bytes(raw[:-1]+bytes([raw[-1]^1]))
    with pytest.raises(ValueError,match='integrity'):module.read_main_cloud(reference)


def test_d_imu_relay_preserves_original_orientation_covariance_and_clock_and_rejects_tampering():
    from sensor_msgs.msg import Imu
    from rclpy.serialization import serialize_message
    from edgenode_dynamic_overtake.imu_transport import encode,decode
    message=Imu();message.header.frame_id='IMU-3';message.header.stamp.sec=100;message.header.stamp.nanosec=123
    message.orientation.x=.01;message.orientation.y=-.02;message.orientation.z=.3;message.orientation.w=.95
    message.angular_velocity.z=.17;message.linear_acceleration.x=1.23
    message.orientation_covariance=[float(i)*.01 for i in range(9)]
    value=encode(serialize_message(message));assert value['source_ns']==100_000_000_123 and decode(value)==message
    for change in (dict(source_ns=value['source_ns']+1),dict(sha256='0'*64),dict(bytes=value['bytes']-1)):
        with pytest.raises(ValueError,match='integrity|clock'):decode(dict(value,**change))


def test_return_clearance_advances_old_track_and_encloses_its_covariance_before_the_same_eight_metre_gate():
    from edgenode_dynamic_overtake.return_safety import return_clearance
    from edgenode_planning.lane_geometry import PolylineIndex
    body=sonata_geometry();index=PolylineIndex([(0.,0.,0.),(150.,0.,0.)]);now=10_000_000_000
    track=dict(lead(),center_xy=(60.,0.),velocity_xy_mps=(2.,0.),covariance=np.eye(4).tolist(),observed_ns=now,state_source_ns=now,road_motion_conditioned=True)
    track['covariance']=(np.eye(4)*.0025).tolist()
    station=60.+4.93/2+body.rear_overhang_m+8.5
    fresh=return_clearance(index,station,body,track,now)
    assert fresh['ready'] and fresh['conservative_gap_m']>=8.
    aged=return_clearance(index,station,body,dict(track,state_source_ns=now-400_000_000,observed_ns=now-400_000_000),now)
    assert aged['ready'] and aged['conservative_gap_m']<8. and aged['source_age_s']==.4
    assert not return_clearance(index,station,body,dict(track,observed_ns=now-600_000_001),now)['ready']
    assert not return_clearance(index,station,body,dict(track,missed=True),now)['ready']


def test_nominal_return_reserve_is_bounded_by_real_source_age_and_covariance_without_lowering_actual_gap():
    from edgenode_dynamic_overtake.return_safety import nominal_return_reserve
    base=lead();small=nominal_return_reserve(base,(1.,0.),10/3.6)
    uncertain=dict(base,covariance=(np.eye(4)*.25).tolist())
    assert small==pytest.approx(.6*10/3.6+.2+.5)
    assert nominal_return_reserve(uncertain,(1.,0.),10/3.6)>small
    pair=LanePair([(0.,0.,0.),(160.,0.,0.)],[(0.,3.5,0.),(160.,3.5,0.)],[('native','adjacent')],'left',[160.])
    plan=maneuver(pair,(5.,0.,0.),0.,20.,base,sonata_geometry())
    assert plan['required_return_gap_m']==8. and plan['return_time_uncertainty_reserve_m']==pytest.approx(small)
    assert plan['return_end_s']+plan['native_handoff_tail_m']<=160.


@pytest.mark.parametrize('failure',['normal','body','path','rollout',
    'rear_budget','normal_exception',None])
def test_serial_admission_requires_every_unchanged_safety_gate_in_one_geometry_thread(monkeypatch,failure):
    import threading,time
    from copy import deepcopy
    import edgenode_dynamic_overtake.planner as module
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    node=DynamicPlanner.__new__(DynamicPlanner);finished=threading.Event();calls=[]
    now=1_000_000_000;monkeypatch.setattr(module.time,'time_ns',lambda:now)
    monkeypatch.setattr(module,'assess',lambda *a,**k:dict(ready=True,reason='CLEAR'))
    body=sonata_geometry();config=SimpleNamespace(avoid_speed_kmh=20.,observation_padding_m=.05,obstacle_margin_m=.25,tracking_limit_m=.15)
    pair=LanePair([(0.,0.,0.),(140.,0.,0.)],[(0.,3.5,0.),(140.,3.5,0.)],[('native','adjacent')],'left',[140.])
    points=[(0.,0.,0.),(140.,0.,0.)];node.body=body;node.config=config
    node._proposal_generation=1;node.network=SimpleNamespace(road_corridor=None);node.dynamic_debug={};node.dynamic=None;node.state='NORMAL';node.entry_commits=0
    rear_commits=[];refreshes=[];node._rear_commit_proof=None
    node.rear_commit_admitter=lambda:rear_commits.append(
        node._rear_commit_proof) is None and failure!='rear_budget'
    node.rear_evidence_refresher=lambda:(
        refreshes.append('before_final_physical_proof') or
        dict(adopted_newer_epoch=True))
    node._map_sweep_cache={};node._fixed_sweep_cache={};owner=threading.get_ident()
    node._map_identity=lambda:'map';node._geometry_context=lambda:'geometry';node._rear_proof=lambda *args:dict(proven=True)
    def normal(*args,**kwargs):
        assert kwargs['observation_stamp_ns']==now-100_000_000
        assert threading.get_ident()==owner
        time.sleep(.01)
        finished.set()
        if failure=='normal_exception':raise ValueError('NORMAL validation failed')
        return dict(blocked=failure=='normal',reason='NORMAL_ROAD_CONTAINMENT_UNPROVEN')
    node.normal_guard=SimpleNamespace(plan=normal,occupancy=SimpleNamespace(static=SimpleNamespace(tracks=[])))
    node._body_safety=lambda *args:'BODY_COLLISION' if failure=='body' else ''
    node._dynamic_rollout=lambda *args:'TRACKING_ERROR' if failure=='rollout' else ''
    def path(*args,**kwargs):
        assert finished.is_set() and threading.get_ident()==owner # Original retained history first, same GEOS owner.
        calls.append('path');return 'PHYSICAL_BOUNDARY_COLLISION' if failure=='path' else ''
    node._path_safety=path
    def stop(reason):node.state='BLOCKED';node.reason=reason
    node.stop=stop
    value=dict(source_stamp_ns=now-100_000_000,tracker_session_id='session',ready=True,tracks=[]);saved=deepcopy(value)
    proposal=dict(generation=1,current_link='native',tracker_session='session',lead_id=1,accepted_geometry=True,dynamic=dict(points=points,approach_end_s=30.,original_ids=['native']),pair=pair,selected=SimpleNamespace(complete_return=False),owner_map_context='map',config=config,body=body,map_proofs=[],fixed_sweeps=[])
    kwargs=dict(current_link_id='native',speed_kmh=20.,actual_curvature=0.,observation_stamp_ns=now-100_000_000)
    if failure=='normal_exception':
        with pytest.raises(ValueError,match='NORMAL validation failed'):node._admit_proposal(proposal,points,(),(5.,0.,0.),dict(track=dict(id=1)),value,kwargs)
    else:
        admitted=node._admit_proposal(proposal,points,(),(5.,0.,0.),dict(track=dict(id=1)),value,kwargs)
        assert admitted is (failure is None)
    assert finished.is_set() and value==saved
    assert (node.dynamic is not None) is (failure is None)
    assert node.entry_commits==(1 if failure is None else 0)
    assert refreshes==(['before_final_physical_proof']
        if failure in ('rear_budget',None) else [])
    if failure=='rear_budget':
        assert len(rear_commits)==1 and rear_commits[0]['proven']
        assert node.dynamic_debug['proposal_rejected']==\
            'D_FINAL_REAR_SOURCE_BUDGET_UNPROVEN'
    elif failure is None:
        assert len(rear_commits)==1 and rear_commits[0]['proven']


@pytest.mark.parametrize('age,reason,expected',[(.5,'','DEFER'),(.39,'','DEFER'),(.2,'','PREPARATION'),(.61,'SENSOR_SOURCE_STALE','PREPARATION'),(.5,'SENSOR_FAULT','PREPARATION')])
def test_follow_fallback_also_needs_compute_slack_and_never_defers_real_fault(monkeypatch,age,reason,expected):
    import edgenode_dynamic_overtake.node as module
    from edgenode_dynamic_overtake.deadline import ValidationBudget
    now=10_000_000_000;source=now-round(age*1e9);status=dict(source_stamp_ns=source,frame_received_ns=source,published_ns=now-10_000_000)
    guard=SimpleNamespace(max_age_ns=600_000_000,timeout_ns=600_000_000,matched=(status,[],now-100_000_000,now-100_000_000),status=status,steady_time_ns=lambda:now)
    planner=SimpleNamespace(dynamic=None,state='NORMAL',lateral_admission_allowed=True)
    node=SimpleNamespace(rear={},sensor_guard=guard,latest_pose_stamp_ns=now-20_000_000,traffic=dict(ready=True,source_stamp_ns=source,tracks=[dict(motion='MOVING')]),_sensor_pause=None,sensor_reason=lambda ns:reason,coverage=lambda:dict(auxiliary_ready=True,auxiliary_source_ns=source,evidence_published_ns=now-10_000_000,rear_sensors=[]),avoidance_planner=planner,get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=now)),get_parameter=lambda name:SimpleNamespace(value=True),drain_d_inputs=lambda:None,_advance_rear_decode=lambda required:None,_d_deadline_deferrals=0,_d_deadline_state={},_d_plan_costs={'normal':ValidationBudget(.27,.25),'preparation':ValidationBudget(.27,.25),'admission':ValidationBudget(.18,.14),'active':ValidationBudget(.20,.22),'follow':ValidationBudget(.14,.12)})
    calls=[]
    monkeypatch.setattr(module.PlanningNode,'drain_atomic_vehicle_state',lambda self:None)
    monkeypatch.setattr(module.PlanningNode,'drain_atomic_sensor',lambda self:None)
    monkeypatch.setattr(module.PlanningNode,'plan',lambda self:calls.append(
        'PREPARATION' if getattr(planner,'preparation_only',False) else
        ('NORMAL' if planner.lateral_admission_allowed else 'FOLLOW')))
    module.DynamicPlanningNode.plan_with_deadline(node)
    assert calls==([] if expected=='DEFER' else [expected])
    assert status['source_stamp_ns']==source and planner.lateral_admission_allowed
    if expected=='DEFER':
        assert node._d_deadline_state['follow_deferred']
        assert not node._d_plan_costs['follow'].costs
    elif expected=='PREPARATION':
        assert node._d_plan_costs['preparation'].costs
        assert not node._d_plan_costs['follow'].costs


def test_extra_hold_opportunity_preserves_finite_native_tail_and_live_gap_requirement():
    body=sonata_geometry()
    for length in (143.,160.,200.):
        pair=LanePair([(0.,0.,0.),(length,0.,0.)],[(0.,3.5,0.),(length,3.5,0.)],[('native','adjacent')],'left',[length])
        original=maneuver(pair,(5.,0.,0.),0.,20.,lead(),body,additional_hold_distance_m=0.)
        delayed=maneuver(pair,(5.,0.,0.),0.,20.,lead(),body)
        assert delayed['additional_mapped_hold_m']>0.
        assert delayed['hold_reservation_policy']=='ALL_CERTIFIED_NATIVE_SPARE'
        assert delayed['return_start_s']>=original['return_start_s']
        assert delayed['native_handoff_tail_m']==original['native_handoff_tail_m']
        assert delayed['return_end_s']+delayed['native_handoff_tail_m']<=length-.5+1e-9
        assert delayed['required_return_gap_m']==8. and delayed['transition_m']==original['transition_m']
        assert delayed['expected_passing_time_s']>original['expected_passing_time_s']
        assert delayed['approach']==original['approach'] and delayed['entry']==original['entry']
    with pytest.raises(ValueError,match='INVALID_ADDITIONAL'):maneuver(pair,(5.,0.,0.),0.,20.,lead(),body,additional_hold_distance_m=float('nan'))


def test_entry_stage_speed_is_scoped_and_retained_safety_cap_and_time_space_reservations_survive():
    from edgenode_dynamic_overtake.speed_policy import stage_speed_cap,entry_speed
    assert stage_speed_cap('AVOID_ENTRY',20.,18.)==18.
    for phase in ('AVOID_HOLD','RETURN'):assert stage_speed_cap(phase,20.,18.)==20.
    for phase in ('AVOID_ENTRY','AVOID_HOLD','RETURN'):assert stage_speed_cap(phase,20.,18.,9.)==9.
    for phase in ('NORMAL','DETECT','BLOCKED'):
        with pytest.raises(ValueError,match='outside'):stage_speed_cap(phase,20.,18.)
    for requested in (0.,21.,float('nan')):
        with pytest.raises(ValueError,match='entry speed'):entry_speed(20.,requested)
    pair=LanePair([(0.,0.,0.),(200.,0.,0.)],[(0.,3.5,0.),(200.,3.5,0.)],[('native','adjacent')],'left',[200.])
    fast=maneuver(pair,(5.,0.,0.),0.,20.,lead(),sonata_geometry(),entry_speed_kmh=20.)
    smooth=maneuver(pair,(5.,0.,0.),0.,20.,lead(),sonata_geometry(),entry_speed_kmh=18.)
    assert smooth['entry_time_penalty_s']>0. and smooth['nominal_return_start_s']>fast['nominal_return_start_s']
    assert smooth['required_return_gap_m']==8. and smooth['native_handoff_tail_m']==fast['native_handoff_tail_m']
    assert smooth['transition_m']==fast['transition_m'] and smooth['expected_passing_time_s']>fast['expected_passing_time_s']


def test_expired_optional_admission_cancels_before_second_follow_or_worker_submission():
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    from edgenode_dynamic_overtake.deadline import PlanningTransactionDeferred
    planner=DynamicPlanner.__new__(DynamicPlanner);planner.lateral_admission_allowed=True;planner.dynamic=None;planner.state='NORMAL';planner.dynamic_debug={};planner._proposal_map_context='same map';planner._refresh_normal_bank=lambda kwargs:None
    pending=SimpleNamespace(done=lambda:True,result=lambda:{'checks':[]});planner._proposal_future=pending
    def reject(*args):planner.dynamic_debug['proposal_rejected']='D_ADMISSION_SOURCE_AGE_MARGIN';return False
    planner._admit_proposal=reject
    planner._proposal_executor=SimpleNamespace(submit=lambda *args:pytest.fail('must yield instead of submitting another stale job'))
    with pytest.raises(PlanningTransactionDeferred):planner._try_entry(None,None,None,None,None,{})
    assert planner.dynamic is None and planner.state=='NORMAL' and planner._proposal_future is pending
    assert not issubclass(PlanningTransactionDeferred,Exception) # preserved generic failures still latch STOP


@pytest.mark.parametrize('cancel', [True,False])
def test_d_owner_cancellation_keeps_original_sensor_and_distance_gates_and_does_not_swallow_faults(monkeypatch,cancel):
    import edgenode_dynamic_overtake.node as module
    from edgenode_dynamic_overtake.deadline import PlanningTransactionDeferred,ValidationBudget
    source=9_800_000_000;calls=[];planner=SimpleNamespace(dynamic=None,state='NORMAL',lateral_admission_allowed=True)
    node=SimpleNamespace(avoidance_planner=planner,traffic={'tracks':[],'source_stamp_ns':source},get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=10_000_000_000)),get_parameter=lambda name:SimpleNamespace(value=False),_d_plan_costs={'normal':ValidationBudget(.27,.25)},_d_deadline_deferrals=0,_d_deadline_state={},drain_d_inputs=lambda:None,_route_result={'link_ids':['native']},refresh_distance=lambda started,links:calls.append(('distance',links)) or None,publish_avoidance=lambda result:pytest.fail('no stopped result means no publication'))
    monkeypatch.setattr(module.PlanningNode,'drain_atomic_vehicle_state',lambda self:None)
    monkeypatch.setattr(module.PlanningNode,'drain_atomic_sensor',lambda self:None)
    def plan(self):raise PlanningTransactionDeferred('original source too old') if cancel else ValueError('real fault')
    monkeypatch.setattr(module.PlanningNode,'plan',plan)
    monkeypatch.setattr(module.PlanningNode,'refresh_sensor',lambda self,now:calls.append(('sensor',now)))
    if cancel:
        module.DynamicPlanningNode.plan_with_deadline(node)
        assert calls==[('sensor',10_000_000_000),('distance',['native'])]
        assert node._d_deadline_state['no_new_motion_path_or_positive_speed'] and node._d_deadline_deferrals==1
    else:
        with pytest.raises(ValueError,match='real fault'):module.DynamicPlanningNode.plan_with_deadline(node)
        assert not calls and node._d_deadline_deferrals==0
    assert node.traffic['source_stamp_ns']==source and planner.lateral_admission_allowed


def test_full_mapped_hold_is_not_fixed_by_an_optimistic_earlier_lead_speed_forecast():
    body=sonata_geometry();pair=LanePair([(0.,0.,0.),(180.,0.,0.)],[(0.,3.5,0.),(180.,3.5,0.)],[('native','adjacent')],'left',[180.])
    early=dict(lead(),velocity_xy_mps=(7.5/3.6,0.));later=dict(lead(),velocity_xy_mps=(10./3.6,0.))
    old=maneuver(pair,(5.,0.,0.),0.,20.,early,body,entry_speed_kmh=18.)
    current=maneuver(pair,(5.,0.,0.),0.,20.,later,body,entry_speed_kmh=18.)
    assert old['nominal_return_start_s']<current['nominal_return_start_s']
    assert old['return_start_s']==pytest.approx(current['return_start_s'])
    for value in (old,current):
        assert value['return_end_s']+value['native_handoff_tail_m']==pytest.approx(pair.length-.5)
        assert value['required_return_gap_m']==8.
    capped=maneuver(pair,(5.,0.,0.),0.,20.,early,body,additional_hold_distance_m=12.,entry_speed_kmh=18.)
    assert capped['return_start_s']<old['return_start_s'] and capped['additional_mapped_hold_m']==12.


def test_raw_ego_position_velocity_uses_source_displacement_and_preserves_object_estimates():
    from edgenode_dynamic_tracking.ego_history import EgoHistory
    from edgenode_dynamic_overtake.source_ego_speed import source_raw_position_velocity,apply_source_speed
    from copy import deepcopy
    h=EgoHistory()
    for i in range(11):h.add(1_000_000_000+i*50_000_000,(.1*i,0.,0.),100.) # reported simulator units intentionally differ
    sample=source_raw_position_velocity(h,1_400_000_000)
    assert sample['speed_mps']==pytest.approx(2.) and sample['velocity_xy_mps']==pytest.approx([2.,0.])
    assert sample['source_bracket_ns']==[1_100_000_000,1_400_000_000] and 'RAW_EGO_POSITION' in sample['basis']
    track=dict(velocity_xy_mps=[3.,0.],covariance=np.eye(4).tolist(),observed_ns=1_400_000_000)
    value=dict(ready=True,source_stamp_ns=1_400_000_000,ego_source_pose=[(0.,0.,0.),100.],tracks=[track]);saved=deepcopy(track)
    apply_source_speed(value,sample);assert track['relative_velocity_xy_mps']==pytest.approx([1.,0.])
    assert all(track[k]==v for k,v in saved.items()) and value['source_stamp_ns']==1_400_000_000
    assert source_raw_position_velocity(h,1_600_000_000) is None
    assert h.add(1_600_000_000,(300.,0.,0.),0.)
    assert source_raw_position_velocity(h,1_600_000_000) is None # relocation erases the old velocity baseline


def test_d_raw_ego_position_callback_keeps_original_epoch_and_does_not_read_sdk_or_reported_speed():
    from edgenode_dynamic_overtake.tracking_node import RoadTrackingNode
    from edgenode_dynamic_tracking.ego_history import EgoHistory
    from morai_ros2_msgs.msg import EgoVehicleStatus
    node=SimpleNamespace(raw_ego_positions=EgoHistory(),get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=3_010_000_123)));m=EgoVehicleStatus();m.header.stamp.sec=3;m.header.stamp.nanosec=123;m.position.x=10.;m.position.y=20.;m.velocity.x=99.
    RoadTrackingNode.raw_ego_position(node,m)
    assert list(node.raw_ego_positions.rows)==[(3_000_000_123,(10.,20.,0.),0.)]
    m.header.stamp.sec=2;m.position.x=500.;RoadTrackingNode.raw_ego_position(node,m)
    assert len(node.raw_ego_positions.rows)==1 # reordered delivery cannot replace its source


def test_after_cancel_normal_follow_gets_a_fresh_transaction_before_optional_admission(monkeypatch):
    import edgenode_dynamic_overtake.node as module
    from edgenode_dynamic_overtake.deadline import ValidationBudget
    source=9_800_000_000;now=10_000_000_000;calls=[];planner=SimpleNamespace(dynamic=None,state='NORMAL',lateral_admission_allowed=True)
    status={'source_stamp_ns':source};node=SimpleNamespace(_d_follow_before_optional=True,rear={},sensor_guard=SimpleNamespace(matched=(status,[],source,source)),latest_pose_stamp_ns=source,traffic={'tracks':[{'motion':'MOVING'}],'source_stamp_ns':source},get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=now)),get_parameter=lambda name:SimpleNamespace(value=True),avoidance_planner=planner,drain_d_inputs=lambda:None,_d_plan_costs={'normal':ValidationBudget(.27,.25),'follow':ValidationBudget(.14,.12)},_d_deadline_deferrals=0,_d_deadline_state={})
    monkeypatch.setattr(module.PlanningNode,'drain_atomic_vehicle_state',lambda self:None);monkeypatch.setattr(module.PlanningNode,'drain_atomic_sensor',lambda self:None)
    monkeypatch.setattr(module.PlanningNode,'plan',lambda self:calls.append('FOLLOW' if not planner.lateral_admission_allowed else 'OPTIONAL'))
    monkeypatch.setattr(module,'should_defer',lambda self,ns,budget:(False,.4))
    monkeypatch.setattr(module,'should_defer_raw',lambda self,ns,budget:(False,.4))
    module.DynamicPlanningNode.plan_with_deadline(node)
    assert calls==['FOLLOW'] and not node._d_follow_before_optional and planner.lateral_admission_allowed
    module.DynamicPlanningNode.plan_with_deadline(node)
    assert calls==['FOLLOW','OPTIONAL'] and node.traffic['source_stamp_ns']==source
    node._d_follow_before_optional=True
    monkeypatch.setattr(module,'should_defer_raw',lambda self,ns,budget:(True,.05))
    module.DynamicPlanningNode.plan_with_deadline(node)
    assert calls==['FOLLOW','OPTIONAL'] and node._d_follow_before_optional # no freshness slack grants no command


def test_rear_proof_budget_learns_only_uncached_successful_physical_sweeps():
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    planner=DynamicPlanner.__new__(DynamicPlanner);observed=[]
    results=iter((dict(proven=True),
        dict(proven=True,transaction_rear_certificate_reused=True),
        dict(proven=False)))
    planner._rear_proof=lambda *args,**kwargs:next(results)
    planner.rear_evidence_cost_observer=observed.append

    assert planner._observed_rear_proof('fresh')['proven']
    assert planner._observed_rear_proof('cached')['proven']
    assert not planner._observed_rear_proof('failed')['proven']
    assert len(observed)==1 and observed[0]>=0.

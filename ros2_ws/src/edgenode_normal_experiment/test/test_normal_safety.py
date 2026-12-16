from types import SimpleNamespace
import pytest
from shapely.geometry import Polygon,Point,MultiLineString,box as geometry_box
from shapely.ops import unary_union
from shapely.prepared import prep
from shapely.strtree import STRtree
from edgenode_normal_experiment.normal_safety import (
    ExactObservedTiles,NormalSafetyPlanner,_first_visibility_occlusion,
    _query_box,_shape_bounds,_swept_polygon)
from edgenode_planning.avoidance_geometry import swept_body
from edgenode_planning.static_obstacle_planner import AvoidanceConfig
from edgenode_planning.vehicle_geometry import morai_sonata_collision_envelope
from edgenode_planning.lane_geometry import PolylineIndex

PATH=tuple((float(i),0.,0.) for i in range(81))
def box(x,y,width=1.,length=2.):return ((x,y),(x+length,y),(x+length,y+width),(x,y+width))

def planner(*,road_covers=True,boundary_reason=''):
    class Road:
        def covers(self,polygon):return road_covers
    class Boundaries:
        cells={};forbidden=[]
        def swept_reason(self,polygon):return boundary_reason
    return NormalSafetyPlanner(SimpleNamespace(road_corridor=Road(),boundaries=Boundaries()),config=AvoidanceConfig(native_obstacle_geometry=True,continuous_lane_follow=True,deceleration_mps2=4.,observation_padding_m=.1),weights=None,body=morai_sonata_collision_envelope(),route_provider=lambda:{})


def legacy_visibility_occlusion(tree,source,samples):
    for distance,shape in samples:
        rays=MultiLineString(tuple((source,target) for target in shape))
        candidates=tree.query(rays)
        prepared_rays=prep(rays) if len(candidates) else None
        if (prepared_rays is not None and any(
                prepared_rays.intersects(solid) for solid in candidates)):
            return max(0.,distance-2.)
    return None


@pytest.mark.parametrize(('solids','expected'),[
    ([geometry_box(4.,40.,5.,41.)],None),
    ([geometry_box(1.9,-.1,2.1,.1)],4.),
    ([geometry_box(9.4,18.9,9.6,19.1)],44.),
    ([geometry_box(4.8,2.4,5.2,2.6),
      geometry_box(4.9,2.45,5.3,2.65)],14.),
])
def test_visibility_batches_preserve_exact_first_hit_for_no_hit_first_later_and_overlap(
        solids,expected):
    source=(0.,0.)
    samples=tuple((6.+2.*index,((10.,float(index)),))
                  for index in range(32))
    tree=STRtree(solids)
    legacy=legacy_visibility_occlusion(tree,source,samples)
    batched=_first_visibility_occlusion(tree,source,samples)
    assert legacy==expected
    assert batched==legacy


def test_pinned_physical_face_visibility_uses_tracking_not_generic_margin_fan():
    source=(0.,0.);solid=geometry_box(4.8,.9,5.2,1.1)
    tree=STRtree([solid])
    # The generic fan reaches the side reserve, while the actual body plus
    # tracking reserve remains visible. An unproved obstacle must retain the
    # original conservative fan.
    samples=((10.,((10.,2.),),((10.,0.),)),)
    assert _first_visibility_occlusion(tree,source,samples)==8.
    metadata={id(solid):dict(solid_source='MAPPED_STATIC_HISTORY',
        paired_physical_face_proof=True)}
    assert _first_visibility_occlusion(tree,source,samples,
        collision_metadata=metadata) is None

    center_blocker=geometry_box(4.8,-.1,5.2,.1)
    center_tree=STRtree([center_blocker])
    metadata={id(center_blocker):dict(solid_source='MAPPED_CURRENT_RAW',
        paired_physical_face_proof=True)}
    assert _first_visibility_occlusion(center_tree,source,samples,
        collision_metadata=metadata)==8.


def test_immutable_keyed_shape_bounds_and_identical_query_boxes_are_reused_exactly():
    class KeyedShape:
        _d_key=((1.,2.),(3.,4.))
        calls=0
        @property
        def bounds(self):
            self.calls+=1
            return (1.,2.,3.,4.)
    shape=KeyedShape()
    assert _shape_bounds(shape)==(1.,2.,3.,4.)
    assert _shape_bounds(shape)==(1.,2.,3.,4.)
    assert shape.calls==1
    _query_box.cache_clear()
    first=_query_box((1.,2.,3.,4.))
    second=_query_box((1.,2.,3.,4.))
    assert first is second
    assert tuple(first.bounds)==(1.,2.,3.,4.)

def test_identical_route_segment_reuses_exact_swept_polygon_without_geometry_change():
    body=morai_sonata_collision_envelope()
    first=(10.,20.,.1);second=(10.25,20.02,.11)
    expected=Polygon(swept_body(body,first,second))
    _swept_polygon.cache_clear()
    cached=_swept_polygon(body,first,second)
    assert cached.equals_exact(expected,0.)
    assert _swept_polygon(body,first,second) is cached

def test_exact_tiles_never_fill_empty_inside_of_observed_corner():
    memory=ExactObservedTiles();idx=PolylineIndex(PATH)
    result=memory.update([box(20,3,1,4),box(23,3,4,1)],idx,0.,1.12,.1)
    assert not result.covers(Point(21,6))
    assert result.covers(Polygon(box(20,3,1,4)))

def test_missing_observation_preserves_actual_occupied_space():
    memory=ExactObservedTiles();idx=PolylineIndex(PATH);shape=memory.update([box(40,-1,2,4)],idx,0.,1.12,.1)
    retained=memory.update([],idx,0.,1.12,.1)
    assert retained.equals(shape)

def test_normal_clear_road_keeps_original_path_and_never_activates_lateral_mode():
    p=planner();result=p.plan(PATH,[box(30,8)],(0.,0.,0.),speed_kmh=60.,now_sec=0.)
    assert not result['blocked'] and not result['active'] and result['points']==PATH
    assert result['entry_commits']==result['return_commits']==result['generated_transition_count']==0
    assert result['static_avoidance_method']=='NONE_PHASE_A'
    assert result['phase_a_normal_visibility_authority']
    assert result['phase_a_normal_safety']['visibility_speed_cap_kmh'] is None

def test_visibility_only_occlusion_is_diagnostic_on_clear_path(monkeypatch):
    monkeypatch.setattr(
        'edgenode_normal_experiment.normal_safety._first_visibility_occlusion',
        lambda *args,**kwargs: 18.)
    result=planner().plan(PATH,[box(30,8)],(0.,0.,0.),
        speed_kmh=60.,now_sec=0.)
    debug=result['phase_a_normal_safety']
    assert debug['first_conflict_distance_m'] is None
    assert debug['visible_distance_m']==18.
    assert debug['visibility_speed_cap_kmh'] is not None
    assert debug['speed_cap_kmh'] is None
    assert result['speed_cap_kmh'] is None

def test_visibility_cap_remains_authoritative_after_real_path_conflict(
        monkeypatch):
    monkeypatch.setattr(
        'edgenode_normal_experiment.normal_safety._first_visibility_occlusion',
        lambda *args,**kwargs: 10.)
    result=planner().plan(PATH,[box(55,-1,2,4)],(0.,0.,0.),
        speed_kmh=30.,now_sec=0.)
    debug=result['phase_a_normal_safety']
    assert debug['first_conflict_distance_m'] is not None
    assert debug['visibility_speed_cap_kmh'] is not None
    assert debug['speed_cap_kmh']==pytest.approx(
        min(debug['path_conflict_speed_cap_kmh'],
            debug['visibility_speed_cap_kmh']))
    assert result['speed_cap_kmh']==pytest.approx(debug['speed_cap_kmh'])

def test_real_blocker_creates_safe_speed_cap_without_lateral_motion():
    p=planner();result=p.plan(PATH,[box(55,-1,2,4)],(0.,0.,0.),speed_kmh=30.,now_sec=0.)
    assert not result['blocked'] and not result['active'] and result['points']==PATH
    assert result['speed_cap_kmh'] is not None and result['entry_commits']==0

def test_imminent_real_blocker_stops_and_never_searches():
    p=planner();result=p.plan(PATH,[box(8,-1,2,4)],(0.,0.,0.),speed_kmh=60.,now_sec=0.)
    assert result['blocked'] and result['points']==[] and result['speed_cap_kmh']==0.
    assert result['reason']=='NORMAL_BRAKING_DISTANCE'
    conflict=result['failure_context']['path_conflict']
    assert conflict['phase']=='PATH_SWEEP'
    assert conflict['gate'] in ('BODY_DISTANCE','REFERENCE_DISTANCE')
    assert conflict['segment_index']>=0
    assert len(conflict['solid_bounds'])==4


@pytest.mark.parametrize('solid_source',[
    'MAPPED_CURRENT_RAW','MAPPED_STATIC_HISTORY'])
def test_paired_pinned_c3_raw_keeps_tracking_margin_and_real_raw_geometry(
        solid_source):
    from dataclasses import replace
    from edgenode_normal_experiment.observation_memory import \
        NormalObservationMemory
    class PairedPhysicalMemory(NormalObservationMemory):
        def update(self,*args,**kwargs):
            result=super().update(*args,**kwargs)
            self.collision_metadata_by_identity={id(track['shape']):dict(
                solid_source=solid_source,
                paired_physical_face_proof=True)
                for track in self.tracks}
            return result
    obstacle=box(8.,1.35,.1,2.)
    ordinary=planner().plan(PATH,[obstacle],(0.,0.,0.),
        speed_kmh=60.,now_sec=0.,observation_stamp_ns=1)
    assert ordinary['blocked'] and ordinary['reason']=='NORMAL_BRAKING_DISTANCE'

    p=planner();p.config=replace(p.config,tracking_limit_m=.15)
    p.occupancy=PairedPhysicalMemory()
    mapped=p.plan(PATH,[obstacle],(0.,0.,0.),
        speed_kmh=60.,now_sec=0.,observation_stamp_ns=1)
    assert not mapped['blocked'] and mapped['points']==PATH
    assert p._min_clearance>p.config.tracking_limit_m

def test_invalid_source_stops_instead_of_being_treated_as_free_space():
    result=planner().plan(PATH,[],(0.,0.,0.),speed_kmh=20.,observation_valid=False)
    assert result['blocked']


def test_external_selected_path_bypasses_only_a_original_path_memory():
    p=planner()
    blocked=p.plan(PATH,[box(8,-1,2,4)],(0.,0.,0.),speed_kmh=60.,now_sec=0.)
    assert blocked['reason']=='NORMAL_BRAKING_DISTANCE'
    p.set_external_path_selected(True)
    selected=p.plan(PATH,[box(8,-1,2,4)],(0.,4.,0.),speed_kmh=20.,now_sec=.1)
    assert not selected['blocked'] and selected['points']==PATH
    assert selected['phase_a_normal_safety']['external_path_selected'] is True
    p.set_external_path_selected(False)
    assert p.external_path_selected is False


def test_measured_collision_reports_exact_trigger_solid():
    p=planner()
    result=p.plan(PATH,[box(-.2,1.15,.1,.4)],(0.,0.,0.),
                  speed_kmh=5.,now_sec=0.)
    assert result['blocked']
    assert result['reason']=='NORMAL_BODY_OR_REFERENCE_COLLISION'
    context=result['failure_context']
    assert context['phase']=='MEASURED_BODY'
    assert context['gate']=='BODY_NEAREST_DISTANCE'
    assert context['distance_m']<=context['required_m']==pytest.approx(.25)
    assert len(context['solid_bounds'])==4


def test_normal_b2_contact_is_diagnostic_and_keeps_the_original_path():
    reason='LANE_BOUNDARY_COLLISION:B219BS011367'
    result=planner(boundary_reason=reason).plan(PATH,[],(0.,0.,0.),speed_kmh=20.,now_sec=0.)
    assert not result['blocked'] and result['points']==PATH
    assert result['boundary_check_mode']=='diagnostic'
    assert result['boundary_contact_reason']==reason


@pytest.mark.parametrize('reason', [
    'PHYSICAL_BOUNDARY_COLLISION:C3',
    'INVALID_PHYSICAL_BOUNDARY_SWEEP',
])
def test_normal_physical_or_invalid_boundary_reason_stays_fail_closed(reason):
    result=planner(boundary_reason=reason).plan(PATH,[],(0.,0.,0.),speed_kmh=20.,now_sec=0.)
    assert result['blocked'] and result['reason']==reason
    assert result['boundary_check_mode']=='normal_safety'


def test_missing_road_containment_stops_before_a_b2_diagnostic():
    result=planner(road_covers=False,boundary_reason='LANE_BOUNDARY_COLLISION:B2').plan(
        PATH,[],(0.,0.,0.),speed_kmh=20.,now_sec=0.)
    assert result['blocked'] and result['reason']=='NORMAL_ROAD_CONTAINMENT_UNPROVEN'
    assert result['boundary_check_mode']=='normal_safety'


def test_confirmed_history_requires_extended_fresh_clear_proof_to_retire():
    from edgenode_normal_experiment.observation_memory import NormalObservationMemory
    memory=NormalObservationMemory();idx=PolylineIndex(PATH);obj=box(40,-1,2,4)
    memory.update([obj],idx,0.,1.12,.1,pose=(0.,0.,0.),stamp=1,now=0.)
    old=memory.update([obj],idx,0.,1.12,.1,pose=(0.,0.,0.),stamp=2,now=.1)
    for clear_frame in range(1,12):
        result=memory.update([],idx,0.,1.12,.1,pose=(0.,0.,0.),
            stamp=2+clear_frame,now=.1+clear_frame*.1)
    assert result.equals(old) and memory.debug['confirmed']==1
    retired=memory.update([],idx,0.,1.12,.1,pose=(0.,0.,0.),
        stamp=14,now=1.3)
    assert retired.is_empty and memory.debug['confirmed']==0


def test_provisional_return_is_immediate_then_requires_fresh_unoccluded_views_to_retire():
    from edgenode_normal_experiment.observation_memory import NormalObservationMemory
    memory=NormalObservationMemory();idx=PolylineIndex(PATH);obj=box(40,-1,2,4)
    original=memory.update([obj],idx,0.,1.12,.1,pose=(0.,0.,0.),stamp=1,now=0.)
    assert not original.is_empty
    for i in range(10):
        assert memory.update([],idx,0.,1.12,.1,pose=(0.,0.,0.),stamp=1,now=2.).equals(original)
    memory.update([],idx,0.,1.12,.1,pose=(0.,0.,0.),stamp=2,now=.2)
    assert not memory.update([],idx,0.,1.12,.1,pose=(0.,0.,0.),stamp=3,now=.4).is_empty
    assert memory.update([],idx,0.,1.12,.1,pose=(0.,0.,0.),stamp=4,now=.7).is_empty


@pytest.mark.parametrize('confirmation_frames',[1,2])
def test_cleared_static_history_stops_without_latching_and_recovers(confirmation_frames):
    from edgenode_normal_experiment.observation_memory import NormalObservationMemory
    class MetadataMemory(NormalObservationMemory):
        def update(self,*args,**kwargs):
            result=super().update(*args,**kwargs)
            self.collision_metadata_by_identity={id(track['shape']):dict(
                solid_source='STATIC_HISTORY',confirmed=track['confirmed'],
                count=track['count'],clear_frames=track['clear_frames'])
                for track in self.tracks}
            return result
    p=planner();p.occupancy=MetadataMemory();obstacle=box(24,-1,2,4)
    for frame in range(confirmation_frames):
        first=p.plan(PATH,[obstacle],(0.,0.,0.),speed_kmh=20.,
            now_sec=frame*.1,observation_stamp_ns=frame+1)
        assert not first['blocked']

    hold=p.plan(PATH,[],(0.,0.,0.),speed_kmh=44.,
        now_sec=.2,observation_stamp_ns=confirmation_frames+1)
    assert not hold['blocked'] and hold['points']==PATH
    assert hold['speed_cap_kmh']==0.
    assert hold['reason']=='NORMAL_STATIC_CLEAR_HOLD'
    assert hold['failure_context']['zero_speed_required']
    assert hold['failure_context']['path_conflict']['solid_metadata']==dict(
        solid_source='STATIC_HISTORY',confirmed=confirmation_frames==2,
        count=confirmation_frames,
        clear_frames=1)

    clear_views=(3 if confirmation_frames==1 else 12)
    recovered=hold
    for clear_frame in range(2,clear_views+1):
        recovered=p.plan(PATH,[],(0.,0.,0.),speed_kmh=0.,
            now_sec=.1+clear_frame*.1,
            observation_stamp_ns=confirmation_frames+clear_frame)
    final_time=.7 if confirmation_frames==1 else 1.4
    recovered=p.plan(PATH,[],(0.,0.,0.),speed_kmh=0.,
        now_sec=final_time,
        observation_stamp_ns=confirmation_frames+clear_views+1)
    assert not recovered['blocked'] and recovered['speed_cap_kmh'] is None
    assert recovered['reason']==''


def test_first_provisional_static_conflict_stops_without_latching_for_revalidation():
    from edgenode_normal_experiment.observation_memory import NormalObservationMemory
    class MetadataMemory(NormalObservationMemory):
        def update(self,*args,**kwargs):
            result=super().update(*args,**kwargs)
            self.collision_metadata_by_identity={id(track['shape']):dict(
                solid_source='STATIC_HISTORY',confirmed=track['confirmed'],
                count=track['count'],clear_frames=track['clear_frames'])
                for track in self.tracks}
            return result
    p=planner();p.occupancy=MetadataMemory();obstacle=box(8.,-1.,2.,4.)
    hold=p.plan(PATH,[obstacle],(0.,0.,0.),speed_kmh=20.,
        now_sec=0.,observation_stamp_ns=1)
    assert not hold['blocked'] and hold['state']=='NORMAL'
    assert hold['speed_cap_kmh']==0.
    assert hold['reason']=='NORMAL_STATIC_CLEAR_HOLD'
    assert hold['failure_context']['zero_speed_required']
    assert hold['failure_context']['recovery_basis']==\
        'FRESH_STATIC_CONFIRMATION_OR_RETIREMENT'
    assert hold['failure_context']['path_conflict']['solid_metadata']==dict(
        solid_source='STATIC_HISTORY',confirmed=False,count=1,
        clear_frames=0)

    confirmed=p.plan(PATH,[obstacle],(0.,0.,0.),speed_kmh=20.,
        now_sec=.1,observation_stamp_ns=2)
    assert confirmed['blocked']
    assert confirmed['reason']=='NORMAL_BRAKING_DISTANCE'


def test_current_occluder_prevents_retiring_an_unconfirmed_real_object():
    from edgenode_normal_experiment.observation_memory import NormalObservationMemory
    memory=NormalObservationMemory();idx=PolylineIndex(PATH);obj=box(40,-1,2,4);closer=box(20,-1,2,3)
    memory.update([obj],idx,0.,1.12,.1,pose=(0.,0.,0.),stamp=1,now=0.)
    for i in range(2,15):
        result=memory.update([closer],idx,0.,1.12,.1,pose=(0.,0.,0.),stamp=i,now=i*.1)
    assert result.covers(Polygon(obj))

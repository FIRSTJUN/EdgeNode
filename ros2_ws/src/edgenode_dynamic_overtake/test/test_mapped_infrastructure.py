from types import SimpleNamespace
import time

import numpy as np
import pytest
from shapely.geometry import LineString, Polygon
from shapely.ops import unary_union

from edgenode_dynamic_overtake.mapped_infrastructure import (
    BASIS, MappedPhysicalInfrastructureFilter)
from edgenode_dynamic_overtake.geometry_ops import inflate
from edgenode_dynamic_overtake.planner import DynamicPlanner
from edgenode_dynamic_overtake.scene_memory import (
    LazyCollisionMetadata, SceneMemory,
    historical_unknowns_resolved_by_current_islands)
from edgenode_planning.hdmap_boundaries import HDMapBoundaries
from edgenode_planning.lane_geometry import PolylineIndex
from edgenode_planning.vehicle_geometry import morai_sonata_collision_envelope


SOURCE = 1_000_000_000
DIGEST = '0' * 64


def footprint(x0, x1, y0=-.05, y1=.05):
    xm = (x0 + x1) / 2
    ym = (y0 + y1) / 2
    return [(x0, y0), (xm, y0), (x1, y0), (x1, ym),
            (x1, y1), (xm, y1), (x0, y1), (x0, ym)]


def fixture(*, count=7, pinned=True):
    boundaries = HDMapBoundaries.__new__(HDMapBoundaries)
    boundaries.forbidden = []
    boundaries.cells = {}
    boundaries.install_physical_segments(
        {'C3_LOW_PHYSICAL': [((0., 0., 0.), (60., 0., 0.))]})
    provenance = ('SURVEYED_C3_ARTIFACT:' + DIGEST,) if pinned else ()
    source = ('MORAI_HDMap_SURFACES:sha256:base;'
              'SURVEYED_C3_ARTIFACT:sha256:' + DIGEST) if pinned else ''
    network = SimpleNamespace(boundaries=boundaries,
        road_corridor=SimpleNamespace(source=source, provenance=provenance))
    body = morai_sonata_collision_envelope()
    classifier = MappedPhysicalInfrastructureFilter(network, body,
        band_m=.35)
    pieces = [footprint(4. * i, 4. * i + 3.) for i in range(count)]
    points = [point for piece in pieces for point in piece]
    track = dict(id=7, motion='UNKNOWN', velocity_valid=False,
        missed=False, usable=False, observed_ns=SOURCE,
        state_source_ns=SOURCE,
        source_footprints_raw=[pieces[2]])
    value = dict(ready=True, source_stamp_ns=SOURCE,
        tracker_session_id='session', tracks=[track],
        observation_scene=dict(source_ns=SOURCE, points=points))
    return classifier, value, boundaries, pieces


def sparse_fixture(*, stations=(0., 8., 16.)):
    classifier, value, boundaries, _ = fixture()
    pieces = []
    for station in stations:
        pieces.extend([
            footprint(station, station + .55, -.05, .05),
            footprint(station + .2, station + .75, -.08, .08)])
    # A joined second-view box can be wider than the core C3 band while all
    # of its support still lies inside the bounded 2x track-support band.
    joined = footprint(.1, .7, .55, .65)
    points = [point for piece in (*pieces, joined) for point in piece]
    value['observation_scene']['points'] = points
    value['tracks'][0]['source_footprints_raw'] = [pieces[0], joined]
    return classifier, value, boundaries, pieces, joined


def island_fixture():
    boundaries = HDMapBoundaries.__new__(HDMapBoundaries)
    boundaries.forbidden = []
    boundaries.cells = {}
    sources = {
        'I1': [((0., 0., 0.), (0., 30., 0.))],
        'I2': [((0., 30., 0.), (1., 30., 0.))],
        'I3': [((1., 30., 0.), (1., 0., 0.))],
        'I4': [((1., 0., 0.), (0., 0., 0.))],
    }
    boundaries.install_physical_segments(sources)
    island = Polygon([(0., 0.), (0., 30.), (1., 30.), (1., 0.)])
    source_ids = tuple(sources)
    road = SimpleNamespace(
        source=('MORAI_HDMap_SURFACES:sha256:base;'
                'SURVEYED_C3_ARTIFACT:sha256:' + DIGEST),
        provenance=('SURVEYED_C3_ARTIFACT:' + DIGEST,),
        _surveyed_negative_islands=((source_ids, island),))
    network = SimpleNamespace(boundaries=boundaries, road_corridor=road)
    classifier = MappedPhysicalInfrastructureFilter(
        network, morai_sonata_collision_envelope(), band_m=.35)
    pieces = [
        footprint(-.1, .1, 10., 10.4),
        footprint(.05, .65, 9.5, 11.)]
    track = dict(id=9, motion='UNKNOWN', velocity_valid=False,
        missed=False, usable=False, observed_ns=SOURCE,
        state_source_ns=SOURCE, source_footprints_raw=pieces)
    value = dict(ready=True, source_stamp_ns=SOURCE,
        tracker_session_id='session', tracks=[track],
        observation_scene=dict(source_ns=SOURCE,
            points=[point for piece in pieces for point in piece]))
    return classifier, value, boundaries, pieces


def paired_face_fixture():
    boundaries=HDMapBoundaries.__new__(HDMapBoundaries)
    boundaries.forbidden=[];boundaries.cells={}
    boundaries.install_physical_segments({
        'C3_FACE_A': [((0.,0.,0.),(30.,0.,0.))],
        'C3_FACE_B': [((0.,.9,0.),(30.,.9,0.))]})
    road=SimpleNamespace(
        source=('MORAI_HDMap_SURFACES:sha256:base;'
                'SURVEYED_C3_ARTIFACT:sha256:'+DIGEST),
        provenance=('SURVEYED_C3_ARTIFACT:'+DIGEST,))
    classifier=MappedPhysicalInfrastructureFilter(
        SimpleNamespace(boundaries=boundaries,road_corridor=road),
        morai_sonata_collision_envelope(),band_m=.35)
    piece=footprint(8.,9.8,-.1,1.)
    track=dict(id=12,motion='UNKNOWN',velocity_valid=False,missed=False,
        usable=False,observed_ns=SOURCE,state_source_ns=SOURCE,
        source_footprints_raw=[piece])
    value=dict(ready=True,source_stamp_ns=SOURCE,
        tracker_session_id='session',tracks=[track],
        observation_scene=dict(source_ns=SOURCE,points=list(piece)))
    return classifier,value,piece


def test_compact_raw_crossing_two_separated_pinned_faces_is_tagged_not_removed():
    classifier,value,piece=paired_face_fixture()
    filtered=classifier.filter_snapshot(value)
    proof=filtered['mapped_physical_infrastructure_nontraffic']
    assert filtered['tracks']==[]
    assert filtered['observation_scene'] is value['observation_scene']
    assert proof['mapped_current_raw_footprints']==[
        [list(point) for point in piece]]
    paired=proof['accepted_paired_physical_faces']
    assert len(paired)==1
    assert paired[0]['source_ids']==['C3_FACE_A','C3_FACE_B']
    assert paired[0]['face_separation_m']==pytest.approx(.9)
    assert paired[0]['minimum_face_separation_m']==pytest.approx(.7)
    assert paired[0]['minimum_face_residual_m']==pytest.approx(0.)
    assert paired[0]['maximum_face_residual_m']==pytest.approx(0.)
    assert paired[0]['anchor_band_m']==pytest.approx(.175)
    assert paired[0]['exact_face_count']==2
    assert proof['raw_collision_points_preserved']
    assert proof['c3_physical_hard_gate_preserved']
    memory=SceneMemory(lambda:filtered,cached_observation_properties=True)
    index=PolylineIndex([(0.,0.,0.),(30.,0.,0.)])
    geometry=memory.update((piece,),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=SOURCE,now=1.)
    assert geometry.intersects(Polygon(piece))
    assert any(metadata==dict(solid_source='MAPPED_CURRENT_RAW',
        paired_physical_face_proof=True) for metadata in
        memory.collision_metadata_by_identity.values())


def test_compact_raw_may_end_inside_registration_band_of_far_pinned_face():
    classifier,value,_=paired_face_fixture()
    piece=footprint(8.,9.8,-.1,.8)
    value['observation_scene']['points']=list(piece)
    value['tracks'][0]['source_footprints_raw']=[piece]
    filtered=classifier.filter_snapshot(value)
    proof=filtered['mapped_physical_infrastructure_nontraffic']
    assert filtered['tracks']==[]
    paired=proof['accepted_paired_physical_faces']
    assert len(paired)==1
    assert paired[0]['evidence_mode']==\
        'PINNED_C3_PAIRED_PHYSICAL_BAND_CURRENT_RAW'
    assert paired[0]['maximum_face_residual_m']==pytest.approx(.1)
    assert paired[0]['exact_face_count']==1
    memory=SceneMemory(lambda:filtered,cached_observation_properties=True)
    index=PolylineIndex([(0.,0.,0.),(30.,0.,0.)])
    geometry=memory.update((piece,),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=SOURCE,now=1.)
    assert geometry.intersects(Polygon(piece))
    assert dict(solid_source='MAPPED_CURRENT_RAW',
        paired_physical_face_proof=True) in tuple(
            memory.collision_metadata_by_identity.values())


def test_compact_raw_narrow_anchor_offset_can_bind_two_pinned_faces():
    classifier,value,_=paired_face_fixture()
    piece=footprint(8.,9.8,.1,.7)
    value['observation_scene']['points']=list(piece)
    value['tracks'][0]['source_footprints_raw']=[piece]
    filtered=classifier.filter_snapshot(value)
    paired=filtered['mapped_physical_infrastructure_nontraffic'][
        'accepted_paired_physical_faces']
    assert filtered['tracks']==[] and len(paired)==1
    assert paired[0]['evidence_mode']==\
        'PINNED_C3_PAIRED_PHYSICAL_BAND_CURRENT_RAW'
    assert paired[0]['minimum_face_residual_m']==pytest.approx(.1)
    assert paired[0]['maximum_face_residual_m']==pytest.approx(.2)
    assert paired[0]['anchor_band_m']==pytest.approx(.175)
    assert paired[0]['exact_face_count']==0


def test_proximity_to_two_faces_without_one_exact_crossing_is_not_proof():
    classifier,value,_=paired_face_fixture()
    piece=footprint(8.,9.8,.2,.7)
    value['observation_scene']['points']=list(piece)
    value['tracks'][0]['source_footprints_raw']=[piece]
    assert classifier.filter_snapshot(value) is value


def test_two_faces_of_pinned_closed_island_use_bounded_registration_band():
    classifier,value,_=paired_face_fixture()
    classifier.network.road_corridor._surveyed_negative_islands=((
        ('C3_FACE_A','C3_FACE_B'),
        Polygon([(-1.,-.2),(31.,-.2),(31.,1.1),(-1.,1.1)])),)
    piece=footprint(8.,9.8,.3,.6)
    value['observation_scene']['points']=list(piece)
    value['tracks'][0]['source_footprints_raw']=[piece]
    filtered=classifier.filter_snapshot(value)
    paired=filtered['mapped_physical_infrastructure_nontraffic'][
        'accepted_paired_physical_faces']
    assert filtered['tracks']==[] and len(paired)==1
    assert paired[0]['evidence_mode']==\
        'PINNED_C3_CLOSED_ISLAND_PAIRED_BAND_CURRENT_RAW'
    assert paired[0]['minimum_face_residual_m']==pytest.approx(.3)
    assert paired[0]['maximum_face_residual_m']==pytest.approx(.3)
    assert paired[0]['anchor_band_m']==pytest.approx(.35)
    assert paired[0]['closed_island_pair_proof'] is True
    memory=SceneMemory(lambda:filtered,cached_observation_properties=True)
    index=PolylineIndex([(0.,0.,0.),(30.,0.,0.)])
    geometry=memory.update((piece,),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=SOURCE,now=1.)
    assert geometry.intersects(Polygon(piece))
    assert dict(solid_source='MAPPED_CURRENT_RAW',
        paired_physical_face_proof=True) in tuple(
            memory.collision_metadata_by_identity.values())


def test_paired_face_proof_retires_prior_generic_static_duplicate():
    classifier,value,piece=paired_face_fixture()
    filtered=classifier.filter_snapshot(value)
    memory=SceneMemory(lambda:filtered,cached_observation_properties=True)
    memory.static.tracks=[dict(
        shape=Polygon(inflate(piece,.1)),count=2,seen_sequence=0,
        confirmed=True,last_seen=.5,clear_frames=0)]
    index=PolylineIndex([(0.,0.,0.),(30.,0.,0.)])
    geometry=memory.update((piece,),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=SOURCE,now=1.)
    assert not memory.static.tracks
    assert geometry.intersects(Polygon(piece))
    metadata=tuple(memory.collision_metadata_by_identity.values())
    assert dict(solid_source='MAPPED_CURRENT_RAW',
        paired_physical_face_proof=True) in metadata
    assert not any(row['solid_source']=='STATIC_HISTORY' for row in metadata)


def test_scene_pair_join_keeps_unowned_raw_proof_with_one_c3_tree_query():
    classifier,value,piece=paired_face_fixture()
    noise=[footprint(40.+index,40.4+index,5.,5.2)
           for index in range(100)]
    value['observation_scene']['points']=[
        point for current in (piece,*noise) for point in current]
    value['tracks']=[]
    classifier._pinned_records()
    original=classifier._tree
    calls=[]
    class MeasuredTree:
        def query(self,shape):
            calls.append(shape)
            return original.query(shape)
    classifier._tree=MeasuredTree()
    filtered=classifier.filter_snapshot(value)
    assert filtered['tracks']==[]
    assert len(calls)==1
    assert filtered['mapped_physical_infrastructure_nontraffic'][
        'accepted_paired_physical_faces']


def test_scene_pair_join_combines_only_compact_complementary_face_fragments():
    classifier,value,_=paired_face_fixture()
    first=footprint(8.,9.8,-.1,.1)
    second=footprint(8.05,9.75,.8,1.)
    pieces=[first,second]
    value['observation_scene']['points']=[
        point for piece in pieces for point in piece]
    value['tracks'][0]['source_footprints_raw']=pieces
    filtered=classifier.filter_snapshot(value)
    proof=filtered['mapped_physical_infrastructure_nontraffic']
    paired=proof['accepted_paired_physical_faces']
    assert filtered['tracks']==[]
    assert len(paired)==2
    assert all(row['fragment_aggregate_proof'] for row in paired)
    assert all(row['fragment_count']==2 for row in paired)
    assert {tuple(row['source_ids']) for row in paired}=={
        ('C3_FACE_A','C3_FACE_B')}
    assert proof['raw_collision_point_count']==16
    assert proof['raw_collision_points_preserved']


def test_scene_pair_join_never_combines_vehicle_length_separated_fragments():
    classifier,value,_=paired_face_fixture()
    first=footprint(8.,9.8,-.1,.1)
    second=footprint(10.7,12.5,.8,1.)
    pieces=[first,second]
    value['observation_scene']['points']=[
        point for piece in pieces for point in piece]
    value['tracks'][0]['source_footprints_raw']=pieces
    filtered=classifier.filter_snapshot(value)
    assert filtered is value


def test_single_face_margin_proof_is_lazy_and_keeps_frame_classifier_generic():
    classifier,value,_=paired_face_fixture()
    one_face=footprint(8.,9.8,-.1,.2)
    value['observation_scene']['points']=list(one_face)
    value['tracks'][0]['source_footprints_raw']=[one_face]
    assert classifier.filter_snapshot(value) is value
    proof=classifier.single_physical_face_margin_proof(one_face)
    assert proof['evidence_mode']==\
        'PINNED_C3_SINGLE_PHYSICAL_FACE_MARGIN_LAZY_RAW'
    assert proof['raw_margin_only'] is True


def test_lazy_single_face_proof_accepts_normalized_convex_hull():
    classifier,_,_=paired_face_fixture()
    original=footprint(8.,9.8,-.1,.2)
    normalized=list(Polygon(original).convex_hull.exterior.coords)[:-1]
    assert len(normalized)==4
    proof=classifier.single_physical_face_margin_proof(normalized)
    assert proof['evidence_mode']==\
        'PINNED_C3_SINGLE_PHYSICAL_FACE_MARGIN_LAZY_RAW'
    assert proof['raw_margin_only'] is True

    metadata=LazyCollisionMetadata(
        {7:dict(solid_source='CURRENT_RAW',
            paired_physical_face_proof=False)},
        {7:normalized},classifier.single_physical_face_margin_proof)
    resolved=metadata.get(7)
    assert resolved['solid_source']=='MAPPED_CURRENT_RAW'
    assert resolved['paired_physical_face_proof'] is True


def test_lazy_single_face_proof_retires_only_after_three_clear_views():
    classifier,_,_=paired_face_fixture()
    piece=footprint(8.,9.8,-.1,.2)
    value=dict(ready=True,source_stamp_ns=SOURCE,
        tracker_session_id='session',tracks=[],
        observation_scene=dict(source_ns=SOURCE,points=list(piece)))
    class Provider:
        def snapshot(self):return value
        def _single_physical_face_margin_proof(self,raw):
            return classifier.single_physical_face_margin_proof(raw,.1)
    provider=Provider()
    memory=SceneMemory(provider.snapshot,cached_observation_properties=True)
    index=PolylineIndex([(0.,0.,0.),(30.,0.,0.)])
    memory.update((piece,),index,0.,1.12,.1,
        pose=(0.,-5.,0.),stamp=SOURCE,now=1.)

    candidates=memory.tree.query(Polygon(inflate(piece,.1)))
    resolved=[memory.collision_metadata_by_identity.get(id(candidate))
        for candidate in candidates]
    proof=next(row for row in resolved
        if isinstance(row,dict) and
        row.get('solid_source')=='MAPPED_CURRENT_RAW')
    assert proof['paired_physical_face_proof'] is True
    assert proof['single_physical_face_margin_only'] is True
    assert proof['solid_source']=='MAPPED_CURRENT_RAW'

    second_source=SOURCE+100_000_000
    value['source_stamp_ns']=second_source
    value['observation_scene']=dict(source_ns=second_source,
        points=list(piece))
    memory.update((piece,),index,0.,1.12,.1,
        pose=(0.,-5.,0.),stamp=second_source,now=1.1)

    assert len(memory.static.tracks)==1
    assert memory.static.tracks[0]['count']==2
    assert memory.static.tracks[0]['confirmed'] is True
    history=memory.debug['static_history_filter']
    assert history['admitted_to_static_history']==1
    assert history['mapped_physical_face_clear_retired']==0
    assert history['current_raw_collision_preserved'] is True
    assert history['c3_physical_hard_gate_preserved'] is True

    # The confirmed union is a new GEOS object, but every recent immutable
    # raw footprint still proves the same pinned C3 face.  Resolve that
    # provenance only when the history solid is actually queried.
    candidates=memory.tree.query(Polygon(inflate(piece,.1)))
    resolved=[memory.collision_metadata_by_identity.get(id(candidate))
        for candidate in candidates]
    history_proof=next(row for row in resolved
        if isinstance(row,dict) and
        row.get('solid_source')=='MAPPED_STATIC_HISTORY')
    assert history_proof['paired_physical_face_proof'] is True
    assert history_proof['static_history_physical_face_proof'] is True
    assert history_proof['physical_face_source_ids']==['C3_FACE_A']

    # A single dropout and a second fresh clear view retain the history. Only
    # the third unobstructed source after 0.6 s may use the pinned-map proof.
    for step,now in ((1,1.3),(2,1.5),(3,1.8)):
        source=second_source+step*100_000_000
        value['source_stamp_ns']=source
        value['observation_scene']=dict(source_ns=source,points=[])
        memory.update((),index,0.,1.12,.1,
            pose=(0.,-5.,0.),stamp=source,now=now)
        if step<3:assert len(memory.static.tracks)==1
    assert memory.geometry.is_empty
    assert memory.debug['static_history_filter'][
        'mapped_physical_face_clear_retired']==1


def test_lazy_static_history_requires_every_recent_raw_on_same_physical_face():
    pieces=(footprint(8.,9.8,-.1,.2),footprint(18.,19.8,-.1,.2))
    calls=[]
    def resolve(piece):
        calls.append(piece)
        source='C3_FACE_A' if piece[0][0]<10. else 'C3_FACE_B'
        return dict(raw_margin_only=True,source_ids=[source])
    metadata=LazyCollisionMetadata(
        {7:dict(solid_source='STATIC_HISTORY',confirmed=True)},
        {7:dict(static_history_recent_raw_pieces=pieces)},resolve)
    resolved=metadata.get(7)
    assert len(calls)==2
    assert resolved['solid_source']=='STATIC_HISTORY'
    assert 'paired_physical_face_proof' not in resolved


def test_single_face_lazy_proof_uses_bounded_registration_tolerance_and_tags_raw():
    classifier,_,_=paired_face_fixture()
    # Parallel short raw face is separated from the exact pinned line by the
    # configured observation padding.  It remains a collision solid; only its
    # duplicated generic obstacle margin can be reduced to tracking margin.
    piece=footprint(8.,9.8,.04,.14)
    assert classifier.single_physical_face_margin_proof(piece) is None
    proof=classifier.single_physical_face_margin_proof(piece,.1)
    assert proof['observation_registration_tolerance_m']==pytest.approx(.1)
    assert proof['physical_face_nearest_residual_m']==pytest.approx(.04)
    assert proof['exact_face_intersection'] is False
    metadata=LazyCollisionMetadata(
        {7:dict(solid_source='CURRENT_RAW',
            paired_physical_face_proof=False)},
        {7:piece},lambda raw:classifier.single_physical_face_margin_proof(
            raw,.1))
    resolved=metadata.get(7)
    assert resolved['solid_source']=='MAPPED_CURRENT_RAW'
    assert resolved['paired_physical_face_proof'] is True
    assert resolved['single_physical_face_margin_only'] is True


def test_lazy_direct_raw_reuses_stronger_paired_face_proof():
    classifier,_,piece=paired_face_fixture()
    proof=classifier.single_physical_face_margin_proof(piece,.1)
    assert proof['evidence_mode']=='PINNED_C3_PAIRED_PHYSICAL_LAZY_RAW'
    assert proof['paired_evidence_mode']==\
        'PINNED_C3_PAIRED_PHYSICAL_FACES_CURRENT_RAW'
    assert proof['source_ids']==['C3_FACE_A','C3_FACE_B']
    assert proof['raw_margin_only'] is True
    assert proof['lazy_conflict_only'] is True


def test_single_face_registration_tolerance_never_reaches_lane_interior():
    classifier,_,_=paired_face_fixture()
    assert classifier.single_physical_face_margin_proof(
        footprint(8.,9.8,.11,.21),.1) is None


def test_unconditioned_moving_pair_reduces_projection_to_current_raw_only():
    classifier,value,piece=paired_face_fixture()
    second=footprint(8.1,9.7,.02,.88)
    source=value['source_stamp_ns']
    pieces=[piece,second]
    moving=dict(value['tracks'][0],motion='MOVING',velocity_valid=True,
        usable=True,missed=False,road_motion_conditioned=False,frames=8,
        observed_ns=source,state_source_ns=source,
        source_footprints_raw=pieces,heading_rad=0.,
        center_xy=(8.9,.45),velocity_xy_mps=(-8.,-5.),
        covariance=[[9.,0.,0.,0.],[0.,9.,0.,0.],
                    [0.,0.,9.,0.],[0.,0.,0.,9.]],
        vehicle_length_model_m=4.93,vehicle_width_model_m=2.12)
    value=dict(value,tracks=[moving],observation_scene=dict(
        source_ns=source,points=[point for raw in pieces for point in raw]))
    current={'value':value}
    planner=bare_planner(value,classifier,None)
    planner._raw_traffic_provider=lambda:current['value']
    memory=SceneMemory(planner._mapped_traffic_value)
    memory.update(pieces,PolylineIndex([(0.,0.),(30.,0.)]),0.,1.12,.1,
        pose=(0.,-5.,0.),stamp=source,now=1.)
    record=memory.vehicles[('session',12)]
    assert record['mapped_physical_infrastructure_raw_only']
    assert record['mapped_paired_moving_raw_proof']['raw_piece_count']==2
    assert record['shape'].bounds[2]-record['shape'].bounds[0]<2.1
    assert record['shape'].bounds[3]-record['shape'].bounds[1]<1.31
    metadata=tuple(memory.collision_metadata_by_identity.values())
    assert any(row.get('solid_source')=='MAPPED_VEHICLE_RAW'
        for row in metadata)


def test_fresh_paired_c3_proof_overrides_only_stale_road_conditioning_history():
    classifier,value,piece=paired_face_fixture()
    second=footprint(8.1,9.7,.02,.88)
    source=value['source_stamp_ns']
    pieces=[piece,second]
    moving=dict(value['tracks'][0],motion='MOVING',velocity_valid=True,
        usable=True,missed=False,road_motion_conditioned=False,frames=8,
        observed_ns=source,state_source_ns=source,
        source_footprints_raw=pieces,heading_rad=0.,
        center_xy=(8.9,.45),velocity_xy_mps=(-8.,-5.),
        covariance=[[9.,0.,0.,0.],[0.,9.,0.,0.],
                    [0.,0.,9.,0.],[0.,0.,0.,9.]],
        vehicle_length_model_m=4.93,vehicle_width_model_m=2.12)
    value=dict(value,tracks=[moving],observation_scene=dict(
        source_ns=source,points=[point for raw in pieces for point in raw]))
    current={'value':value}
    planner=bare_planner(value,classifier,None)
    planner._raw_traffic_provider=lambda:current['value']
    memory=SceneMemory(planner._mapped_traffic_value)
    previous=dict(moving,road_motion_conditioned=True,
        observed_ns=source-100_000_000,state_source_ns=source-100_000_000)
    memory.vehicles[('session',12)]=dict(
        shape=Polygon(inflate(piece,.1)),
        observed_ns=previous['observed_ns'],motion='MOVING',
        last_observed_track=previous,first_observed_track=previous,
        ever_velocity_valid=True,ever_classified_actor=True,
        ever_road_motion_conditioned=True,
        unclassified_raw_collision_only=False)
    memory.update(pieces,PolylineIndex([(0.,0.),(30.,0.)]),0.,1.12,.1,
        pose=(0.,-5.,0.),stamp=source,now=1.)
    record=memory.vehicles[('session',12)]
    assert record['ever_road_motion_conditioned'] is True
    assert record['mapped_physical_infrastructure_raw_only']
    assert record['mapped_paired_moving_raw_proof']['raw_piece_count']==2
    assert record['shape'].bounds[2]-record['shape'].bounds[0]<2.1
    assert record['shape'].bounds[3]-record['shape'].bounds[1]<1.31


def test_unconditioned_moving_pair_never_reduces_road_conditioned_actor():
    classifier,value,piece=paired_face_fixture()
    source=value['source_stamp_ns']
    pieces=[piece,footprint(8.1,9.7,.02,.88)]
    moving=dict(value['tracks'][0],motion='MOVING',velocity_valid=True,
        usable=True,missed=False,road_motion_conditioned=True,frames=8,
        observed_ns=source,state_source_ns=source,
        source_footprints_raw=pieces)
    keys={tuple(sorted((float(p[0]),float(p[1])) for p in raw))
        for raw in pieces}
    assert classifier.unconditioned_moving_paired_raw_proof(
        moving,source,keys) is None


def test_single_face_transverse_corner_and_vehicle_length_stay_generic():
    classifier,value,_=paired_face_fixture()
    corner=footprint(8.,8.2,-.1,.2)
    value['observation_scene']['points']=list(corner)
    value['tracks'][0]['source_footprints_raw']=[corner]
    assert classifier.filter_snapshot(value) is value
    assert classifier.single_physical_face_margin_proof(corner) is None

    classifier,value,_=paired_face_fixture()
    long_piece=footprint(8.,11.,-.1,1.)
    value['observation_scene']['points']=list(long_piece)
    value['tracks'][0]['source_footprints_raw']=[long_piece]
    assert classifier.filter_snapshot(value) is value
    assert classifier.single_physical_face_margin_proof(long_piece) is None


def test_long_pinned_c3_run_partitions_only_unknown_track_and_keeps_all_raw():
    classifier, value, _, _ = fixture()
    filtered = classifier.filter_snapshot(value)
    proof = filtered['mapped_physical_infrastructure_nontraffic']
    assert filtered['tracks'] == []
    assert proof['basis'] == BASIS
    assert proof['excluded_tracks'][0]['track_id'] == 7
    assert proof['accepted_runs'][0]['span_m'] >= 4 * 4.93
    assert proof['raw_collision_points_preserved']
    assert proof['raw_collision_point_count'] == len(
        value['observation_scene']['points'])
    assert filtered['observation_scene'] is value['observation_scene']


def test_short_unpinned_or_lane_interior_support_never_reclassifies_vehicle():
    short, value, _, _ = fixture(count=4)
    assert short.filter_snapshot(value) is value
    unpinned, value, _, _ = fixture(pinned=False)
    assert unpinned.filter_snapshot(value) is value
    classifier, value, _, _ = fixture()
    value['tracks'][0]['source_footprints_raw'] = [
        footprint(8., 11., .8, 2.8)]
    assert classifier.filter_snapshot(value)['tracks'] == value['tracks']


def test_artifact_source_and_provenance_must_carry_same_exact_digest():
    classifier, value, _, _ = fixture()
    road = classifier.network.road_corridor
    road.provenance = ('SURVEYED_C3_ARTIFACT:' + '1' * 64,)
    assert classifier.filter_snapshot(value) is value

    classifier, value, _, _ = fixture()
    classifier.network.road_corridor.source = \
        'SURVEYED_C3_ARTIFACT:sha256:' + 'not-a-digest'
    assert classifier.filter_snapshot(value) is value


def test_moving_static_or_mixed_support_keeps_existing_actor_path():
    for motion, velocity_valid in [('MOVING', True), ('STATIC', True)]:
        classifier, value, _, _ = fixture()
        value['tracks'][0].update(motion=motion,
                                  velocity_valid=velocity_valid)
        assert classifier.filter_snapshot(value)['tracks'] == value['tracks']
    classifier, value, _, pieces = fixture()
    value['tracks'][0]['source_footprints_raw'] = [
        pieces[2], footprint(8., 11., .8, 2.8)]
    assert classifier.filter_snapshot(value)['tracks'] == value['tracks']


def test_line_run_scan_is_demand_driven_by_current_or_historical_unknown():
    classifier, value, _, _ = fixture()
    value['tracks'][0].update(motion='MOVING', velocity_valid=True,
                              usable=True)
    assert classifier.filter_snapshot(value) is value
    assert classifier.timing_ms['runs_required'] is False

    # An unresolved UNKNOWN retained by SceneMemory still requests the same
    # current-source line proof even when this frame's track is already
    # classified.  The caller supplies only that state bit; all exact run
    # predicates remain inside the classifier.
    historical = classifier.filter_snapshot(
        value, require_historical_runs=True)
    assert historical['tracks'] == value['tracks']
    proof = historical['mapped_physical_infrastructure_nontraffic']
    assert proof['accepted_runs']
    assert proof['excluded_tracks'] == []
    assert proof['historical_unknown_runs_requested']
    assert proof['raw_collision_points_preserved']
    assert classifier.timing_ms['runs_required'] is True


@pytest.mark.parametrize('factory',[fixture,sparse_fixture])
def test_vector_projection_replays_identical_geos_run_extrema(
        factory,monkeypatch):
    classifier,value,*_=factory()
    points=value['observation_scene']['points']
    fast=classifier._runs(points)

    monkeypatch.setattr(classifier,'_line_vertex_metrics',
        lambda index,piece:None)
    original=classifier._runs(points)

    assert fast==original


def test_batch_line_metrics_are_identical_to_per_piece_vector_metrics():
    classifier,_,_,pieces=fixture(count=37)
    classifier._pinned_records()
    batch=classifier._line_vertex_metrics_batch(0,pieces)
    individual=[classifier._line_vertex_metrics(0,piece) for piece in pieces]

    assert batch is not None
    assert len(batch)==len(individual)
    for actual,expected in zip(batch,individual):
        assert np.array_equal(actual[0],expected[0])
        assert np.array_equal(actual[1],expected[1])


def test_batch_island_broad_phase_matches_per_piece_exact_classifier():
    classifier,value,_,pieces=island_fixture()
    pieces=list(pieces)+[footprint(-100.,-99.,-40.,-39.)]
    current=[]
    for position,piece in enumerate(pieces):
        shape=Polygon(piece)
        current.append((position,piece,shape,
            tuple(sorted(tuple(point) for point in piece))))

    batch=classifier._raw_islands(current)
    single=tuple(classifier._raw_island(row[2]) for row in current)

    assert [row is None for row in batch]==[row is None for row in single]
    for actual,expected in zip(batch,single):
        if actual is None:continue
        assert actual['source_ids']==expected['source_ids']
        assert actual['shape'].wkb==expected['shape'].wkb
        assert actual['maximum_outside_area_m2']==pytest.approx(
            expected['maximum_outside_area_m2'])
        assert actual['evidence_mode']==expected['evidence_mode']


def historical_record(track):
    return dict(shape=Polygon(track['source_footprints_raw'][0]),
        observed_ns=track['observed_ns'], motion='UNKNOWN',
        last_observed_track=dict(track), first_observed_track=dict(track),
        ever_velocity_valid=False, ever_classified_actor=False)


def bare_planner(value, classifier, record):
    planner=DynamicPlanner.__new__(DynamicPlanner)
    planner._raw_traffic_provider=lambda:value
    planner._mapped_traffic_cache=None
    planner._mapped_physical_filter=classifier
    planner.normal_guard=SimpleNamespace(occupancy=SimpleNamespace(
        vehicles=({} if record is None else {('session',9):record})))
    planner.config=SimpleNamespace(observation_padding_m=.1)
    return planner


def test_planning_transaction_reuses_exact_mapped_snapshot_without_second_provider_take():
    planner=DynamicPlanner.__new__(DynamicPlanner)
    pinned=dict(source_stamp_ns=123,tracker_session_id='session')
    planner._planning_transaction_value=pinned
    planner._raw_traffic_provider=lambda:(_ for _ in ()).throw(
        AssertionError('transaction performed a second provider take'))
    planner._last_mapped_filter_timing_ms={}
    assert planner._mapped_traffic_value() is pinned
    assert planner._last_mapped_filter_timing_ms[
        'transaction_snapshot_reused'] is True
    assert planner._last_mapped_filter_timing_ms[
        'transaction_source_ns']==123


def test_mapped_traffic_filter_runs_off_owner_and_closes_only_lateral_permission():
    from concurrent.futures import Future
    classifier,value,_,_=island_fixture()
    source=time.time_ns();value=dict(value,source_stamp_ns=source,
        observation_scene=dict(value['observation_scene'],source_ns=source))
    value['tracks'][0].update(motion='MOVING',velocity_valid=True,
        usable=True)
    submitted=[];future=Future()
    class Executor:
        def submit(self,function,*args):
            submitted.append((function,args));return future
    planner=bare_planner(value,classifier,None)
    planner._proposal_executor=Executor()
    planner._mapped_filter_future=None
    planner._mapped_filter_future_key=None
    planner._mapped_filter_future_historical=False
    planner._mapped_filter_completed=None
    planner.dynamic=None;planner.state='NORMAL'
    planner._mapped_force_key=(value['tracker_session_id'],source)

    pending=planner._mapped_traffic_value()
    assert pending['ready'] is False
    assert pending['reason']=='D_MAPPED_TRAFFIC_FILTER_PENDING'
    assert submitted and getattr(classifier,'timing_ms',{})=={}
    filtered=classifier.filter_snapshot(value)
    future.set_result((filtered,dict(classifier.timing_ms)))
    planner._mapped_force_key=(value['tracker_session_id'],source)

    completed=planner._mapped_traffic_value()
    assert completed==filtered
    assert planner._last_mapped_filter_timing_ms['async_worker'] is True
    assert planner._last_mapped_filter_timing_ms[
        'raw_collision_geometry_preserved'] is True


def test_async_mapped_result_cannot_cross_session_age_or_missing_history_proof():
    from concurrent.futures import Future
    classifier,value,_,_=island_fixture()
    source=time.time_ns();value=dict(value,source_stamp_ns=source,
        observation_scene=dict(value['observation_scene'],source_ns=source))
    value['tracks'][0].update(motion='MOVING',velocity_valid=True,
        usable=True)
    planner=bare_planner(value,classifier,None)
    planner._proposal_executor=SimpleNamespace(
        submit=lambda *args:Future())
    planner._mapped_filter_future=None
    planner._mapped_filter_future_key=None
    planner._mapped_filter_future_historical=False
    planner._mapped_filter_completed=(
        ('other-session',source),value,{},False)
    planner.dynamic=None;planner.state='NORMAL'
    planner._mapped_force_key=(value['tracker_session_id'],source)
    assert planner._mapped_traffic_value()['ready'] is False

    planner._mapped_filter_future=None
    planner._mapped_filter_completed=(
        (value['tracker_session_id'],source-700_000_000),
        dict(value,source_stamp_ns=source-700_000_000),{},True)
    planner._mapped_force_key=(value['tracker_session_id'],source)
    assert planner._mapped_traffic_value()['ready'] is False

    planner._mapped_filter_future=None
    planner.normal_guard.occupancy.vehicles={
        ('session',9):historical_record(value['tracks'][0])}
    planner._mapped_filter_completed=(
        (value['tracker_session_id'],source),value,{},False)
    assert planner._mapped_traffic_value()['ready'] is False


def test_proved_moving_traffic_skips_filter_that_cannot_change_actor_set():
    classifier,value,_,_=island_fixture()
    source=time.time_ns();value=dict(value,source_stamp_ns=source,
        observation_scene=dict(value['observation_scene'],source_ns=source))
    value['tracks'][0].update(motion='MOVING',velocity_valid=True,
        usable=True,missed=False,observed_ns=source,state_source_ns=source)
    calls=[];original=classifier.filter_snapshot
    def counted(*args,**kwargs):
        calls.append(True);return original(*args,**kwargs)
    classifier.filter_snapshot=counted
    planner=bare_planner(value,classifier,None)
    planner._proposal_executor=SimpleNamespace(
        submit=lambda *args:(_ for _ in ()).throw(
            AssertionError('moving-only traffic queued mapped scan')))
    planner.dynamic=None;planner.state='NORMAL'
    planner.body=SimpleNamespace(polygon=lambda *_: (
        (-1.,-1.),(3.,-1.),(3.,1.),(-1.,1.)))
    planner.config=SimpleNamespace(observation_padding_m=.1,
        obstacle_margin_m=.25,reference_clearance_m=.2)

    raw=planner._mapped_traffic_value()
    near=(((8.,2.),(9.,2.),(9.,3.),(8.,3.)),)
    assert planner._prepare_mapped_normal_view(
        ((0.,0.,0.),(20.,0.,0.)),near,raw) is raw
    assert calls==[]
    assert planner._last_mapped_filter_timing_ms['early']==\
        'PROVED_TRAFFIC_NO_MAPPED_CANDIDATE'
    assert planner._last_mapped_filter_timing_ms[
        'raw_collision_geometry_preserved'] is True


def test_traffic_free_sources_classify_only_on_current_corridor_demand():
    classifier,value,_,_=island_fixture()
    source=time.time_ns()
    value=dict(value,tracks=[],source_stamp_ns=source,
        observation_scene=dict(value['observation_scene'],source_ns=source))
    calls=[];original=classifier.filter_snapshot
    def counted(snapshot,*,require_historical_runs=False):
        calls.append(snapshot['source_stamp_ns'])
        return original(snapshot,
            require_historical_runs=require_historical_runs)
    classifier.filter_snapshot=counted
    current=[value]
    planner=bare_planner(value,classifier,None)
    planner._raw_traffic_provider=lambda:current[0]

    first=planner._mapped_traffic_value()
    assert first is value
    current[0]=dict(value,source_stamp_ns=source+100_000_000,
        observation_scene=dict(value['observation_scene'],
            source_ns=source+100_000_000))
    fast=planner._mapped_traffic_value()
    assert fast is current[0]
    assert calls==[]
    assert planner._last_mapped_filter_timing_ms['early']==\
        'RAW_ONLY_NORMAL_ON_DEMAND'
    assert planner._retry_mapped_normal_conflict()
    planner._mapped_traffic_value()
    assert calls==[source+100_000_000]
    assert planner._mapped_fast_path_key is None


def test_off_corridor_historical_unknown_defers_map_maintenance_without_removal():
    classifier,value,_,_=island_fixture()
    source=time.time_ns()
    record=historical_record(value['tracks'][0])
    record['shape']=Polygon(((40.,20.),(41.,20.),(41.,21.),(40.,21.)))
    value=dict(value,tracks=[],source_stamp_ns=source,
        observation_scene=dict(value['observation_scene'],source_ns=source))
    calls=[];original=classifier.filter_snapshot
    def counted(snapshot,*,require_historical_runs=False):
        calls.append(snapshot['source_stamp_ns'])
        return original(snapshot,
            require_historical_runs=require_historical_runs)
    classifier.filter_snapshot=counted
    planner=bare_planner(value,classifier,record)
    planner.body=SimpleNamespace(polygon=lambda *_: (
        (-1.,-1.),(3.,-1.),(3.,1.),(-1.,1.)))
    planner.config=SimpleNamespace(observation_padding_m=.1,
        obstacle_margin_m=.25,reference_clearance_m=.2)
    planner.dynamic=None;planner.state='NORMAL'
    planner.traffic_provider=planner._mapped_traffic_value

    raw=planner._mapped_traffic_value()
    assert raw is value
    assert calls==[]
    assert planner._last_mapped_filter_timing_ms[
        'historical_record_count']==1
    assert planner._prepare_mapped_normal_view(
        ((0.,0.,0.),(20.,0.,0.)),(),raw) is raw
    assert calls==[]


def test_raw_normal_corridor_gate_forces_same_source_mapping_without_granting_space():
    classifier,value,_,_=island_fixture()
    source=time.time_ns()
    value=dict(value,tracks=[],source_stamp_ns=source,
        observation_scene=dict(value['observation_scene'],source_ns=source))
    calls=[];original=classifier.filter_snapshot
    def counted(snapshot,*,require_historical_runs=False):
        calls.append(snapshot['source_stamp_ns'])
        return original(snapshot,
            require_historical_runs=require_historical_runs)
    classifier.filter_snapshot=counted
    planner=bare_planner(value,classifier,None)
    planner.body=SimpleNamespace(polygon=lambda *_: (
        (-1.,-1.),(3.,-1.),(3.,1.),(-1.,1.)))
    planner.config=SimpleNamespace(observation_padding_m=.1,
        obstacle_margin_m=.25,reference_clearance_m=.2)
    planner.dynamic=None;planner.state='NORMAL'
    planner.traffic_provider=planner._mapped_traffic_value
    raw=planner._mapped_traffic_value()
    path=((0.,0.,0.),(20.,0.,0.))
    far=(((8.,20.),(9.,20.),(9.,21.),(8.,21.)),)
    near=(((8.,2.),(9.,2.),(9.,3.),(8.,3.)),)

    assert planner._prepare_mapped_normal_view(path,far,raw) is raw
    assert calls==[]
    mapped=planner._prepare_mapped_normal_view(path,near,raw)
    assert calls==[source]
    assert mapped is not raw
    assert mapped['observation_scene']['points']==raw['observation_scene']['points']


def test_historical_island_proof_skips_only_the_redundant_line_scan():
    classifier,value,_,_=island_fixture()
    record=historical_record(value['tracks'][0])
    value['tracks'][0].update(motion='MOVING',velocity_valid=True,
                              usable=True)
    filtered=classifier.filter_snapshot(value)
    proof=filtered['mapped_physical_infrastructure_nontraffic']
    assert historical_unknowns_resolved_by_current_islands(
        [record],proof,SOURCE,value['observation_scene']['points'],.1)

    planner=bare_planner(value,classifier,record)
    planned=planner._mapped_traffic_value()

    assert planned['tracks']==value['tracks']
    assert classifier.timing_ms['runs_required'] is False
    assert planner._last_mapped_filter_timing_ms[
        'historical_island_resolved'] is True
    assert planner._last_mapped_filter_timing_ms[
        'historical_record_count']==1


def test_line_only_historical_unknown_keeps_original_current_run_proof():
    classifier,value,_,_=fixture()
    record=historical_record(value['tracks'][0])
    value['tracks'][0].update(motion='MOVING',velocity_valid=True,
                              usable=True)
    planner=bare_planner(value,classifier,record)

    planned=planner._mapped_traffic_value()

    proof=planned['mapped_physical_infrastructure_nontraffic']
    assert proof['historical_unknown_runs_requested']
    assert proof['accepted_runs']
    assert classifier.timing_ms['runs_required'] is True
    assert planner._last_mapped_filter_timing_ms[
        'historical_island_resolved'] is False


def test_current_line_scan_is_reused_for_same_source_historical_unknown():
    classifier,value,_,_=fixture()
    record=historical_record(value['tracks'][0])
    original=classifier.filter_snapshot
    expected=original(value,require_historical_runs=True)
    expected_proof=expected['mapped_physical_infrastructure_nontraffic']
    calls=[]

    def counted(snapshot,*,require_historical_runs=False):
        calls.append(require_historical_runs)
        return original(snapshot,
            require_historical_runs=require_historical_runs)

    classifier.filter_snapshot=counted
    planner=bare_planner(value,classifier,record)
    planner._mapped_force_key=(value['tracker_session_id'],
        value['source_stamp_ns'])
    planned=planner._mapped_traffic_value()
    proof=planned['mapped_physical_infrastructure_nontraffic']

    assert calls==[False]
    assert proof['accepted_runs']==expected_proof['accepted_runs']
    assert proof['excluded_tracks']==expected_proof['excluded_tracks']
    assert proof['raw_collision_point_count']==\
        expected_proof['raw_collision_point_count']
    assert proof['mapped_current_raw_footprints']==\
        expected_proof['mapped_current_raw_footprints']
    assert proof['historical_unknown_runs_requested'] is True
    assert planner._last_mapped_filter_timing_ms[
        'historical_runs_reused'] is True


def test_sparse_paired_view_anchors_cover_short_pinned_c3_line():
    classifier, value, _, _, _ = sparse_fixture()
    filtered = classifier.filter_snapshot(value)
    proof = filtered['mapped_physical_infrastructure_nontraffic']
    assert filtered['tracks'] == []
    run = proof['accepted_runs'][0]
    assert run['evidence_mode'] == 'SPARSE_PINNED_LINE_ANCHORS'
    assert run['component_count'] == 6
    assert run['span_m'] >= 3 * 4.93
    assert proof['excluded_tracks'][0]['evidence_mode'] == \
        'SPARSE_PINNED_LINE_ANCHORS'


def test_sparse_support_needs_three_stations_and_six_core_components():
    classifier, value, _, _, _ = sparse_fixture(stations=(0., 16.))
    filtered=classifier.filter_snapshot(value)
    assert filtered is value

    classifier, value, _, pieces, joined = sparse_fixture()
    # Remove one of the paired-view core components while retaining three
    # separated stations and the complete current track support.
    scene_pieces = [piece for piece in pieces if piece is not pieces[-1]]
    value['observation_scene']['points'] = [
        point for piece in (*scene_pieces, joined) for point in piece]
    filtered=classifier.filter_snapshot(value)
    assert filtered is value


def test_only_fresh_exact_current_complete_source_support_is_partitioned():
    for mutation in ('missed', 'observed', 'state', 'not_in_scene'):
        classifier, value, _, pieces = fixture()
        track = value['tracks'][0]
        if mutation == 'missed':
            track['missed'] = True
        elif mutation == 'observed':
            track['observed_ns'] = SOURCE - 1
        elif mutation == 'state':
            track['state_source_ns'] = SOURCE - 1
        else:
            track['source_footprints_raw'] = [footprint(8.1, 11.1)]
        assert classifier.filter_snapshot(value)['tracks'] == value['tracks']

    classifier, value, _, pieces = fixture()
    mixed = footprint(8., 11., .8, 2.8)
    value['tracks'][0]['base_source_footprints_raw'] = [pieces[2]]
    value['tracks'][0]['source_footprints_raw'] = [pieces[2], mixed]
    value['observation_scene']['points'].extend(mixed)
    assert classifier.filter_snapshot(value)['tracks'] == value['tracks']


def test_pinned_non_driving_island_keeps_partition_stable_with_two_raw_views():
    classifier, value, _, _ = island_fixture()
    filtered = classifier.filter_snapshot(value)
    proof = filtered['mapped_physical_infrastructure_nontraffic']
    assert filtered['tracks'] == []
    assert proof['accepted_runs'] == []
    assert proof['accepted_islands'][0]['evidence_mode'] == \
        'PINNED_NEGATIVE_ISLAND_RAW_SUPPORT'
    assert proof['excluded_tracks'][0]['track_id'] == 9
    assert proof['raw_collision_point_count'] == len(
        value['observation_scene']['points'])
    assert len(proof['mapped_current_raw_footprints']) == 2
    assert proof['mapped_current_raw_collision_preserved']
    assert proof['mapped_static_history_union_deduplicated']
    assert filtered['observation_scene'] is value['observation_scene']
    # Island ownership is already the authoritative first decision.  The
    # unrelated pinned-line scan cannot change this result and must not run.
    assert classifier.timing_ms['runs_required'] is False


def test_unresolved_unknown_still_runs_the_unchanged_line_classifier():
    classifier, value, _, _ = island_fixture()
    interior = footprint(.35, .65, 9.5, 11.)
    value['tracks'][0]['source_footprints_raw'] = [interior]
    value['observation_scene']['points'] = [
        point for piece in (interior,) for point in piece]

    filtered = classifier.filter_snapshot(value)

    assert filtered['tracks'] == value['tracks']
    assert classifier.timing_ms['runs_required'] is True


def test_island_support_uses_existing_quarter_metre_obstacle_margin_only():
    classifier, value, _, pieces = island_fixture()
    registered = footprint(-.24, .05, 10., 10.4)
    value['tracks'][0]['source_footprints_raw'] = [registered, pieces[1]]
    value['observation_scene']['points'] = [
        point for piece in (registered, pieces[1]) for point in piece]
    assert classifier.filter_snapshot(value)['tracks'] == []

    classifier, value, _, pieces = island_fixture()
    outside = footprint(-.27, -.05, 10., 10.4)
    value['tracks'][0]['source_footprints_raw'] = [outside, pieces[1]]
    value['observation_scene']['points'] = [
        point for piece in (outside, pieces[1]) for point in piece]
    assert classifier.filter_snapshot(value)['tracks'] == value['tracks']


def test_island_support_accepts_top_cap_centroid_only_inside_same_margin():
    classifier, value, _, _ = island_fixture()
    cap_a = footprint(.1, .4, 30.05, 30.15)
    cap_b = footprint(.55, .85, 30.12, 30.20)
    value['tracks'][0]['source_footprints_raw'] = [cap_a, cap_b]
    value['observation_scene']['points'] = [
        point for piece in (cap_a, cap_b) for point in piece]
    filtered = classifier.filter_snapshot(value)
    proof = filtered['mapped_physical_infrastructure_nontraffic']
    assert filtered['tracks'] == []
    assert len(proof['mapped_current_raw_footprints']) == 2
    assert proof['mapped_current_raw_collision_preserved']

    classifier, value, _, _ = island_fixture()
    outside = footprint(.1, .4, 30.26, 30.31)
    cap_b = footprint(.55, .85, 30.12, 30.20)
    value['tracks'][0]['source_footprints_raw'] = [outside, cap_b]
    value['observation_scene']['points'] = [
        point for piece in (outside, cap_b) for point in piece]
    assert classifier.filter_snapshot(value)['tracks'] == value['tracks']


def test_island_raw_history_dedup_proof_does_not_require_or_remove_a_track():
    classifier, value, _, _ = island_fixture()
    value['tracks'] = []
    filtered = classifier.filter_snapshot(value)
    assert filtered['tracks'] == []
    assert filtered['mapped_physical_infrastructure_nontraffic'][
        'excluded_tracks'] == []
    assert len(filtered['mapped_physical_infrastructure_nontraffic'][
        'mapped_current_raw_footprints']) == 2

    classifier, value, _, _ = island_fixture()
    value['tracks'][0].update(motion='MOVING', velocity_valid=True,
                              usable=True)
    filtered = classifier.filter_snapshot(value)
    assert filtered['tracks'] == value['tracks']
    assert len(filtered['mapped_physical_infrastructure_nontraffic'][
        'mapped_current_raw_footprints']) == 2


def test_island_support_never_accepts_single_view_lane_side_or_unpinned_ids():
    classifier, value, _, pieces = island_fixture()
    value['tracks'][0]['source_footprints_raw'] = [pieces[0]]
    filtered = classifier.filter_snapshot(value)
    assert filtered['tracks'] == value['tracks']
    assert filtered['mapped_physical_infrastructure_nontraffic'][
        'excluded_tracks'] == []

    # Once the same immutable island has current two-view proof, a temporary
    # one-view frame may keep only that exact current raw support.  It cannot
    # establish the proof by itself.
    classifier, value, _, pieces = island_fixture()
    assert classifier.filter_snapshot(value)['tracks'] == []
    value['tracks'][0]['source_footprints_raw'] = [pieces[0]]
    value['observation_scene']['points'] = list(pieces[0])
    continued = classifier.filter_snapshot(value)
    assert continued['tracks'] == []
    assert continued['mapped_physical_infrastructure_nontraffic'][
        'excluded_tracks'][0]['evidence_mode'] == \
        'PREVIOUSLY_PROVED_ISLAND_CURRENT_RAW_SUPPORT'

    classifier, value, _, pieces = island_fixture()
    outside = footprint(1.3, 1.6, 9.5, 11.)
    value['tracks'][0]['source_footprints_raw'] = [pieces[0], outside]
    value['observation_scene']['points'] = [
        point for piece in (pieces[0], outside) for point in piece]
    filtered = classifier.filter_snapshot(value)
    assert filtered['tracks'] == value['tracks']
    assert len(filtered['mapped_physical_infrastructure_nontraffic'][
        'mapped_current_raw_footprints']) == 1

    classifier, value, _, _ = island_fixture()
    source_ids, island = (
        classifier.network.road_corridor._surveyed_negative_islands[0])
    classifier.network.road_corridor._surveyed_negative_islands = (
        (source_ids + ('NOT_PINNED',), island),)
    filtered=classifier.filter_snapshot(value)
    assert filtered is value


def test_single_raw_return_must_bridge_opposing_pinned_island_boundaries():
    classifier, value, boundaries, _ = island_fixture()
    # This one coherent raw return spans the one-metre closed C3 island.  It
    # is within the existing quarter-metre registration margin of both
    # separated side sources, not merely a single lane-side face.
    bridge = footprint(.05, .95, 10., 10.6)
    value['tracks'][0]['source_footprints_raw'] = [bridge]
    value['observation_scene']['points'] = list(bridge)
    filtered = classifier.filter_snapshot(value)
    proof = filtered['mapped_physical_infrastructure_nontraffic']
    assert filtered['tracks'] == []
    assert proof['excluded_tracks'][0]['evidence_mode'] == \
        'PINNED_NEGATIVE_ISLAND_OPPOSING_BOUNDARIES'
    assert proof['raw_collision_point_count'] == len(bridge)
    assert proof['mapped_current_raw_collision_preserved']
    assert boundaries.swept_reason(
        ((-.1, 10.), (1.1, 10.), (1.1, 10.5), (-.1, 10.5))) == \
        'PHYSICAL_BOUNDARY_COLLISION:I1'

    # A corner return can touch a cap and one side, but their local closest
    # stations coincide.  It is not evidence for two opposing boundaries.
    classifier, value, _, _ = island_fixture()
    corner = footprint(-.1, .1, 29.9, 30.1)
    value['tracks'][0]['source_footprints_raw'] = [corner]
    value['observation_scene']['points'] = list(corner)
    assert classifier.filter_snapshot(value)['tracks'] == value['tracks']


def test_dense_static_query_index_keeps_original_exact_collision_set():
    pieces=[]
    for row in range(18):
        for column in range(20):
            x=12.+.04*column;y=2.+.04*row
            pieces.append(footprint(x,x+1.,y,y+.6))
    value=dict(ready=True,source_stamp_ns=SOURCE,
        tracker_session_id='session',tracks=[],
        observation_scene=dict(source_ns=SOURCE,
            points=[point for piece in pieces for point in piece]))
    memory=SceneMemory(lambda:value,cached_observation_properties=True)
    index=PolylineIndex([(0.,0.,0.),(100.,0.,0.)])

    memory.update(pieces,index,0.,1.12,.1,pose=(0.,0.,0.),
        stamp=SOURCE,now=1.)

    assert memory.timing_ms['static_index_union'] is False
    assert memory.timing_ms['static_index_input_solids']==360
    assert memory.timing_ms['static_index_solids']==360
    original=unary_union(list(memory.geometry.geoms))
    indexed=unary_union(memory.tree._geoms)
    assert indexed.equals(original)


def test_scene_memory_retires_only_synthetic_vehicle_and_preserves_raw_static():
    classifier, value, boundaries, pieces = fixture()
    filtered = classifier.filter_snapshot(value)
    memory = SceneMemory(lambda: filtered)
    memory.vehicles[('session', 7)] = dict(
        shape=Polygon(footprint(8., 13., -1., 1.)),
        observed_ns=SOURCE - 1, motion='UNKNOWN',
        last_observed_track=value['tracks'][0],
        first_observed_track=value['tracks'][0],
        ever_velocity_valid=False, ever_classified_actor=False)
    raw = pieces[2]
    memory.update([raw], PolylineIndex([(0., 0.), (60., 0.)]),
        8., 1.12, .1, pose=(8., -5., 0.), stamp=SOURCE, now=1.)
    assert ('session', 7) in memory.vehicles
    assert memory.vehicles[('session', 7)][
        'mapped_physical_infrastructure_raw_only']
    assert memory.vehicles[('session', 7)]['shape'].bounds[2] < 12.
    assert memory.debug['mapped_physical_infrastructure_retired_vehicle_ids'] == [7]
    assert memory.debug['mapped_physical_infrastructure_raw_preserved']
    assert memory.debug['current_raw_solids'] == 1
    assert not memory.geometry.is_empty
    # The physical map gate was neither edited nor bypassed.
    assert boundaries.swept_reason(
        ((9., -.2), (10., -.2), (10., .2), (9., .2))) == \
        'PHYSICAL_BOUNDARY_COLLISION:C3_LOW_PHYSICAL'


def test_scene_memory_never_downgrades_actor_history_or_unproved_records():
    classifier, value, _, pieces = fixture()
    filtered = classifier.filter_snapshot(value)
    memory = SceneMemory(lambda: filtered)
    base = dict(shape=Polygon(footprint(8., 13., -1., 1.)),
        observed_ns=SOURCE - 1, motion='UNKNOWN',
        last_observed_track=dict(value['tracks'][0]),
        first_observed_track=dict(value['tracks'][0]),
        ever_velocity_valid=False, ever_classified_actor=False)
    memory.vehicles[('session', 1)] = dict(base)
    memory.vehicles[('session', 2)] = dict(
        base, motion='MOVING', ever_classified_actor=True)
    memory.vehicles[('session', 3)] = dict(
        base, ever_velocity_valid=True)
    outside_track = dict(value['tracks'][0],
        source_footprints_raw=[footprint(8., 11., 1.5, 1.7)])
    memory.vehicles[('session', 4)] = dict(
        base, last_observed_track=outside_track,
        first_observed_track=outside_track)
    legacy = dict(base)
    legacy.pop('ever_velocity_valid')
    legacy.pop('ever_classified_actor')
    memory.vehicles[('session', 5)] = legacy
    original_bounds = {name: record['shape'].bounds
                       for name, record in memory.vehicles.items()}
    memory.update([pieces[2]], PolylineIndex([(0., 0.), (60., 0.)]),
        8., 1.12, .1, pose=(8., -5., 0.), stamp=SOURCE, now=1.)
    assert memory.vehicles[('session', 1)]['shape'].bounds[2] < 12.
    for identifier in (2, 3, 4, 5):
        assert memory.vehicles[('session', identifier)]['shape'].bounds == \
            original_bounds[('session', identifier)]


def test_scene_memory_island_proof_downgrades_projection_but_keeps_raw():
    classifier, value, _, pieces = island_fixture()
    outside = footprint(5., 5.5, 10., 10.5)
    value['observation_scene']['points'].extend(outside)
    filtered = classifier.filter_snapshot(value)
    memory = SceneMemory(lambda: filtered)
    track = dict(value['tracks'][0], source_footprints_raw=[pieces[0]])
    memory.vehicles[('session', 9)] = dict(
        shape=Polygon(footprint(-2., 3., 8., 12.)),
        observed_ns=SOURCE - 1, motion='UNKNOWN',
        last_observed_track=track, first_observed_track=track,
        ever_velocity_valid=False, ever_classified_actor=False)
    memory.static.tracks = [
        dict(shape=Polygon(footprint(-.1,.1,10.,10.4))),
        # A non-island track must still execute the ordinary path-index
        # retirement/matching logic after the mapped track is removed.
        dict(shape=Polygon(outside),count=1,seen_sequence=0,
             confirmed=False,last_seen=0.,clear_frames=0)]
    memory.update([pieces[0], outside],
        PolylineIndex([(0., 0.), (0., 30.)]),
        10., 1.12, .1, pose=(-5., 10., 0.), stamp=SOURCE, now=1.)
    record = memory.vehicles[('session', 9)]
    assert record['mapped_physical_infrastructure_raw_only']
    assert record['shape'].area < 2.
    assert not memory.geometry.is_empty
    assert len(memory.static.tracks) == 1
    assert memory.static.tracks[0]['shape'].centroid.x > 4.
    assert memory.debug['mapped_current_raw_solids'] == 2
    assert memory.debug['mapped_current_raw_collision_preserved']
    assert memory.debug['mapped_static_history_union_deduplicated']
    assert memory.debug['mapped_static_history_retired'] == 1


def test_unconditioned_moving_c3_faces_never_expand_on_short_miss():
    classifier, value, _, pieces = island_fixture()
    moving = dict(value['tracks'][0], motion='MOVING',
        velocity_valid=True, usable=True, missed=False, frames=8,
        road_motion_conditioned=False, heading_rad=0.,
        center_xy=(.2, 10.2), velocity_xy_mps=(-8., -5.),
        covariance=[[9., 0., 0., 0.], [0., 9., 0., 0.],
                    [0., 0., 9., 0.], [0., 0., 0., 9.]],
        vehicle_length_model_m=4.93, vehicle_width_model_m=2.12)
    current = {'snapshot': classifier.filter_snapshot(
        dict(value, tracks=[moving]))}
    memory = SceneMemory(lambda: current['snapshot'])
    path = PolylineIndex([(0., 0.), (0., 30.)])

    memory.update(pieces, path, 10., 1.12, .1,
        pose=(-5., 10., 0.), stamp=SOURCE, now=1.)
    record = memory.vehicles[('session', 9)]
    assert record['mapped_physical_infrastructure_raw_only']
    assert record['ever_road_motion_conditioned'] is False
    assert record['shape'].bounds[2] - record['shape'].bounds[0] < 1.
    assert record['shape'].bounds[3] - record['shape'].bounds[1] < 2.

    missed_source = SOURCE + 100_000_000
    missed = dict(moving, missed=True, state_source_ns=missed_source,
        age_s=.1)
    current['snapshot'] = dict(value, source_stamp_ns=missed_source,
        tracks=[missed], observation_scene=dict(
            source_ns=missed_source, points=[]))
    memory.update([], path, 10., 1.12, .1,
        pose=(-5., 10., 0.), stamp=missed_source,
        now=missed_source / 1e9)

    record = memory.vehicles[('session', 9)]
    assert record['mapped_physical_infrastructure_raw_only']
    assert record['shape'].bounds[2] - record['shape'].bounds[0] < 1.
    assert record['shape'].bounds[3] - record['shape'].bounds[1] < 2.
    assert record['shape'].covers(Polygon(pieces[0]))
    assert record['shape'].covers(Polygon(pieces[1]))


def test_ever_road_conditioned_vehicle_cannot_use_c3_raw_reduction():
    classifier, value, _, pieces = island_fixture()
    moving = dict(value['tracks'][0], motion='MOVING',
        velocity_valid=True, usable=True, missed=False, frames=8,
        road_motion_conditioned=True, heading_rad=0.,
        center_xy=(.2, 10.2), velocity_xy_mps=(4., 0.),
        covariance=[[.1, 0., 0., 0.], [0., .1, 0., 0.],
                    [0., 0., .1, 0.], [0., 0., 0., .1]],
        vehicle_length_model_m=4.93, vehicle_width_model_m=2.12)
    current = {'snapshot': classifier.filter_snapshot(
        dict(value, tracks=[moving]))}
    memory = SceneMemory(lambda: current['snapshot'])
    path = PolylineIndex([(0., 0.), (0., 30.)])
    memory.update(pieces, path, 10., 1.12, .1,
        pose=(-5., 10., 0.), stamp=SOURCE, now=1.)
    record = memory.vehicles[('session', 9)]
    assert record['ever_road_motion_conditioned'] is True
    assert not record.get('mapped_physical_infrastructure_raw_only', False)

    # A later unconditioned frame cannot erase prior road-motion evidence.
    next_source = SOURCE + 100_000_000
    current_track = dict(moving, road_motion_conditioned=False,
        observed_ns=next_source, state_source_ns=next_source)
    next_value = dict(value, source_stamp_ns=next_source,
        tracks=[current_track], observation_scene=dict(
            source_ns=next_source,
            points=[point for piece in pieces for point in piece]))
    current['snapshot'] = classifier.filter_snapshot(next_value)
    memory.update(pieces, path, 10., 1.12, .1,
        pose=(-5., 10., 0.), stamp=next_source,
        now=next_source / 1e9)
    record = memory.vehicles[('session', 9)]
    assert record['ever_road_motion_conditioned'] is True
    assert not record.get('mapped_physical_infrastructure_raw_only', False)


def test_scene_memory_splits_long_island_history_from_outside_residual():
    classifier, value, _, pieces = island_fixture()
    filtered = classifier.filter_snapshot(value)
    memory = SceneMemory(lambda: filtered)
    # Twelve metres is longer than two Sonata bodies but shorter than the
    # filter's three-body sparse-line threshold.  This is the live failure
    # class: a confirmed island history can reach Ego before accumulating a
    # full three-body span.
    island_history = Polygon([
        (-.1, 2.), (.2, 2.), (.2, 14.), (-.1, 14.)])
    outside_residual = Polygon([
        (.1, 9.), (2., 9.), (2., 11.), (.1, 11.)])
    memory.static.tracks = [dict(
        shape=island_history.union(outside_residual), count=5,
        seen_sequence=0, confirmed=True, last_seen=0., clear_frames=0)]

    memory.update(pieces,
        PolylineIndex([(0., 0.), (0., 30.)]),
        10., 1.12, .1, pose=(-5., 10., 0.), stamp=SOURCE, now=1.)

    assert len(memory.static.tracks) == 1
    residual = memory.static.tracks[0]
    assert residual['shape'].bounds[0] >= 1.25 - 1e-9
    assert residual['shape'].bounds[2] == 2.
    assert residual['confirmed'] is False
    assert residual['clear_frames'] == 1
    assert memory.debug['mapped_static_history_pruned'] == 1
    assert memory.debug['mapped_static_history_retired'] == 0
    assert memory.debug['mapped_current_raw_collision_preserved']


def test_scene_memory_never_splits_compact_island_adjacent_obstacle():
    classifier, value, _, pieces = island_fixture()
    filtered = classifier.filter_snapshot(value)
    memory = SceneMemory(lambda: filtered)
    compact_core = Polygon([
        (-.1, 9.), (.2, 9.), (.2, 11.), (-.1, 11.)])
    outside = Polygon([
        (.1, 9.), (2., 9.), (2., 11.), (.1, 11.)])
    shape = compact_core.union(outside)
    memory.static.tracks = [dict(
        shape=shape, count=5, seen_sequence=0, confirmed=True,
        last_seen=0., clear_frames=0)]

    memory.update(pieces,
        PolylineIndex([(0., 0.), (0., 30.)]),
        10., 1.12, .1, pose=(-5., 10., 0.), stamp=SOURCE, now=1.)

    assert len(memory.static.tracks) == 1
    assert memory.static.tracks[0]['shape'].equals(shape)
    assert memory.static.tracks[0]['confirmed'] is True
    assert memory.debug['mapped_static_history_pruned'] == 0


def test_scene_memory_top_cap_support_downgrades_only_synthetic_projection():
    classifier, value, _, _ = island_fixture()
    cap_a = footprint(.1, .4, 30.05, 30.15)
    cap_b = footprint(.55, .85, 30.12, 30.20)
    value['tracks'][0]['source_footprints_raw'] = [cap_a, cap_b]
    value['observation_scene']['points'] = [
        point for piece in (cap_a, cap_b) for point in piece]
    filtered = classifier.filter_snapshot(value)
    memory = SceneMemory(lambda: filtered)
    track = dict(value['tracks'][0])
    memory.vehicles[('session', 9)] = dict(
        shape=Polygon(footprint(-2., 3., 28., 32.)),
        observed_ns=SOURCE - 1, motion='UNKNOWN',
        last_observed_track=track, first_observed_track=track,
        ever_velocity_valid=False, ever_classified_actor=False)
    memory.update([cap_a, cap_b],
        PolylineIndex([(0., 0.), (0., 30.)]),
        30., 1.12, .1, pose=(-5., 30., 0.), stamp=SOURCE, now=1.)
    record = memory.vehicles[('session', 9)]
    assert record['mapped_physical_infrastructure_raw_only']
    assert record['shape'].bounds[1] >= 29.9
    assert record['shape'].bounds[3] <= 30.3
    assert memory.debug['mapped_current_raw_solids'] == 2
    assert memory.debug['mapped_current_raw_collision_preserved']


def missed_island_snapshot(classifier, value, pieces, *, source=SOURCE,
                           observed_ns=None):
    observed=source if observed_ns is None else observed_ns
    track = dict(value['tracks'][0], missed=True, observed_ns=observed,
        state_source_ns=source, age_s=(source-observed)/1e9,
        heading_rad=0., center_xy=(.3, 10.25),
        velocity_xy_mps=(0., 0.),
        covariance=[[.01, 0., 0., 0.], [0., .01, 0., 0.],
                    [0., 0., .01, 0.], [0., 0., 0., .01]],
        vehicle_length_model_m=4.93, vehicle_width_model_m=2.12,
        road_motion_conditioned=False)
    snapshot = dict(value, source_stamp_ns=source, tracks=[track],
        observation_scene=dict(source_ns=source,
            points=[point for piece in pieces for point in piece]))
    return classifier.filter_snapshot(snapshot), track


def update_missed_island(memory, pieces, *, source=SOURCE):
    return memory.update(pieces,
        PolylineIndex([(0., 0.), (0., 30.)]),
        10., 1.12, .1, pose=(-5., 10., 0.),
        stamp=source, now=source / 1e9)


def test_new_missed_unknown_needs_two_current_or_recent_multiview_island_pieces():
    classifier, value, _, pieces = island_fixture()
    snapshot, _ = missed_island_snapshot(classifier, value, pieces)
    memory = SceneMemory(lambda: snapshot)
    update_missed_island(memory, pieces)
    record = memory.vehicles[('session', 9)]
    assert record['mapped_physical_infrastructure_raw_only']
    assert record['shape'].area < 2.
    assert memory.debug['mapped_physical_infrastructure_retired_vehicle_ids'] == [9]

    classifier, value, _, pieces = island_fixture()
    value['tracks'][0]['source_footprints_raw'] = [pieces[0]]
    snapshot, _ = missed_island_snapshot(classifier, value, pieces[:1])
    memory = SceneMemory(lambda: snapshot)
    update_missed_island(memory, pieces[:1])
    record = memory.vehicles[('session', 9)]
    assert 'mapped_physical_infrastructure_raw_only' not in record
    assert record['unclassified_raw_collision_only'] is True
    assert record['shape'].area < 2.


def test_recent_missed_multiview_island_raw_bridges_one_current_piece():
    classifier,value,_,pieces=island_fixture()
    opposing=footprint(.9,1.1,9.7,10.3)
    value['tracks'][0]['source_footprints_raw']=[pieces[0],opposing]
    next_source=SOURCE+100_000_000
    snapshot,track=missed_island_snapshot(classifier,value,pieces[:1],
        source=next_source,observed_ns=SOURCE)
    # The missed row preserves both exact pieces from its recent measured
    # source even though only one island return is visible in this source.
    assert len(track['source_footprints_raw']) == 2
    memory=SceneMemory(lambda:snapshot)
    update_missed_island(memory,pieces[:1],source=next_source)
    record=memory.vehicles[('session',9)]
    assert record['mapped_physical_infrastructure_raw_only']
    assert record['shape'].area < 2.

    stale=dict(track,age_s=1.21)
    stale_snapshot=dict(snapshot,tracks=[stale])
    stale_memory=SceneMemory(lambda:stale_snapshot)
    update_missed_island(stale_memory,pieces[:1],source=next_source)
    assert ('session',9) not in stale_memory.vehicles
    assert not stale_memory.geometry.is_empty

    compact_classifier,compact_value,_,compact_pieces=island_fixture()
    compact_snapshot,_=missed_island_snapshot(compact_classifier,
        compact_value,compact_pieces[:1],source=next_source,
        observed_ns=SOURCE)
    compact_memory=SceneMemory(lambda:compact_snapshot)
    update_missed_island(compact_memory,compact_pieces[:1],
        source=next_source)
    assert compact_memory.vehicles[('session',9)][
        'mapped_physical_infrastructure_raw_only']

    long_classifier,long_value,_,long_pieces=island_fixture()
    long_value['tracks'][0]['source_footprints_raw']=[
        footprint(-.1,.1,5.,8.),footprint(-.1,.1,8.,11.)]
    long_snapshot,_=missed_island_snapshot(long_classifier,long_value,
        long_pieces[:1],source=next_source,observed_ns=SOURCE)
    long_memory=SceneMemory(lambda:long_snapshot)
    update_missed_island(long_memory,long_pieces[:1],source=next_source)
    assert 'mapped_physical_infrastructure_raw_only' not in \
        long_memory.vehicles[('session',9)]


def test_recent_missed_multiview_raw_uses_only_previously_proved_island():
    classifier,value,_,pieces=island_fixture()
    opposing=footprint(.9,1.1,9.7,10.3)
    proved_pieces=[pieces[0],opposing]
    value['tracks'][0]['source_footprints_raw']=proved_pieces
    value['observation_scene']['points']=[
        point for piece in proved_pieces for point in piece]
    current={'snapshot':classifier.filter_snapshot(value)}
    memory=SceneMemory(lambda:current['snapshot'])
    update_missed_island(memory,proved_pieces)
    assert memory.debug['proved_pinned_island_count'] >= 1

    next_source=SOURCE+100_000_000
    missed=dict(value['tracks'][0],missed=True,usable=False,
        observed_ns=SOURCE,state_source_ns=next_source,age_s=.1,
        heading_rad=0.,center_xy=(.3,10.25),velocity_xy_mps=(0.,0.),
        covariance=[[10_000.,0.,0.,0.],[0.,10_000.,0.,0.],
                    [0.,0.,1.,0.],[0.,0.,0.,1.]],
        vehicle_length_model_m=4.93,vehicle_width_model_m=2.12,
        road_motion_conditioned=False)
    # No current island return and no current map proof: only the island that
    # this SceneMemory instance proved in the preceding coherent source is
    # eligible for the bounded recent bridge.
    current['snapshot']=dict(value,source_stamp_ns=next_source,tracks=[missed],
        observation_scene=dict(source_ns=next_source,points=[]))
    update_missed_island(memory,[],source=next_source)
    record=memory.vehicles[('session',9)]
    assert record['mapped_physical_infrastructure_raw_only']
    assert record['shape'].area < 2.

    cold=SceneMemory(lambda:current['snapshot'])
    update_missed_island(cold,[],source=next_source)
    assert 'mapped_physical_infrastructure_raw_only' not in \
        cold.vehicles[('session',9)]


def test_current_island_proof_keeps_two_compact_interior_missed_views():
    classifier,value,_,_=island_fixture()
    # Match A102 opt52: the missed UNKNOWN retains two compact views inside
    # one pinned island while this coherent source sees only one exact
    # boundary return.  The current return proves the island; the recent pair
    # supplies the raw collision shape that replaces only the synthetic
    # passenger covariance.
    interior_a=footprint(.30,.42,10.05,10.40)
    interior_b=footprint(.50,.64,10.48,10.82)
    current_bridge=footprint(.05,.95,10.25,10.55)
    value['tracks'][0]['source_footprints_raw']=[interior_a,interior_b]
    source=SOURCE+600_000_000
    missed=dict(value['tracks'][0],missed=True,usable=False,
        observed_ns=SOURCE,state_source_ns=source,age_s=.6,
        heading_rad=0.,center_xy=(.3,10.25),velocity_xy_mps=(0.,0.),
        covariance=[[.01,0.,0.,0.],[0.,.01,0.,0.],
                    [0.,0.,.01,0.],[0.,0.,0.,.01]],
        vehicle_length_model_m=4.93,vehicle_width_model_m=2.12,
        road_motion_conditioned=False)
    proof_track=dict(value['tracks'][0],id=10,missed=False,usable=False,
        observed_ns=source,state_source_ns=source,
        source_footprints_raw=[current_bridge])
    current=dict(value,source_stamp_ns=source,
        tracks=[missed,proof_track],observation_scene=dict(source_ns=source,
            points=list(current_bridge)))
    snapshot=classifier.filter_snapshot(current)
    assert [track['id'] for track in snapshot['tracks']]==[9]
    proof=snapshot['mapped_physical_infrastructure_nontraffic']
    assert proof['excluded_tracks'][0]['track_id']==10
    assert proof['excluded_tracks'][0]['evidence_mode']== \
        'PINNED_NEGATIVE_ISLAND_OPPOSING_BOUNDARIES'
    memory=SceneMemory(lambda:snapshot)

    update_missed_island(memory,[current_bridge],source=source)

    record=memory.vehicles[('session',9)]
    assert record['mapped_physical_infrastructure_raw_only']
    assert record['shape'].bounds[0]>=.20-1e-9
    assert record['shape'].bounds[2]<=.74+1e-9
    assert record['shape'].bounds[1]>=9.95-1e-9
    assert record['shape'].bounds[3]<=10.92+1e-9
    assert memory.debug['mapped_current_raw_solids']==1
    assert memory.debug['mapped_current_raw_collision_preserved']

    # The exact same recent pair cannot use a map/cache without a current
    # source-bound island return.
    cold_snapshot,_=missed_island_snapshot(
        classifier,value,[],source=SOURCE+700_000_000,
        observed_ns=SOURCE+100_000_000)
    cold=SceneMemory(lambda:cold_snapshot)
    update_missed_island(cold,[],source=SOURCE+700_000_000)
    assert 'mapped_physical_infrastructure_raw_only' not in \
        cold.vehicles[('session',9)]


def test_current_closed_island_proof_keeps_compact_interior_missed_raw():
    classifier,value,_,_=island_fixture()
    # opt40 reproduced a short paired interior return whose tracker covariance
    # projected through Ego after the exact return was already behind.  The
    # raw pair itself remains wholly inside the closed, centerline-free island.
    interior_a=footprint(.32,.42,10.05,10.35)
    interior_b=footprint(.52,.62,10.4,10.7)
    boundary_a=footprint(-.1,.1,10.,10.25)
    boundary_b=footprint(-.1,.1,10.45,10.7)
    value['tracks'][0]['source_footprints_raw']=[interior_a,interior_b]
    snapshot,_=missed_island_snapshot(
        classifier,value,[boundary_a,boundary_b])
    memory=SceneMemory(lambda:snapshot)

    update_missed_island(memory,[boundary_a,boundary_b])

    record=memory.vehicles[('session',9)]
    assert record['mapped_physical_infrastructure_raw_only']
    assert record['shape'].bounds[0]>=.2
    assert record['shape'].bounds[2]<=.72
    assert memory.debug['mapped_current_raw_collision_preserved']

    # One current boundary return is not a coherent closed-island proof.
    classifier,value,_,_=island_fixture()
    value['tracks'][0]['source_footprints_raw']=[interior_a,interior_b]
    snapshot,_=missed_island_snapshot(classifier,value,[boundary_a])
    memory=SceneMemory(lambda:snapshot)
    update_missed_island(memory,[boundary_a])
    record=memory.vehicles[('session',9)]
    assert 'mapped_physical_infrastructure_raw_only' not in record
    assert record['unclassified_raw_collision_only'] is True
    assert record['shape'].area<2.

    # A vehicle-length interior body cannot use the compact-fragment bridge,
    # even with two current exact boundary returns.
    classifier,value,_,_=island_fixture()
    long_a=footprint(.32,.42,8.,10.4)
    long_b=footprint(.52,.62,10.4,13.)
    value['tracks'][0]['source_footprints_raw']=[long_a,long_b]
    snapshot,_=missed_island_snapshot(
        classifier,value,[boundary_a,boundary_b])
    memory=SceneMemory(lambda:snapshot)
    update_missed_island(memory,[boundary_a,boundary_b])
    record=memory.vehicles[('session',9)]
    assert 'mapped_physical_infrastructure_raw_only' not in record
    assert record['unclassified_raw_collision_only'] is True
    assert record['shape'].area<2.


def test_current_closed_island_proof_keeps_single_compact_cap_raw_only():
    classifier,value,_,_=island_fixture()
    # Match opt41: the joined return reaches about .72 m beyond the cap, but
    # its centroid remains within the unchanged .25 m registration support.
    cap=footprint(.1,.75,-.72,.31)
    boundary_a=footprint(-.1,.1,10.,10.25)
    boundary_b=footprint(-.1,.1,10.45,10.7)
    value['tracks'][0]['source_footprints_raw']=[cap]
    snapshot,_=missed_island_snapshot(
        classifier,value,[boundary_a,boundary_b])
    memory=SceneMemory(lambda:snapshot)

    update_missed_island(memory,[boundary_a,boundary_b])

    record=memory.vehicles[('session',9)]
    assert record['mapped_physical_infrastructure_raw_only']
    assert record['shape'].bounds[1]>=-.82
    assert record['shape'].bounds[3]<=.41+1e-9
    assert memory.debug['mapped_current_raw_collision_preserved']

    # The same excess along a side is not a cap fragment.
    classifier,value,_,_=island_fixture()
    side=footprint(-.72,.2,10.,10.75)
    value['tracks'][0]['source_footprints_raw']=[side]
    snapshot,_=missed_island_snapshot(
        classifier,value,[boundary_a,boundary_b])
    memory=SceneMemory(lambda:snapshot)
    update_missed_island(memory,[boundary_a,boundary_b])
    record=memory.vehicles[('session',9)]
    assert 'mapped_physical_infrastructure_raw_only' not in record
    assert record['unclassified_raw_collision_only'] is True
    assert record['shape'].area<2.

    # A cap return cannot use a cached map alone or one current boundary view.
    classifier,value,_,_=island_fixture()
    value['tracks'][0]['source_footprints_raw']=[cap]
    snapshot,_=missed_island_snapshot(classifier,value,[boundary_a])
    memory=SceneMemory(lambda:snapshot)
    update_missed_island(memory,[boundary_a])
    record=memory.vehicles[('session',9)]
    assert 'mapped_physical_infrastructure_raw_only' not in record
    assert record['unclassified_raw_collision_only'] is True
    assert record['shape'].area<2.


def test_recent_missed_island_needs_boundary_piece_and_keeps_interior_raw():
    classifier,value,_,_=island_fixture()
    filtered=classifier.filter_snapshot(value)
    from edgenode_dynamic_overtake.scene_memory import \
        _mapped_infrastructure_islands,_recent_missed_pinned_island_raw_shape
    islands=_mapped_infrastructure_islands(
        filtered['mapped_physical_infrastructure_nontraffic'],SOURCE,
        require_excluded=False)
    assert islands

    boundary_a=footprint(-.1,.1,10.,10.2)
    boundary_b=footprint(-.1,.1,10.3,10.5)
    interior=footprint(.45,.55,10.15,10.35)
    record=dict(recent_missed_pinned_island_raw=True,
        last_observed_track=dict(source_footprints_raw=[
            boundary_a,boundary_b,interior]))
    shape=_recent_missed_pinned_island_raw_shape(record,islands,.1)
    assert shape is not None
    assert shape.covers(Polygon(interior))

    # One exact boundary return binds other compact pieces to the same closed
    # support; all exact raw collision geometry remains present.
    interior_b=footprint(.55,.65,10.35,10.55)
    record['last_observed_track']['source_footprints_raw']=[
        boundary_a,interior,interior_b]
    assert _recent_missed_pinned_island_raw_shape(
        record,islands,.1) is not None

    # Compact objects wholly inside an island but unsupported by its surveyed
    # boundary retain the conservative passenger projection.
    interior_c=footprint(.35,.45,10.05,10.25)
    record['last_observed_track']['source_footprints_raw']=[
        interior_c,interior,interior_b]
    assert _recent_missed_pinned_island_raw_shape(
        record,islands,.1) is None

    # A compact paired return at the closed cap may extend beyond the strict
    # registration support, but only inside the unchanged track-support band
    # and only when both exact pieces still touch the immutable boundary.
    cap_a=footprint(-.05,.1,-.55,.05)
    cap_b=footprint(.1,.95,-.6,.1)
    strict=islands[0]['shape'].buffer(
        islands[0]['support_padding']+1e-9)
    assert not all(strict.covers(Polygon(piece))
                   for piece in (cap_a,cap_b))
    record['last_observed_track']['source_footprints_raw']=[cap_a,cap_b]
    assert _recent_missed_pinned_island_raw_shape(
        record,islands,.1) is not None

    # opt38-scale paired returns cross the cap but one compact piece reaches
    # 0.91 m beyond it.  Only the cap axis may combine the existing 0.7 m
    # track band with the unchanged 0.25 m registration band.
    deep_cap_a=footprint(.0,.15,-.91,.05)
    deep_cap_b=footprint(.2,.95,-.35,.2)
    record['last_observed_track']['source_footprints_raw']=[
        deep_cap_a,deep_cap_b]
    assert _recent_missed_pinned_island_raw_shape(
        record,islands,.1) is not None

    # The identical excess across a long side is not a cap tail.
    deep_side_a=footprint(-.91,.05,10.,10.15)
    deep_side_b=footprint(-.35,.2,10.2,10.95)
    record['last_observed_track']['source_footprints_raw']=[
        deep_side_a,deep_side_b]
    assert _recent_missed_pinned_island_raw_shape(
        record,islands,.1) is None

    # Outside the existing track-support band stays fail-closed.
    outside_a=footprint(-.05,.1,-.85,-.45)
    outside_b=footprint(.1,.95,-.9,-.5)
    record['last_observed_track']['source_footprints_raw']=[
        outside_a,outside_b]
    assert _recent_missed_pinned_island_raw_shape(
        record,islands,.1) is None

    # Multiple boundary returns never excuse a piece outside the immutable
    # island support; exact raw remains collision input in either case.
    outside=footprint(1.2,1.4,10.1,10.3)
    record['last_observed_track']['source_footprints_raw']=[
        boundary_a,boundary_b,outside]
    assert _recent_missed_pinned_island_raw_shape(
        record,islands,.1) is None


def test_missed_unknown_on_current_pinned_line_never_expands_covariance():
    classifier, value, _, pieces = fixture()
    measured = dict(value['tracks'][0], heading_rad=0.,
        center_xy=(9.5, 0.), velocity_xy_mps=(0., 0.),
        covariance=[[34000., 0., 0., 0.], [0., 34000., 0., 0.],
                    [0., 0., 1., 0.], [0., 0., 0., 1.]],
        vehicle_length_model_m=4.93, vehicle_width_model_m=2.12,
        road_motion_conditioned=False)
    missed = dict(measured, missed=True, observed_ns=SOURCE - 100_000_000,
        state_source_ns=SOURCE, age_s=.2)
    snapshot = dict(value, tracks=[missed])
    filtered = classifier.filter_snapshot(
        snapshot, require_historical_runs=True)
    assert filtered['mapped_physical_infrastructure_nontraffic'][
        'accepted_runs']
    memory = SceneMemory(lambda: filtered)
    memory.vehicles[('session', 7)] = dict(
        shape=Polygon(footprint(8., 11., -.2, .2)),
        observed_ns=SOURCE - 100_000_000, motion='UNKNOWN',
        last_observed_track=measured, first_observed_track=measured,
        ever_velocity_valid=False, ever_classified_actor=False)

    memory.update([pieces[2]], PolylineIndex([(0., 0.), (60., 0.)]),
        8., 1.12, .1, pose=(8., -5., 0.), stamp=SOURCE, now=1.)

    record = memory.vehicles[('session', 7)]
    assert record['mapped_physical_infrastructure_raw_only']
    assert record['shape'].bounds[2] - record['shape'].bounds[0] < 4.
    assert record['shape'].bounds[3] - record['shape'].bounds[1] < 1.
    assert memory.debug[
        'mapped_physical_infrastructure_retired_vehicle_ids'] == [7]


def test_line_raw_only_proof_survives_matching_fresh_row_and_next_miss():
    classifier, value, _, pieces = fixture()
    measured = dict(value['tracks'][0], heading_rad=0.,
        center_xy=(9.5, 0.), velocity_xy_mps=(0., 0.),
        covariance=[[34000., 0., 0., 0.], [0., 34000., 0., 0.],
                    [0., 0., 1., 0.], [0., 0., 0., 1.]],
        vehicle_length_model_m=4.93, vehicle_width_model_m=2.12,
        road_motion_conditioned=False)
    first_missed = dict(measured, missed=True,
        observed_ns=SOURCE - 100_000_000, state_source_ns=SOURCE, age_s=.2)
    current = {'snapshot': classifier.filter_snapshot(
        dict(value, tracks=[first_missed]), require_historical_runs=True)}
    memory = SceneMemory(lambda: current['snapshot'])
    memory.vehicles[('session', 7)] = dict(
        shape=Polygon(footprint(8., 11., -.2, .2)),
        observed_ns=SOURCE - 100_000_000, motion='UNKNOWN',
        last_observed_track=measured, first_observed_track=measured,
        ever_velocity_valid=False, ever_classified_actor=False)
    path=PolylineIndex([(0., 0.), (60., 0.)])
    memory.update([pieces[2]], path, 8., 1.12, .1,
        pose=(8., -5., 0.), stamp=SOURCE, now=1.)
    assert memory.vehicles[('session', 7)][
        'mapped_physical_infrastructure_raw_only']

    fresh_source=SOURCE + 100_000_000
    fresh_piece=footprint(8.05, 10.95, -.04, .06)
    fresh=dict(measured, missed=False, observed_ns=fresh_source,
        state_source_ns=fresh_source, source_footprints_raw=[fresh_piece])
    current['snapshot']=dict(value, source_stamp_ns=fresh_source,
        tracks=[fresh], observation_scene=dict(source_ns=fresh_source,
            points=[point for point in fresh_piece]))
    memory.update([fresh_piece], path, 8., 1.12, .1,
        pose=(8., -5., 0.), stamp=fresh_source,
        now=fresh_source / 1e9)
    assert memory.vehicles[('session', 7)][
        'mapped_physical_infrastructure_raw_only']

    missed_source=fresh_source + 100_000_000
    second_missed=dict(fresh, missed=True, state_source_ns=missed_source,
        age_s=.1)
    current['snapshot']=dict(value, source_stamp_ns=missed_source,
        tracks=[second_missed], observation_scene=dict(
            source_ns=missed_source, points=[]))
    memory.update([], path, 8., 1.12, .1, pose=(8., -5., 0.),
        stamp=missed_source, now=missed_source / 1e9)
    record=memory.vehicles[('session', 7)]
    assert record['mapped_physical_infrastructure_raw_only']
    assert record['shape'].bounds[2] - record['shape'].bounds[0] < 4.
    assert record['shape'].bounds[3] - record['shape'].bounds[1] < 1.
    assert record['shape'].covers(Polygon(fresh_piece))
    assert record['shape'].covers(Polygon(pieces[2]))


def test_line_raw_only_continuity_never_survives_actor_evidence():
    previous_track=dict(id=7, motion='UNKNOWN', velocity_valid=False,
        missed=False, usable=False, observed_ns=SOURCE,
        state_source_ns=SOURCE,
        source_footprints_raw=[footprint(8., 11.)])
    previous=dict(shape=Polygon(footprint(7.9, 11.1, -.15, .15)),
        observed_ns=SOURCE, motion='UNKNOWN',
        first_observed_track=previous_track,
        last_observed_track=previous_track,
        ever_velocity_valid=False, ever_classified_actor=False,
        mapped_physical_infrastructure_raw_only=True,
        mapped_physical_infrastructure_anchor_shape=Polygon(
            footprint(7.9, 11.1, -.15, .15)))
    actor=dict(previous_track, observed_ns=SOURCE + 100_000_000,
        state_source_ns=SOURCE + 100_000_000, velocity_valid=True,
        usable=True)
    from edgenode_dynamic_overtake.scene_memory import \
        _continues_mapped_unknown_raw
    piece_key=tuple(sorted((float(point[0]),float(point[1]))
        for point in actor['source_footprints_raw'][0]))
    assert not _continues_mapped_unknown_raw(
        actor, previous, Polygon(footprint(7.9, 11.1, -.15, .15)),
        SOURCE + 100_000_000, {piece_key})


def test_line_raw_only_continuity_cannot_drift_from_immutable_anchor():
    from edgenode_dynamic_overtake.scene_memory import \
        _continues_mapped_unknown_raw
    first_piece=footprint(8., 11.)
    first=dict(id=7, motion='UNKNOWN', velocity_valid=False,
        missed=False, usable=False, observed_ns=SOURCE,
        state_source_ns=SOURCE, source_footprints_raw=[first_piece])
    anchor=Polygon(footprint(7.9, 11.1, -.15, .15))
    previous=dict(shape=anchor, observed_ns=SOURCE, motion='UNKNOWN',
        first_observed_track=first, last_observed_track=first,
        ever_velocity_valid=False, ever_classified_actor=False,
        mapped_physical_infrastructure_raw_only=True,
        mapped_physical_infrastructure_anchor_shape=anchor)
    close_piece=footprint(8.1, 11.2)
    close_source=SOURCE + 100_000_000
    close=dict(first, observed_ns=close_source,
        state_source_ns=close_source, source_footprints_raw=[close_piece])
    close_key=tuple(sorted((float(point[0]),float(point[1]))
        for point in close_piece))
    assert _continues_mapped_unknown_raw(close,previous,
        Polygon(footprint(8.,11.3,-.15,.15)),close_source,{close_key})

    previous.update(shape=Polygon(footprint(8.,11.3,-.15,.15)),
        observed_ns=close_source,last_observed_track=close)
    drift_piece=footprint(8.3,11.4)
    drift_source=SOURCE + 200_000_000
    drift=dict(close,observed_ns=drift_source,
        state_source_ns=drift_source,source_footprints_raw=[drift_piece])
    drift_key=tuple(sorted((float(point[0]),float(point[1]))
        for point in drift_piece))
    assert not _continues_mapped_unknown_raw(drift,previous,
        Polygon(footprint(8.2,11.5,-.15,.15)),drift_source,{drift_key})
    assert not _continues_mapped_unknown_raw(close,previous,
        Polygon(footprint(8.,11.3,-.15,.15)),close_source,set())


@pytest.mark.parametrize('change', [
    dict(age_s=1.21),
    dict(observed_ns=SOURCE-1),
    dict(state_source_ns=SOURCE+200_000_000),
    dict(usable=True),
    dict(velocity_valid=True),
])
def test_anchored_missed_raw_rejects_stale_or_actor_state(change):
    from edgenode_dynamic_overtake.scene_memory import \
        _anchored_missed_unknown_raw_shape
    piece=footprint(8.,11.)
    measured=dict(id=7,motion='UNKNOWN',velocity_valid=False,
        missed=False,usable=False,observed_ns=SOURCE,
        state_source_ns=SOURCE,source_footprints_raw=[piece])
    anchor=Polygon(footprint(7.9,11.1,-.15,.15))
    previous=dict(shape=anchor,observed_ns=SOURCE,motion='UNKNOWN',
        first_observed_track=measured,last_observed_track=measured,
        ever_velocity_valid=False,ever_classified_actor=False,
        mapped_physical_infrastructure_raw_only=True,
        mapped_physical_infrastructure_anchor_shape=anchor)
    state_source=SOURCE+100_000_000
    missed=dict(measured,missed=True,state_source_ns=state_source,age_s=.1)
    missed.update(change)
    assert _anchored_missed_unknown_raw_shape(
        missed,previous,.1,state_source) is None


def test_anchored_missed_raw_accepts_skipped_fresh_row_only_inside_anchor():
    from edgenode_dynamic_overtake.scene_memory import \
        _anchored_missed_unknown_raw_shape
    first_piece=footprint(8.,11.)
    measured=dict(id=7,motion='UNKNOWN',velocity_valid=False,
        missed=False,usable=False,observed_ns=SOURCE,
        state_source_ns=SOURCE,source_footprints_raw=[first_piece])
    anchor=Polygon(footprint(7.9,11.1,-.15,.15))
    previous=dict(shape=anchor,observed_ns=SOURCE,motion='UNKNOWN',
        first_observed_track=measured,last_observed_track=measured,
        ever_velocity_valid=False,ever_classified_actor=False,
        mapped_physical_infrastructure_raw_only=True,
        mapped_physical_infrastructure_anchor_shape=anchor)

    # The measured row at observed_ns was not consumed by SceneMemory, but
    # the next missed row still carries that exact last-measured raw shape.
    observed=SOURCE+100_000_000
    state_source=SOURCE+200_000_000
    current_piece=footprint(8.05,10.95,-.04,.06)
    missed=dict(measured,missed=True,usable=False,observed_ns=observed,
        state_source_ns=state_source,age_s=.1,
        source_footprints_raw=[current_piece])
    shape=_anchored_missed_unknown_raw_shape(
        missed,previous,.1,state_source)
    assert shape is not None
    assert shape.covers(anchor)
    assert shape.covers(Polygon(current_piece))

    outside=dict(missed,source_footprints_raw=[footprint(12.,13.)])
    assert _anchored_missed_unknown_raw_shape(
        outside,previous,.1,state_source) is None

    stale_observed=dict(missed,observed_ns=SOURCE+1_300_000_000,
        state_source_ns=SOURCE+1_400_000_000,age_s=.1)
    assert _anchored_missed_unknown_raw_shape(
        stale_observed,previous,.1,SOURCE+1_400_000_000) is None


def test_single_island_piece_never_trusts_raw_only_flag_without_anchor():
    classifier, value, _, pieces = island_fixture()
    first, _ = missed_island_snapshot(classifier, value, pieces)
    memory = SceneMemory(lambda: first)
    update_missed_island(memory, pieces)
    record=memory.vehicles[('session',9)]
    assert record.pop('mapped_physical_infrastructure_anchor_shape',None) \
        is not None

    next_source=SOURCE+100_000_000
    value['tracks'][0]['source_footprints_raw']=[pieces[0]]
    second, _ = missed_island_snapshot(classifier,value,pieces[:1],
        source=next_source,observed_ns=SOURCE)
    memory.provider=lambda: second
    update_missed_island(memory,pieces[:1],source=next_source)
    assert 'mapped_physical_infrastructure_raw_only' not in \
        memory.vehicles[('session',9)]


def test_previous_raw_only_proof_allows_one_current_same_island_piece():
    classifier, value, _, pieces = island_fixture()
    current = {}
    first, _ = missed_island_snapshot(classifier, value, pieces)
    current['snapshot'] = first
    memory = SceneMemory(lambda: current['snapshot'])
    update_missed_island(memory, pieces)

    next_source = SOURCE + 100_000_000
    second, _ = missed_island_snapshot(
        classifier, value, pieces[:1], source=next_source,
        observed_ns=SOURCE)
    current['snapshot'] = second
    update_missed_island(memory, pieces[:1], source=next_source)
    record = memory.vehicles[('session', 9)]
    assert record['mapped_physical_infrastructure_raw_only']
    assert record['shape'].area < 2.


def test_missed_island_raw_never_overrides_actor_or_outside_support():
    classifier, value, _, pieces = island_fixture()
    snapshot, track = missed_island_snapshot(classifier, value, pieces)
    track['velocity_valid'] = True
    memory = SceneMemory(lambda: snapshot)
    update_missed_island(memory, pieces)
    assert 'mapped_physical_infrastructure_raw_only' not in \
        memory.vehicles[('session', 9)]

    classifier, value, _, pieces = island_fixture()
    outside = footprint(1.3, 1.6, 9.5, 11.)
    value['tracks'][0]['source_footprints_raw'] = [pieces[0], outside]
    snapshot, _ = missed_island_snapshot(classifier, value, pieces)
    memory = SceneMemory(lambda: snapshot)
    update_missed_island(memory, pieces)
    assert 'mapped_physical_infrastructure_raw_only' not in \
        memory.vehicles[('session', 9)]

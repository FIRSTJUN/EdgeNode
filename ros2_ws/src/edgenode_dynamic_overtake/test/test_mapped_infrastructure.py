from types import SimpleNamespace

from shapely.geometry import LineString, Polygon

from edgenode_dynamic_overtake.mapped_infrastructure import (
    BASIS, MappedPhysicalInfrastructureFilter)
from edgenode_dynamic_overtake.scene_memory import SceneMemory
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
    assert classifier.filter_snapshot(value) is value

    classifier, value, _, pieces, joined = sparse_fixture()
    # Remove one of the paired-view core components while retaining three
    # separated stations and the complete current track support.
    scene_pieces = [piece for piece in pieces if piece is not pieces[-1]]
    value['observation_scene']['points'] = [
        point for piece in (*scene_pieces, joined) for point in piece]
    assert classifier.filter_snapshot(value) is value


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
    assert classifier.filter_snapshot(value) is value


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
    memory.static.tracks = [dict(shape=Polygon(footprint(
        -.1, .1, 10., 10.4)))]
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

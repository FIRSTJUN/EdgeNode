"""D source-component sidecars preserve the default surface-join contract."""
import copy

import pytest

from edgenode_dynamic_tracking.kinematics import observations_from_frame
from edgenode_dynamic_overtake.component_provenance import (
    BASIS, observations_from_frame_with_provenance, piece_sha256)
from edgenode_dynamic_overtake.surface_join import join_shared_surfaces
import edgenode_dynamic_overtake.view_tracker as view_tracker


def piece(x=0., y=0.):
    return [[x, y], [x + .5, y], [x + 1., y], [x + 1., y + .5],
            [x + 1., y + 1.], [x + .5, y + 1.],
            [x, y + 1.], [x, y + .5]]


def frame(sensor_offset=0., source=100, *, session='a' * 32,
          status_seq=7, frame_seq=3):
    raw = piece(sensor_offset, 0.)
    return dict(points=raw, objects=[dict(center_xy=[sensor_offset + .5, .5],
        footprint_indices=[0])], status=dict(
            source_stamp_ns=source, state='READY_OBSTACLES',
            obstacle_digest='b' * 64, session_id=session,
            status_seq=status_seq, frame_seq=frame_seq))


def test_sidecar_is_created_immediately_from_exact_frame_membership():
    value = frame()
    observations, sidecars = observations_from_frame_with_provenance(
        value, 'main')
    assert observations == observations_from_frame(value)
    assert len(sidecars) == 1 and sidecars[0]['basis'] == BASIS
    assert sidecars[0]['prejoined'] is False
    component = sidecars[0]['components'][0]
    assert component == dict(sensor_kind='main', frame_source_ns=100,
        frame_status_state='READY_OBSTACLES',
        frame_obstacle_digest='b' * 64, frame_session_id='a' * 32,
        frame_status_seq=7, frame_seq=3, object_index=0,
        footprint_indices=(0,), piece_sha256=(piece_sha256(value['points']),))


@pytest.mark.parametrize('field,value', [
    ('session_id', ''), ('status_seq', -1), ('frame_seq', -1),
])
def test_invalid_frame_identity_never_creates_a_sidecar(field, value):
    source = frame()
    source['status'][field] = value
    with pytest.raises(ValueError):
        observations_from_frame_with_provenance(source, 'main')


def test_optional_surface_join_sidecar_preserves_default_numeric_result(monkeypatch):
    monkeypatch.setattr(view_tracker, 'joint_surface_support',
                        lambda *args: True)
    main_frame = frame(session='1' * 32)
    roof_frame = frame(session='2' * 32)
    main, main_sidecars = observations_from_frame_with_provenance(
        main_frame, 'main')
    roof, roof_sidecars = observations_from_frame_with_provenance(
        roof_frame, 'roof_front')
    default = join_shared_surfaces(main, roof, None, 4.93, 2.12)
    joined, sidecars = join_shared_surfaces(main, roof, None, 4.93, 2.12,
        main_provenance=main_sidecars, roof_provenance=roof_sidecars,
        return_provenance=True)
    assert joined == default
    assert joined[0].center_xy == default[0].center_xy
    assert joined[0].footprints == default[0].footprints
    assert len(sidecars) == 1 and sidecars[0]['prejoined'] is True
    assert [row['sensor_kind'] for row in sidecars[0]['components']] == [
        'main', 'roof_front']


def test_nonoverlapping_roof_component_keeps_aligned_single_component(monkeypatch):
    monkeypatch.setattr(view_tracker, 'joint_surface_support',
                        lambda *args: True)
    main, main_sidecars = observations_from_frame_with_provenance(
        frame(), 'main')
    roof, roof_sidecars = observations_from_frame_with_provenance(
        frame(10., session='2' * 32), 'roof_front')
    joined, sidecars = join_shared_surfaces(main, roof, None, 4.93, 2.12,
        main_provenance=main_sidecars, roof_provenance=roof_sidecars,
        return_provenance=True)
    assert len(joined) == len(sidecars) == 2
    assert [row['components'][0]['sensor_kind'] for row in sidecars] == [
        'main', 'roof_front']
    assert all(row['prejoined'] is False for row in sidecars)


def test_optional_provenance_requires_exact_alignment_without_affecting_default():
    main = observations_from_frame(frame())
    roof = observations_from_frame(frame(10.))
    assert len(join_shared_surfaces(main, roof, None, 4.93, 2.12)) == 2
    with pytest.raises(ValueError):
        join_shared_surfaces(main, roof, None, 4.93, 2.12,
            main_provenance=[], roof_provenance=[], return_provenance=True)

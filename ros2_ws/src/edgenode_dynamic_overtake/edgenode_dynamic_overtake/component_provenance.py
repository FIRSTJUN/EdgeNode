"""Exact source-component sidecars for the D three-view tracker.

The sidecar is created immediately beside ``observations_from_frame`` and is
carried through surface joins.  It never reconstructs a sensor origin from a
fitted rectangle.  A missing, duplicated, or mixed sidecar is therefore a
fail-closed condition for the one-source identity-ambiguity fallback.
"""
import hashlib
import json
import math

from edgenode_dynamic_tracking.kinematics import observations_from_frame


BASIS = 'D_EXACT_SOURCE_COMPONENT_PROVENANCE_V1'
AMBIGUITY_BASIS = 'D_UNCONDITIONED_CROSS_SENSOR_IDENTITY_AMBIGUITY_HOLD_V1'
AMBIGUITY_KIND = 'UNOWNED_UNCONDITIONED_CROSS_SENSOR_OVERLAP_IDENTITY_AMBIGUOUS'
HOLD_ONLY_BASIS = 'D_CROSS_SENSOR_HOLD_ONLY_PAIR_NORMALIZATION_V1'
HOLD_ONLY_KIND = 'UNOWNED_CROSS_SENSOR_HOLD_ONLY_PAIR_NORMALIZATION_V1'
HOLD_ONLY_STATE_BASIS = 'D_HOLD_ONLY_PAIR_CONTINUITY_STATE_V1'
SENSOR_KINDS = frozenset(('main', 'roof_front', 'roof_rear'))
_MAX_PHYSICAL_PAIR_SOURCE_DELTA_NS = 20_000_000
_MAX_HOLD_CONTINUATION_GAP_NS = 150_000_000


def piece_sha256(piece):
    return hashlib.sha256(json.dumps(piece, separators=(',', ':'),
        allow_nan=False).encode()).hexdigest()


def observations_from_frame_with_provenance(frame, sensor_kind):
    """Return base observations and their exact, aligned raw components."""
    if sensor_kind not in SENSOR_KINDS:
        raise ValueError('unsupported D source component sensor kind')
    observations = observations_from_frame(frame)
    status = frame.get('status')
    if not isinstance(status, dict):
        raise ValueError('source component provenance requires frame status')
    source_ns = status.get('source_stamp_ns')
    state = status.get('state')
    digest = status.get('obstacle_digest')
    session_id = status.get('session_id')
    status_seq = status.get('status_seq')
    frame_seq = status.get('frame_seq')
    if (type(source_ns) is not int or source_ns <= 0
            or not isinstance(state, str)
            or not isinstance(digest, str)
            or not isinstance(session_id, str) or not session_id
            or type(status_seq) is not int or status_seq < 0
            or type(frame_seq) is not int or frame_seq < 0):
        raise ValueError('invalid source component frame identity')
    points = frame['points']
    sidecars = []
    observed_index = 0
    for object_index, obj in enumerate(frame['objects']):
        indices = tuple(obj['footprint_indices'])
        pieces = tuple(tuple(tuple(point) for point in
                             points[index * 8:(index + 1) * 8])
                       for index in indices)
        vertices = [point for piece in pieces for point in piece]
        span = max(max(point[axis] for point in vertices)
                   - min(point[axis] for point in vertices)
                   for axis in (0, 1))
        if span > 12.:
            continue
        if observed_index >= len(observations):
            raise ValueError('source component provenance alignment overflow')
        observation = observations[observed_index]
        if observation.footprints != pieces:
            raise ValueError('source component footprint alignment mismatch')
        piece_digests = tuple(piece_sha256(piece) for piece in pieces)
        sidecars.append(dict(
            basis=BASIS,
            components=(dict(
                sensor_kind=sensor_kind,
                frame_source_ns=source_ns,
                frame_status_state=state,
                frame_obstacle_digest=digest,
                frame_session_id=session_id,
                frame_status_seq=status_seq,
                frame_seq=frame_seq,
                object_index=object_index,
                footprint_indices=indices,
                piece_sha256=piece_digests),),
            prejoined=False))
        observed_index += 1
    if observed_index != len(observations):
        raise ValueError('source component provenance alignment incomplete')
    return observations, sidecars


def merge_component_provenance(first, second):
    if (not isinstance(first, dict) or not isinstance(second, dict)
            or first.get('basis') != BASIS or second.get('basis') != BASIS
            or not isinstance(first.get('components'), tuple)
            or not isinstance(second.get('components'), tuple)):
        raise ValueError('invalid D source component provenance join')
    return dict(basis=BASIS,
                components=first['components'] + second['components'],
                prejoined=True)


def _component_json(component):
    return dict(sensor_kind=component['sensor_kind'],
                frame_source_ns=component['frame_source_ns'],
                frame_status_state=component['frame_status_state'],
                frame_obstacle_digest=component['frame_obstacle_digest'],
                frame_session_id=component['frame_session_id'],
                frame_status_seq=component['frame_status_seq'],
                frame_seq=component['frame_seq'],
                object_index=component['object_index'],
                footprint_indices=list(component['footprint_indices']),
                piece_count=len(component['piece_sha256']),
                piece_sha256=list(component['piece_sha256']))


def _single_exact_component(observation, sidecar):
    if (not isinstance(sidecar, dict) or sidecar.get('basis') != BASIS
            or sidecar.get('prejoined') is not False
            or not isinstance(sidecar.get('components'), tuple)
            or len(sidecar['components']) != 1):
        return None
    component = sidecar['components'][0]
    if (not isinstance(component, dict)
            or component.get('sensor_kind') not in SENSOR_KINDS
            or type(component.get('frame_source_ns')) is not int
            or component['frame_source_ns'] <= 0
            or not isinstance(component.get('frame_status_state'), str)
            or not component['frame_status_state'].startswith('READY_')
            or not isinstance(component.get('frame_obstacle_digest'), str)
            or len(component['frame_obstacle_digest']) != 64
            or any(value not in '0123456789abcdef'
                   for value in component['frame_obstacle_digest'])
            or not isinstance(component.get('frame_session_id'), str)
            or not component['frame_session_id']
            or type(component.get('frame_status_seq')) is not int
            or component['frame_status_seq'] < 0
            or type(component.get('frame_seq')) is not int
            or component['frame_seq'] < 0
            or type(component.get('object_index')) is not int
            or component['object_index'] < 0):
        return None
    indices = component.get('footprint_indices')
    digests = component.get('piece_sha256')
    if (not isinstance(indices, tuple) or not isinstance(digests, tuple)
            or not indices or len(indices) != len(set(indices))
            or len(digests) != len(set(digests))
            or len(indices) != len(digests)
            or len(observation.footprints) != len(digests)
            or tuple(piece_sha256(piece) for piece in observation.footprints)
               != digests):
        return None
    return component


def hold_only_cross_sensor_pair(first, second, first_sidecar, second_sidecar,
                                tracking_source_ns, previous_state=None):
    """Validate one physical main/roof pair while motion remains forbidden.

    The three original source stamps are retained verbatim.  They need not be
    identical, but the already established physical pairing contract permits
    at most 20 ms across main, roof and tracking sources.  Continuations also
    require the same per-sensor producer session and strictly advancing frame
    identities; no origin is reconstructed from fitted geometry.
    """
    if type(tracking_source_ns) is not int or tracking_source_ns <= 0:
        return None
    rows = []
    for observation, sidecar in ((first, first_sidecar),
                                 (second, second_sidecar)):
        component = _single_exact_component(observation, sidecar)
        if component is None:
            return None
        rows.append(component)
    by_sensor = {row['sensor_kind']: row for row in rows}
    if (len(by_sensor) != 2 or set(by_sensor) != {'main', 'roof_front'}
            or (set(by_sensor['main']['piece_sha256'])
                & set(by_sensor['roof_front']['piece_sha256']))):
        return None
    source_values = [tracking_source_ns,
                     by_sensor['main']['frame_source_ns'],
                     by_sensor['roof_front']['frame_source_ns']]
    source_span = max(source_values) - min(source_values)
    if source_span > _MAX_PHYSICAL_PAIR_SOURCE_DELTA_NS:
        return None
    continuation = previous_state is not None
    gap_ns = None
    monotonic = False
    previous_tracking_source_ns = None
    previous_components = []
    if continuation:
        if (not isinstance(previous_state, dict)
                or previous_state.get('basis') != HOLD_ONLY_STATE_BASIS
                or type(previous_state.get('previous_source_ns')) is not int
                or not isinstance(previous_state.get('components'), dict)
                or set(previous_state['components']) != {'main', 'roof_front'}):
            return None
        gap_ns = tracking_source_ns - previous_state['previous_source_ns']
        previous_tracking_source_ns = previous_state['previous_source_ns']
        if not 0 < gap_ns <= _MAX_HOLD_CONTINUATION_GAP_NS:
            return None
        for sensor_kind in ('main', 'roof_front'):
            current = by_sensor[sensor_kind]
            previous = previous_state['components'][sensor_kind]
            if (not isinstance(previous, dict)
                    or type(previous.get('frame_source_ns')) is not int
                    or not isinstance(previous.get('frame_session_id'), str)
                    or type(previous.get('frame_status_seq')) is not int
                    or type(previous.get('frame_seq')) is not int
                    or current['frame_session_id'] != previous.get('frame_session_id')
                    or current['frame_source_ns'] <= previous['frame_source_ns']
                    or current['frame_status_seq'] <= previous['frame_status_seq']
                    or current['frame_seq'] <= previous['frame_seq']):
                return None
            previous_components.append(dict(sensor_kind=sensor_kind,
                frame_source_ns=previous['frame_source_ns'],
                frame_session_id=previous['frame_session_id'],
                frame_status_seq=previous['frame_status_seq'],
                frame_seq=previous['frame_seq']))
        monotonic = True
    components = [_component_json(by_sensor[name])
                  for name in ('main', 'roof_front')]
    return dict(
        basis=BASIS,
        physical_pair_basis=HOLD_ONLY_BASIS,
        tracking_source_ns=tracking_source_ns,
        original_physical_source_values_preserved=True,
        main_and_roof_sources_equal_tracking_source=(
            len(set(source_values)) == 1),
        physical_source_span_ns=source_span,
        maximum_physical_source_span_ns=_MAX_PHYSICAL_PAIR_SOURCE_DELTA_NS,
        component_cardinality=2,
        main_component_cardinality=1,
        roof_front_component_cardinality=1,
        roof_rear_component_cardinality=0,
        prejoined_or_mixed_component_cardinality=0,
        shared_exact_piece_count=0,
        total_raw_piece_count=sum(len(row['piece_sha256']) for row in rows),
        continuation=continuation,
        previous_tracking_source_ns=previous_tracking_source_ns,
        tracking_source_gap_ns=gap_ns,
        maximum_tracking_source_gap_ns=_MAX_HOLD_CONTINUATION_GAP_NS,
        per_sensor_session_unchanged_and_sequences_strictly_increasing=monotonic,
        previous_components=previous_components,
        components=components)


def hold_only_next_state(provenance, start_source_ns, owner_identifier):
    """Build private tracker continuity state from already validated proof."""
    if (not isinstance(provenance, dict)
            or provenance.get('physical_pair_basis') != HOLD_ONLY_BASIS
            or type(start_source_ns) is not int or start_source_ns <= 0
            or type(owner_identifier) is not int or owner_identifier <= 0
            or not isinstance(provenance.get('components'), list)
            or len(provenance['components']) != 2):
        return None
    components = {}
    for row in provenance['components']:
        sensor_kind = row.get('sensor_kind')
        if sensor_kind not in ('main', 'roof_front') or sensor_kind in components:
            return None
        components[sensor_kind] = dict(
            frame_source_ns=row['frame_source_ns'],
            frame_session_id=row['frame_session_id'],
            frame_status_seq=row['frame_status_seq'],
            frame_seq=row['frame_seq'])
    return dict(basis=HOLD_ONLY_STATE_BASIS,
                start_source_ns=start_source_ns,
                previous_source_ns=provenance['tracking_source_ns'],
                owner_identifier=owner_identifier,
                components=components)


def unconditioned_cross_sensor_pair(first, second, first_sidecar,
                                    second_sidecar, source_ns):
    """Prove the exact main-3 versus roof-4 topology of the R8 transition."""
    if type(source_ns) is not int or source_ns <= 0:
        return None
    rows = []
    for observation, sidecar in ((first, first_sidecar),
                                 (second, second_sidecar)):
        if (not isinstance(sidecar, dict) or sidecar.get('basis') != BASIS
                or sidecar.get('prejoined') is not False
                or not isinstance(sidecar.get('components'), tuple)
                or len(sidecar['components']) != 1):
            return None
        component = sidecar['components'][0]
        if (not isinstance(component, dict)
                or component.get('sensor_kind') not in SENSOR_KINDS
                or component.get('frame_source_ns') != source_ns
                or not isinstance(component.get('frame_status_state'), str)
                or not component['frame_status_state'].startswith('READY_')
                or not isinstance(component.get('frame_obstacle_digest'), str)
                or len(component['frame_obstacle_digest']) != 64
                or any(value not in '0123456789abcdef'
                       for value in component['frame_obstacle_digest'])
                or not isinstance(component.get('frame_session_id'), str)
                or not component['frame_session_id']
                or type(component.get('frame_status_seq')) is not int
                or component['frame_status_seq'] < 0
                or type(component.get('frame_seq')) is not int
                or component['frame_seq'] < 0
                or type(component.get('object_index')) is not int
                or component['object_index'] < 0):
            return None
        indices = component.get('footprint_indices')
        digests = component.get('piece_sha256')
        if (not isinstance(indices, tuple) or not isinstance(digests, tuple)
                or not indices or len(indices) != len(set(indices))
                or len(digests) != len(set(digests))
                or len(indices) != len(digests)
                or len(observation.footprints) != len(digests)
                or tuple(piece_sha256(piece) for piece in observation.footprints)
                   != digests):
            return None
        rows.append(component)
    by_sensor = {row['sensor_kind']: row for row in rows}
    if (len(by_sensor) != 2 or set(by_sensor) != {'main', 'roof_front'}
            or len(by_sensor['main']['piece_sha256']) != 3
            or len(by_sensor['roof_front']['piece_sha256']) != 4
            or (set(by_sensor['main']['piece_sha256'])
                & set(by_sensor['roof_front']['piece_sha256']))):
        return None
    return dict(
        basis=BASIS,
        main_and_roof_sources_equal_tracking_source=True,
        component_cardinality=2,
        main_component_cardinality=1,
        roof_front_component_cardinality=1,
        roof_rear_component_cardinality=0,
        prejoined_or_mixed_component_cardinality=0,
        shared_exact_piece_count=0,
        total_raw_piece_count=7,
        components=[_component_json(by_sensor[name])
                    for name in ('main', 'roof_front')])

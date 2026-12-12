"""D-only fail-closed interlock for unresolved cross-sensor identity.

The tracker may prove that two disjoint raw components overlap one physical
vehicle without being allowed to condition the current KF estimate.  That is
useful collision evidence, but it is not permission to choose either identity
for motion.  The proof and the STOP request therefore travel in the same
atomic tracking snapshot.  This module owns the strict wire contract and the
outer publication gate used by the planning node.
"""
from copy import deepcopy
import math
import threading
import time


FLAG_KEY = 'd_identity_ambiguity'
BASIS = 'D_UNCONDITIONED_CROSS_SENSOR_IDENTITY_AMBIGUITY_HOLD_V1'
EVIDENCE_KIND = 'UNOWNED_UNCONDITIONED_CROSS_SENSOR_OVERLAP_IDENTITY_AMBIGUOUS'
HOLD_ONLY_BASIS = 'D_CROSS_SENSOR_HOLD_ONLY_PAIR_NORMALIZATION_V1'
HOLD_ONLY_EVIDENCE_KIND = 'UNOWNED_CROSS_SENSOR_HOLD_ONLY_PAIR_NORMALIZATION_V1'
_FLAG_KEYS = {
    'source_ns', 'basis', 'stop_required', 'evidence_kind',
    'source_association_evidence_index',
}
_ACTIVE_STATES = frozenset(('AVOID_ENTRY', 'AVOID_HOLD', 'RETURN'))
PROVENANCE_BASIS = 'D_EXACT_SOURCE_COMPONENT_PROVENANCE_V1'
_IDENTITY_KINDS = frozenset((EVIDENCE_KIND, HOLD_ONLY_EVIDENCE_KIND))
_UNRESOLVED_TRACK_KEYS = (
    'identity_ambiguous', 'identity_unresolved',
    'additional_unresolved_identity', 'unresolved_identity',
)


def _integer(value):
    return type(value) is int


def _finite_number(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


def _association_rows(snapshot):
    association = snapshot.get('source_support_association')
    if association is None:
        return []
    if not isinstance(association, dict):
        raise ValueError('D_IDENTITY_ASSOCIATION_MALFORMED')
    rows = association.get('merged_views', [])
    if not isinstance(rows, list) or any(not isinstance(row, dict) for row in rows):
        raise ValueError('D_IDENTITY_EVIDENCE_MALFORMED')
    return rows


def _identity_rows(rows):
    """Return every row which claims or names this identity ambiguity."""
    return [(index, row) for index, row in enumerate(rows)
            if (row.get('kind') in _IDENTITY_KINDS
                or row.get('identity_ambiguous_stop_required') is True)]


def _sha256(value):
    return (isinstance(value, str) and len(value) == 64
            and all(character in '0123456789abcdef' for character in value))


def _validate_component(component, sensor_kind, source_ns, expected_pieces):
    if not isinstance(component, dict):
        raise ValueError('D_IDENTITY_PROVENANCE_COMPONENT_MALFORMED')
    if set(component) != {
            'sensor_kind', 'frame_source_ns', 'frame_status_state',
            'frame_session_id', 'frame_status_seq', 'frame_seq',
            'frame_obstacle_digest', 'object_index', 'footprint_indices',
            'piece_count', 'piece_sha256'}:
        raise ValueError('D_IDENTITY_PROVENANCE_COMPONENT_FIELDS')
    if component['sensor_kind'] != sensor_kind:
        raise ValueError('D_IDENTITY_PROVENANCE_SENSOR_KIND')
    if (not _integer(component['frame_source_ns'])
            or component['frame_source_ns'] <= 0
            or (source_ns is not None
                and (not _integer(source_ns)
                     or component['frame_source_ns'] != source_ns))):
        raise ValueError('D_IDENTITY_PROVENANCE_COMPONENT_SOURCE')
    state = component['frame_status_state']
    if not isinstance(state, str) or not state.startswith('READY_'):
        raise ValueError('D_IDENTITY_PROVENANCE_COMPONENT_STATE')
    if not _sha256(component['frame_obstacle_digest']):
        raise ValueError('D_IDENTITY_PROVENANCE_COMPONENT_DIGEST')
    if (not isinstance(component['frame_session_id'],str)
            or not component['frame_session_id']):
        raise ValueError('D_IDENTITY_PROVENANCE_COMPONENT_SESSION')
    if (not _integer(component['frame_status_seq'])
            or component['frame_status_seq']<0
            or not _integer(component['frame_seq'])
            or component['frame_seq']<0):
        raise ValueError('D_IDENTITY_PROVENANCE_COMPONENT_SEQUENCE')
    if not _integer(component['object_index']) or component['object_index'] < 0:
        raise ValueError('D_IDENTITY_PROVENANCE_OBJECT_INDEX')
    indices = component['footprint_indices']
    digests = component['piece_sha256']
    count = component['piece_count']
    if (not isinstance(indices, list) or not indices
            or any(not _integer(index) or index < 0 for index in indices)
            or len(set(indices)) != len(indices)):
        raise ValueError('D_IDENTITY_PROVENANCE_FOOTPRINT_INDICES')
    if (not isinstance(digests, list) or not digests
            or any(not _sha256(digest) for digest in digests)
            or len(set(digests)) != len(digests)):
        raise ValueError('D_IDENTITY_PROVENANCE_PIECE_DIGESTS')
    if (not _integer(count)
            or (expected_pieces is not None and count != expected_pieces)
            or count != len(indices) or count != len(digests)):
        raise ValueError('D_IDENTITY_PROVENANCE_COMPONENT_PIECES')
    return set(digests)


def _validate_unconditioned_evidence(row, source_ns, original_status=None):
    required = {
        'source_ns': source_ns,
        'kind': EVIDENCE_KIND,
        'ambiguity_basis': BASIS,
        'identity_ambiguous_stop_required': True,
        'identity_ambiguity_is_not_motion_permission': True,
        'previous_process_conditioned': True,
        'current_prediction_conditioned': False,
        'previous_conditioned_to_current_unconditioned_one_source_transition': True,
        'current_prediction_covariance_used_without_modification': True,
        'owner_metadata_remains_unowned': True,
        'covariance_and_state_not_mutated_by_merge': True,
        'covariance_update_count': 1,
        'all_raw_collision_parts_preserved': True,
        'merged_model_dimensions_never_shrink_common_spans': True,
    }
    for key, expected in required.items():
        if key not in row or row[key] != expected or type(row[key]) is not type(expected):
            raise ValueError('D_IDENTITY_EVIDENCE_'+key.upper())
    owner = row.get('unique_mature_moving_owner')
    if not _integer(owner) or owner <= 0:
        raise ValueError('D_IDENTITY_EVIDENCE_OWNER')
    provenance = row.get('exact_cross_sensor_provenance')
    if not isinstance(provenance, dict):
        raise ValueError('D_IDENTITY_PROVENANCE_MALFORMED')
    if set(provenance) != {
            'basis', 'main_and_roof_sources_equal_tracking_source',
            'component_cardinality', 'main_component_cardinality',
            'roof_front_component_cardinality',
            'roof_rear_component_cardinality',
            'prejoined_or_mixed_component_cardinality',
            'shared_exact_piece_count', 'total_raw_piece_count',
            'components'}:
        raise ValueError('D_IDENTITY_PROVENANCE_FIELDS')
    expected_provenance = {
        'basis': PROVENANCE_BASIS,
        'main_and_roof_sources_equal_tracking_source': True,
        'component_cardinality': 2,
        'main_component_cardinality': 1,
        'roof_front_component_cardinality': 1,
        'roof_rear_component_cardinality': 0,
        'prejoined_or_mixed_component_cardinality': 0,
        'shared_exact_piece_count': 0,
    }
    for key, expected in expected_provenance.items():
        if provenance.get(key) != expected or type(provenance.get(key)) is not type(expected):
            raise ValueError('D_IDENTITY_PROVENANCE_'+key.upper())
    components = provenance['components']
    if not isinstance(components, list) or len(components) != 2:
        raise ValueError('D_IDENTITY_PROVENANCE_COMPONENTS')
    main = _validate_component(components[0], 'main', source_ns, 3)
    roof = _validate_component(components[1], 'roof_front', source_ns, 4)
    if main & roof or provenance['shared_exact_piece_count'] != len(main & roof):
        raise ValueError('D_IDENTITY_PROVENANCE_NOT_DISJOINT')
    total = provenance.get('total_raw_piece_count')
    if (not _integer(total) or total != 7
            or total != len(main) + len(roof)):
        raise ValueError('D_IDENTITY_PROVENANCE_TOTAL_PIECES')
    if original_status is not None:
        if not isinstance(original_status,dict):
            raise ValueError('D_IDENTITY_ORIGINAL_STATUS_MALFORMED')
        component=components[0]
        exact={'frame_source_ns':'source_stamp_ns',
               'frame_status_state':'state','frame_session_id':'session_id',
               'frame_status_seq':'status_seq','frame_seq':'frame_seq',
               'frame_obstacle_digest':'obstacle_digest'}
        if any(component[key]!=original_status.get(status_key)
               for key,status_key in exact.items()):
            raise ValueError('D_IDENTITY_MAIN_ORIGINAL_STATUS_MISMATCH')
    return row


def _finite_sequence(value, length):
    return (isinstance(value, list) and len(value) == length
            and all(_finite_number(item) for item in value))


def _validate_hold_previous_component(component, sensor_kind):
    if (not isinstance(component, dict)
            or set(component) != {'sensor_kind', 'frame_source_ns',
                                  'frame_session_id', 'frame_status_seq',
                                  'frame_seq'}
            or component.get('sensor_kind') != sensor_kind
            or not _integer(component.get('frame_source_ns'))
            or component['frame_source_ns'] <= 0
            or not isinstance(component.get('frame_session_id'), str)
            or not component['frame_session_id']
            or not _integer(component.get('frame_status_seq'))
            or component['frame_status_seq'] < 0
            or not _integer(component.get('frame_seq'))
            or component['frame_seq'] < 0):
        raise ValueError('D_HOLD_ONLY_PREVIOUS_COMPONENT_MALFORMED')
    return component


def _validate_hold_only_provenance(provenance, source_ns,
                                   original_status=None):
    if not isinstance(provenance, dict):
        raise ValueError('D_HOLD_ONLY_PROVENANCE_MALFORMED')
    fields = {
        'basis', 'physical_pair_basis', 'tracking_source_ns',
        'original_physical_source_values_preserved',
        'main_and_roof_sources_equal_tracking_source',
        'physical_source_span_ns', 'maximum_physical_source_span_ns',
        'component_cardinality', 'main_component_cardinality',
        'roof_front_component_cardinality', 'roof_rear_component_cardinality',
        'prejoined_or_mixed_component_cardinality',
        'shared_exact_piece_count', 'total_raw_piece_count', 'continuation',
        'previous_tracking_source_ns', 'tracking_source_gap_ns',
        'maximum_tracking_source_gap_ns',
        'per_sensor_session_unchanged_and_sequences_strictly_increasing',
        'previous_components', 'components'}
    if set(provenance) != fields:
        raise ValueError('D_HOLD_ONLY_PROVENANCE_FIELDS')
    required = {
        'basis': PROVENANCE_BASIS,
        'physical_pair_basis': HOLD_ONLY_BASIS,
        'tracking_source_ns': source_ns,
        'original_physical_source_values_preserved': True,
        'component_cardinality': 2,
        'main_component_cardinality': 1,
        'roof_front_component_cardinality': 1,
        'roof_rear_component_cardinality': 0,
        'prejoined_or_mixed_component_cardinality': 0,
        'shared_exact_piece_count': 0,
        'maximum_physical_source_span_ns': 20_000_000,
        'maximum_tracking_source_gap_ns': 150_000_000,
    }
    for key, expected in required.items():
        if (provenance.get(key) != expected
                or type(provenance.get(key)) is not type(expected)):
            raise ValueError('D_HOLD_ONLY_PROVENANCE_'+key.upper())
    components = provenance['components']
    if not isinstance(components, list) or len(components) != 2:
        raise ValueError('D_HOLD_ONLY_PROVENANCE_COMPONENTS')
    main = _validate_component(components[0], 'main', None, None)
    roof = _validate_component(components[1], 'roof_front', None, None)
    main_digests, roof_digests = main, roof
    if main_digests & roof_digests:
        raise ValueError('D_HOLD_ONLY_PROVENANCE_NOT_DISJOINT')
    total = provenance.get('total_raw_piece_count')
    if (not _integer(total) or total <= 0
            or total != len(main_digests) + len(roof_digests)):
        raise ValueError('D_HOLD_ONLY_PROVENANCE_TOTAL_PIECES')
    source_values = [source_ns, components[0]['frame_source_ns'],
                     components[1]['frame_source_ns']]
    source_span = max(source_values) - min(source_values)
    if (not _integer(provenance.get('physical_source_span_ns'))
            or provenance['physical_source_span_ns'] != source_span
            or not 0 <= source_span <= 20_000_000
            or provenance.get('main_and_roof_sources_equal_tracking_source')
               is not (len(set(source_values)) == 1)):
        raise ValueError('D_HOLD_ONLY_PROVENANCE_PHYSICAL_SOURCE_PAIR')
    continuation = provenance.get('continuation')
    previous_rows = provenance.get('previous_components')
    previous_source = provenance.get('previous_tracking_source_ns')
    gap = provenance.get('tracking_source_gap_ns')
    monotonic = provenance.get(
        'per_sensor_session_unchanged_and_sequences_strictly_increasing')
    if type(continuation) is not bool or not isinstance(previous_rows, list):
        raise ValueError('D_HOLD_ONLY_PROVENANCE_CONTINUATION_TYPE')
    if continuation:
        if (not _integer(previous_source) or previous_source <= 0
                or not _integer(gap) or gap != source_ns - previous_source
                or not 0 < gap <= 150_000_000 or monotonic is not True
                or len(previous_rows) != 2):
            raise ValueError('D_HOLD_ONLY_PROVENANCE_CONTINUATION')
        for index, sensor_kind in enumerate(('main', 'roof_front')):
            previous = _validate_hold_previous_component(
                previous_rows[index], sensor_kind)
            current = components[index]
            if (current['frame_session_id'] != previous['frame_session_id']
                    or current['frame_source_ns'] <= previous['frame_source_ns']
                    or current['frame_status_seq'] <= previous['frame_status_seq']
                    or current['frame_seq'] <= previous['frame_seq']):
                raise ValueError('D_HOLD_ONLY_PROVENANCE_SEQUENCE')
    elif (previous_source is not None or gap is not None or previous_rows
          or monotonic is not False):
        raise ValueError('D_HOLD_ONLY_PROVENANCE_FALSE_START')
    if original_status is not None:
        if not isinstance(original_status, dict):
            raise ValueError('D_HOLD_ONLY_ORIGINAL_STATUS_MALFORMED')
        exact = {'frame_source_ns': 'source_stamp_ns',
                 'frame_status_state': 'state',
                 'frame_session_id': 'session_id',
                 'frame_status_seq': 'status_seq', 'frame_seq': 'frame_seq',
                 'frame_obstacle_digest': 'obstacle_digest'}
        if any(components[0][key] != original_status.get(status_key)
               for key, status_key in exact.items()):
            raise ValueError('D_HOLD_ONLY_MAIN_ORIGINAL_STATUS_MISMATCH')
    return provenance


def _validate_hold_only_evidence(row, source_ns, original_status=None):
    required = {
        'source_ns': source_ns,
        'kind': HOLD_ONLY_EVIDENCE_KIND,
        'ambiguity_basis': HOLD_ONLY_BASIS,
        'identity_ambiguous_stop_required': True,
        'identity_ambiguity_is_not_motion_permission': True,
        'hold_only_pair_normalization': True,
        'identity_not_resolved': True,
        'motion_permission': False,
        'road_conditioning_not_promoted_or_used_as_motion_permission': True,
        'current_prediction_covariance_used_without_modification': True,
        'full_production_hungarian_global_equivalence_proven': True,
        'all_surviving_tracks_association_audited': True,
        'pair_columns_have_one_identical_candidate': True,
        'owner_row_has_no_pair_external_gate': True,
        'other_surviving_association_gate_candidates': 0,
        'original_point_gate_is_additional_not_hungarian': True,
        'original_kf_gates_passed': True,
        'orientation_free_physical_body_cap_is_only_geometric_permission': True,
        'positive_raw_overlap_required': True,
        'primary_selected_by_minimum_original_association_gate_cost': True,
        'original_owner_metadata_preserved': True,
        'covariance_and_state_not_mutated_by_merge': True,
        'covariance_update_count': 1,
        'measurement_updates': 1,
        'all_raw_collision_parts_preserved': True,
        'merged_model_dimensions_never_shrink_common_spans': True,
        'no_owner_alias_created': True,
        'no_road_conditioning_promotion': True,
        'no_motion_permission_created': True,
    }
    for key, expected in required.items():
        if (row.get(key) != expected
                or type(row.get(key)) is not type(expected)):
            raise ValueError('D_HOLD_ONLY_EVIDENCE_'+key.upper())
    owner = row.get('unique_mature_moving_owner')
    if not _integer(owner) or owner <= 0:
        raise ValueError('D_HOLD_ONLY_EVIDENCE_OWNER')
    if (type(row.get('previous_process_conditioned')) is not bool
            or type(row.get('current_prediction_conditioned')) is not bool):
        raise ValueError('D_HOLD_ONLY_EVIDENCE_PROCESS_MODE')
    if (not _finite_sequence(row.get('current_prediction_state'), 4)
            or not isinstance(row.get('current_prediction_covariance'), list)
            or len(row['current_prediction_covariance']) != 4
            or any(not _finite_sequence(values, 4)
                   for values in row['current_prediction_covariance'])):
        raise ValueError('D_HOLD_ONLY_EVIDENCE_PREDICTION')
    for prefix in ('original_association_gate', 'original_point_gate'):
        costs = row.get(prefix+'_costs')
        limits = row.get(prefix+'_limits')
        dimensions = row.get(prefix+'_dimensions')
        if (not _finite_sequence(costs, 2) or not _finite_sequence(limits, 2)
                or not isinstance(dimensions, list) or len(dimensions) != 2
                or any(not _integer(value) or value <= 0 for value in dimensions)
                or any(cost > limit for cost, limit in zip(costs, limits))):
            raise ValueError('D_HOLD_ONLY_EVIDENCE_GATE')
    spans = row.get('raw_union_minimum_rotated_spans_m')
    maximum = row.get('maximum_raw_union_minimum_rotated_spans_m')
    if (not _finite_sequence(spans, 2) or maximum != [2.12, 4.93]
            or spans[0] <= 0. or spans[1] <= 0.
            or spans[0] > 2.12 or spans[1] > 4.93
            or not _finite_number(row.get('raw_intersection_area_m2'))
            or row['raw_intersection_area_m2'] <= 0.):
        raise ValueError('D_HOLD_ONLY_EVIDENCE_BODY_CAP')
    for key in ('surviving_track_count', 'primary_source_observation_index',
                'secondary_source_observation_index', 'primary_footprint_count',
                'secondary_footprint_count', 'merged_footprint_count'):
        if not _integer(row.get(key)) or row[key] < 0:
            raise ValueError('D_HOLD_ONLY_EVIDENCE_COUNT_'+key.upper())
    if (row['surviving_track_count'] < 1
            or row['primary_source_observation_index']
               == row['secondary_source_observation_index']
            or row.get('unique_candidate_degree') != [1, 1]
            or row['primary_footprint_count'] <= 0
            or row['secondary_footprint_count'] <= 0
            or row['merged_footprint_count'] != (
                row['primary_footprint_count']
                + row['secondary_footprint_count'])):
        raise ValueError('D_HOLD_ONLY_EVIDENCE_CARDINALITY')
    unowned = row.get('owner_metadata_remains_unowned')
    preserved = row.get('preserved_source_owner')
    if (type(unowned) is not bool
            or (unowned and preserved is not None)
            or (not unowned and preserved != owner)):
        raise ValueError('D_HOLD_ONLY_EVIDENCE_OWNER_PRESERVATION')
    provenance = _validate_hold_only_provenance(
        row.get('exact_cross_sensor_provenance'), source_ns, original_status)
    if (provenance['total_raw_piece_count'] != row['merged_footprint_count']):
        raise ValueError('D_HOLD_ONLY_EVIDENCE_RAW_PIECES')
    start = row.get('hold_only_pair_normalization_start')
    continuation = row.get('hold_only_pair_normalization_continuation')
    start_source = row.get('continuation_start_source_ns')
    previous_source = row.get('previous_hold_source_ns')
    if (type(start) is not bool or type(continuation) is not bool
            or start == continuation or not _integer(start_source)
            or start_source <= 0 or start_source > source_ns
            or provenance['continuation'] is not continuation):
        raise ValueError('D_HOLD_ONLY_EVIDENCE_PHASE')
    if start:
        if (start_source != source_ns or previous_source is not None
                or row['previous_process_conditioned'] is not True
                or row['current_prediction_conditioned'] is not True
                or not unowned):
            raise ValueError('D_HOLD_ONLY_EVIDENCE_START')
    elif (not _integer(previous_source)
          or previous_source != provenance['previous_tracking_source_ns']
          or start_source > previous_source):
        raise ValueError('D_HOLD_ONLY_EVIDENCE_CONTINUATION')
    return row


def _validate_evidence(row, source_ns, original_status=None):
    if not isinstance(row, dict):
        raise ValueError('D_IDENTITY_EVIDENCE_MALFORMED')
    if row.get('kind') == EVIDENCE_KIND:
        return _validate_unconditioned_evidence(
            row, source_ns, original_status)
    if row.get('kind') == HOLD_ONLY_EVIDENCE_KIND:
        return _validate_hold_only_evidence(row, source_ns, original_status)
    raise ValueError('D_IDENTITY_EVIDENCE_KIND')


def derive_identity_flag(snapshot, original_status=None):
    """Build the single top-level flag from producer evidence.

    Clean snapshots return ``None``.  A row which even claims this ambiguity
    but does not satisfy the complete proof is an exception; silently omitting
    the flag would turn malformed safety evidence into motion permission.
    """
    if not isinstance(snapshot, dict):
        raise ValueError('D_IDENTITY_SNAPSHOT_MALFORMED')
    rows = _association_rows(snapshot)
    identity = _identity_rows(rows)
    if not identity:
        return None
    source_ns = snapshot.get('source_stamp_ns')
    if not _integer(source_ns) or source_ns <= 0:
        raise ValueError('D_IDENTITY_SOURCE_MALFORMED')
    if len(identity) != 1:
        raise ValueError('D_IDENTITY_EVIDENCE_NOT_UNIQUE')
    index, evidence = identity[0]
    _validate_evidence(evidence, source_ns, original_status)
    return dict(source_ns=source_ns, basis=evidence['ambiguity_basis'],
                stop_required=True, evidence_kind=evidence['kind'],
                source_association_evidence_index=index)


def validate_identity_flag(snapshot, original_source_ns=None, original_status=None):
    """Validate evidence <-> flag equivalence in one atomic snapshot."""
    if not isinstance(snapshot, dict):
        raise ValueError('D_IDENTITY_SNAPSHOT_MALFORMED')
    source_ns = snapshot.get('source_stamp_ns')
    if (not _integer(source_ns) or source_ns <= 0
            or (original_source_ns is not None and source_ns != original_source_ns)):
        raise ValueError('D_IDENTITY_SOURCE_MISMATCH')
    expected = derive_identity_flag(snapshot,original_status)
    present = FLAG_KEY in snapshot
    flag = snapshot.get(FLAG_KEY)
    if expected is None:
        if present:
            raise ValueError('D_IDENTITY_FLAG_WITHOUT_EVIDENCE')
        return None
    if not present or not isinstance(flag, dict):
        raise ValueError('D_IDENTITY_FLAG_MISSING')
    if set(flag) != _FLAG_KEYS:
        raise ValueError('D_IDENTITY_FLAG_FIELDS')
    # Exact dictionary equality also rejects bool-as-int, the wrong evidence
    # index, a changed source/basis and a non-true STOP request.
    if flag != expected or any(type(flag[key]) is not type(expected[key]) for key in expected):
        raise ValueError('D_IDENTITY_FLAG_EVIDENCE_MISMATCH')
    return deepcopy(flag)


def health_identity_matches(snapshot, health):
    """Health may report the flag, but can never create or remove it."""
    try:
        validate_identity_flag(snapshot, snapshot.get('source_stamp_ns'))
    except (ValueError, TypeError, KeyError):
        return False
    snapshot_present = FLAG_KEY in snapshot
    health_present = isinstance(health, dict) and FLAG_KEY in health
    if snapshot_present != health_present:
        return False
    return (not snapshot_present
            or health.get(FLAG_KEY) == snapshot.get(FLAG_KEY))


def identity_owner_id(snapshot):
    """Extract the owner without changing the exact top-level wire shape."""
    try:
        rows = _identity_rows(_association_rows(snapshot))
        if len(rows) != 1:
            return None
        owner = rows[0][1].get('unique_mature_moving_owner')
        return owner if _integer(owner) and owner > 0 else None
    except (ValueError, TypeError, KeyError):
        return None


def has_unresolved_identity(snapshot, expected_owner_id=None):
    """Conservative recovery check; UNKNOWN or extra ambiguity stays held."""
    if not isinstance(snapshot, dict) or snapshot.get('ready') is not True:
        return True
    tracks = snapshot.get('tracks')
    if not isinstance(tracks, list):
        return True
    source_ns = snapshot.get('source_stamp_ns')
    if not _integer(source_ns) or source_ns <= 0:
        return True
    identifiers = []
    for track in tracks:
        if (not isinstance(track, dict)
                or track.get('motion') != 'MOVING'):
            return True
        identifier = track.get('id')
        if not _integer(identifier) or identifier <= 0:
            return True
        identifiers.append(identifier)
        if (track.get('observed_ns') != source_ns
                or track.get('state_source_ns') != source_ns
                or track.get('missed') is not False
                or track.get('road_motion_conditioned') is not True
                or track.get('usable') is not True):
            return True
        if any(track.get(key) is True for key in _UNRESOLVED_TRACK_KEYS):
            return True
    if expected_owner_id is None:
        if identifiers:
            return True
    elif identifiers != [expected_owner_id]:
        return True
    try:
        rows = _association_rows(snapshot)
    except ValueError:
        return True
    for row in rows:
        kind = row.get('kind')
        if (row.get('identity_ambiguous_stop_required') is True
                or (isinstance(kind, str) and 'IDENTITY_AMBIGU' in kind)):
            return True
    return False


class IdentityHoldState:
    """Shared atomic state for callback, planner and output publishers."""
    def __init__(self, steady_time_ns=time.monotonic_ns):
        self.lock = threading.RLock()
        self._steady_time_ns = steady_time_ns
        self.activations = 0
        self.suppressed_nonempty_paths = 0
        self.clamped_positive_speeds = 0
        self.resets = 0
        self.active = False
        self.validation_required = False
        self.terminal = False
        self.restart_required = False
        self.recovery_ready = False
        self.flag = None
        self.expected_owner_id = None
        self.reason = ''
        self.clean_count = 0
        self.clean_since_ns = None
        self.last_clean_source_ns = None
        self.last_evidence_source_ns = None

    @property
    def publication_blocked(self):
        return self.active or self.validation_required

    def _clear_recovery(self):
        self.clean_count = 0
        self.clean_since_ns = None
        self.last_clean_source_ns = None
        self.recovery_ready = False

    def activate(self, flag, reason, *, terminal=False, expected_owner_id=None,
                 restart_required=False):
        with self.lock:
            preserved_reason=self.reason if self.restart_required else ''
            if not self.active:
                self.activations += 1
            self.active = True
            self.validation_required = False
            self.terminal = self.terminal or bool(terminal)
            self.restart_required = self.restart_required or bool(restart_required)
            self.flag = deepcopy(flag) if isinstance(flag, dict) else None
            source_ns=flag.get('source_ns') if isinstance(flag,dict) else None
            self.last_evidence_source_ns=(source_ns
                if _integer(source_ns) and source_ns>0 else None)
            self.expected_owner_id = (expected_owner_id
                if _integer(expected_owner_id) and expected_owner_id > 0 else None)
            self.reason = preserved_reason or str(reason)
            self._clear_recovery()

    def observe_clean(self, source_ns, snapshot, *, stationary, steady_ns=None):
        """Advance recovery and return True when normal HOLD can validate.

        Terminal active-maneuver stops collect the same proof but remain
        latched until the existing drive-disabled reset contract is used.
        """
        with self.lock:
            if not self.active:
                return False
            tracks = snapshot.get('tracks') if isinstance(snapshot,dict) else None
            if self.expected_owner_id is not None and isinstance(tracks,list):
                identifiers = [track.get('id') for track in tracks
                    if isinstance(track,dict) and _integer(track.get('id'))]
                if identifiers and identifiers != [self.expected_owner_id]:
                    # An actual split identity may later mature from UNKNOWN to
                    # MOVING.  Once observed it is reset-only; disappearance is
                    # not evidence that the physical ambiguity was resolved.
                    self.terminal = True
                    self.restart_required = True
                    self.reason = 'D_IDENTITY_EXTRA_TRACK_LATCHED'
            if (isinstance(self.flag, dict)
                    and self.flag.get('evidence_kind')
                    == HOLD_ONLY_EVIDENCE_KIND
                    and not self.restart_required):
                # This representation exists only while every source renews
                # its STOP proof.  Its disappearance is never a clean-source
                # recovery signal, even if a split ID has not matured yet.
                self.terminal = True
                self.restart_required = True
                self.reason = 'D_HOLD_ONLY_NORMALIZATION_EVIDENCE_LOST'
            if self.restart_required:
                self._clear_recovery()
                return False
            if (not stationary or not _integer(source_ns) or source_ns <= 0
                    or has_unresolved_identity(snapshot,self.expected_owner_id)):
                self._clear_recovery()
                return False
            now = self._steady_time_ns() if steady_ns is None else steady_ns
            if not _integer(now) or now < 0:
                self._clear_recovery()
                return False
            previous = (self.last_clean_source_ns if self.last_clean_source_ns is not None
                        else self.last_evidence_source_ns)
            if previous is not None and source_ns <= previous:
                if source_ns < previous:
                    self._clear_recovery()
                return False
            if previous is not None and source_ns-previous > 350_000_000:
                self.terminal=True;self.restart_required=True
                self.reason='D_IDENTITY_RECOVERY_SOURCE_GAP'
                self._clear_recovery()
                return False
            self.last_clean_source_ns = source_ns
            self.clean_count += 1
            if self.clean_since_ns is None:
                self.clean_since_ns = now
            elapsed = now - self.clean_since_ns
            if self.clean_count < 3 or elapsed < 250_000_000:
                return False
            self.recovery_ready = True
            if self.terminal:
                return False
            self.active = False
            self.validation_required = True
            self.reason = 'D_IDENTITY_RECOVERY_VALIDATION_REQUIRED'
            return True

    def release_terminal_for_reset(self):
        with self.lock:
            if (not self.active or not self.terminal or not self.recovery_ready
                    or self.restart_required):
                return False
            self.active = False
            self.terminal = False
            self.restart_required = False
            self.validation_required = True
            self.reason = 'D_IDENTITY_RESET_VALIDATION_REQUIRED'
            return True

    def finish_validation(self):
        with self.lock:
            if self.active or not self.validation_required:
                return False
            self.validation_required = False
            self.reason = ''
            self.flag = None
            self.expected_owner_id = None
            self.last_evidence_source_ns = None
            self._clear_recovery()
            return True

    def reset(self):
        with self.lock:
            self.resets += 1
            self.active = False
            self.validation_required = False
            self.terminal = False
            self.restart_required = False
            self.flag = None
            self.expected_owner_id = None
            self.last_evidence_source_ns = None
            self.reason = ''
            self._clear_recovery()

    def snapshot(self):
        with self.lock:
            elapsed = (None if self.clean_since_ns is None else
                       max(0, self._steady_time_ns() - self.clean_since_ns))
            return dict(active=self.active,
                        validation_required=self.validation_required,
                        publication_blocked=self.publication_blocked,
                        terminal=self.terminal,
                        restart_required=self.restart_required,
                        recovery_ready=self.recovery_ready,
                        reason=self.reason, flag=deepcopy(self.flag),
                        expected_owner_id=self.expected_owner_id,
                        clean_source_count=self.clean_count,
                        clean_elapsed_ms=(None if elapsed is None else elapsed/1e6),
                        last_evidence_source_ns=self.last_evidence_source_ns,
                        last_clean_source_ns=self.last_clean_source_ns,
                        activations=self.activations,
                        suppressed_nonempty_paths=self.suppressed_nonempty_paths,
                        clamped_positive_speeds=self.clamped_positive_speeds,
                        resets=self.resets)


class IdentityHoldOutputs:
    """Outermost output gate; closes the in-flight planning publication race."""
    def __init__(self, path_publisher, speed_publisher, state):
        self.state = state
        self.path = _HeldPathPublisher(path_publisher, state)
        self.speed = _HeldSpeedPublisher(speed_publisher, state)


class _HeldPathPublisher:
    def __init__(self, publisher, state):
        self.publisher = publisher
        self.state = state

    def __getattr__(self, name):
        return getattr(self.publisher, name)

    def publish(self, message):
        with self.state.lock:
            if self.state.publication_blocked and bool(getattr(message, 'poses', ())):
                self.state.suppressed_nonempty_paths += 1
                return None
            return self.publisher.publish(message)


class _HeldSpeedPublisher:
    def __init__(self, publisher, state):
        self.publisher = publisher
        self.state = state

    def __getattr__(self, name):
        return getattr(self.publisher, name)

    def publish(self, message):
        with self.state.lock:
            value = getattr(message, 'data', None)
            if (self.state.publication_blocked
                    and (not _finite_number(value) or value != 0.)):
                self.state.clamped_positive_speeds += 1
                zero = type(message)()
                zero.data = 0.
                return self.publisher.publish(zero)
            return self.publisher.publish(message)


def active_maneuver(planner):
    state = getattr(planner, 'state', None)
    return state in _ACTIVE_STATES or state == 'BLOCKED'

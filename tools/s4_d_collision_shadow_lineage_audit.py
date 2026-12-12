#!/usr/bin/env python3
"""Offline main/roof collision-shadow lineage audit for one CLOSED D trial.

This tool never creates a ROS node, publishes a command, or changes a scene.
It replays the original fixed-sensor frames, builds every same-role candidate
edge, and accepts a role lineage only when the selected edge is one-to-one in
both directions.  Object indices and nearest-neighbour choice are never used
as lineage permission.
"""
import argparse
from dataclasses import dataclass
import hashlib
import importlib
import json
import math
from pathlib import Path

import numpy as np
import yaml
from shapely.affinity import translate
from shapely.geometry import Polygon
from shapely.ops import unary_union

from edgenode_dynamic_overtake.collision_shadow import (
    MAIN, ROOF, assess_collision_shadows, prepare_collision_shadow_pair,
)
from edgenode_dynamic_overtake.component_provenance import (
    observations_from_frame_with_provenance,
)
from edgenode_dynamic_overtake.vehicle_observation import vehicle_observation
from edgenode_planning.vehicle_geometry import sonata_geometry
from s4_d_profile_tracking_replay import (
    align_filter_component_provenance, json_safe, load_inputs, make_tracker,
)


MAXIMUM_GAP_NS = 150_000_000
POSTED_SPEED_LIMIT_MPS = 30./3.6
ACCELERATION_STD_MPS2 = 1.5
REACH_POSITION_ALLOWANCE_M = .6
MINIMUM_SOURCES = 5
MINIMUM_SPAN_NS = 400_000_000


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            digest.update(block)
    return digest.hexdigest()


def _module_fingerprints():
    names = (
        'edgenode_dynamic_overtake.collision_shadow',
        'edgenode_dynamic_overtake.component_provenance',
        'edgenode_dynamic_overtake.vehicle_observation',
        'edgenode_dynamic_overtake.view_tracker',
        'edgenode_dynamic_overtake.road_kinematics',
        's4_d_profile_tracking_replay',
    )
    return {name: dict(
        path=str(Path(importlib.import_module(name).__file__).resolve()),
        sha256=sha256(importlib.import_module(name).__file__),
    ) for name in names}


def _shape(observation):
    parts = [Polygon(piece) for piece in observation.footprints]
    result = unary_union(parts)
    if (not parts or result.is_empty or not result.is_valid
            or result.area <= 0.):
        raise ValueError('invalid raw role collision shape')
    return result


def _metrics(first, second):
    intersection = float(first.intersection(second).area)
    smaller = intersection / min(first.area, second.area)
    union = first.union(second)
    return dict(
        smaller_overlap_ratio=smaller,
        intersection_area_m2=intersection,
        iou=intersection / union.area,
        hausdorff_m=float(first.hausdorff_distance(second)),
    )


@dataclass
class Candidate:
    sensor_kind: str
    planning_source_ns: int
    object_index: int
    observation: object
    fitted: object
    model: dict
    sidecar: dict
    shape: object

    def sample(self, lineage):
        component = self.sidecar['components'][0]
        intervals = [dict(axis=np.asarray(axis, dtype=float).tolist(),
                          low=float(low), high=float(high))
                     for axis, low, high in self.fitted.interval_axes]
        return dict(
            sensor_kind=self.sensor_kind,
            planning_source_ns=self.planning_source_ns,
            frame_source_ns=component['frame_source_ns'],
            frame_session_id=component['frame_session_id'],
            frame_status_seq=component['frame_status_seq'],
            frame_seq=component['frame_seq'],
            frame_status_state=component['frame_status_state'],
            frame_obstacle_digest=component['frame_obstacle_digest'],
            object_index=component['object_index'],
            footprint_indices=list(component['footprint_indices']),
            piece_sha256=list(component['piece_sha256']),
            prejoined=self.sidecar['prejoined'],
            model_length_m=4.93,
            model_width_m=2.12,
            raw_center_xy=list(map(float, self.observation.center_xy)),
            fitted_center_xy=list(map(float, self.fitted.center_xy)),
            interval_axes=intervals,
            observed_position_axes=len(self.fitted.point_axes),
            unobserved_position_intervals=len(self.fitted.interval_axes),
            raw_collision_pieces=[
                [list(map(float, point)) for point in piece]
                for piece in self.observation.footprints],
            lineage=dict(lineage),
        )


@dataclass
class SourceRecord:
    source_ns: int
    supplemental_source_ns: int
    candidates: dict
    before_tracks: dict
    tracking_snapshot: dict
    seed_components: dict | None = None
    raw_frames: dict | None = None


def build_role_candidates(frame, sensor_kind, planning_source_ns, ego,
                          tracker, before_tracks=None):
    observations, sidecars = observations_from_frame_with_provenance(
        frame, sensor_kind)
    predicted = []
    if before_tracks is None:
        filter_source = tracker.filter.source_ns
        dt = (0. if filter_source is None
              else (planning_source_ns-filter_source) / 1e9)
        rows = [dict(state=track.state, observed_ns=track.observed_ns,
                     filter_source_ns=filter_source)
                for track in tracker.filter.tracks.values()]
    else:
        rows = before_tracks.values()
    for row in rows:
        if planning_source_ns-row['observed_ns'] > tracker.filter.max_missed_ns:
            continue
        filter_source = row['filter_source_ns']
        dt = (0. if filter_source is None
              else (planning_source_ns-filter_source)/1e9)
        state = np.asarray(row['state'], dtype=float)
        predicted.append(state[:2]+dt*state[2:])
    result = []
    for observation, sidecar in zip(observations, sidecars):
        fitted, model = vehicle_observation(
            observation, ego, tracker.matcher,
            length_m=tracker.length_prior, width_m=tracker.width_prior,
            predicted_centers=predicted)
        if fitted is None:
            continue
        component = sidecar['components'][0]
        if (sidecar.get('prejoined') is not False
                or component.get('sensor_kind') != sensor_kind):
            raise ValueError('raw role provenance is not exact single-source')
        result.append(Candidate(
            sensor_kind, planning_source_ns, component['object_index'],
            observation, fitted, model, sidecar, _shape(observation)))
    return result


def transition_graph(previous, current, displacement_xy):
    """Return every strict reachability edge and both candidate degrees."""
    if not previous or not current:
        return dict(pair_evaluations=[], edges=[],
                    forward=[0]*len(previous), reverse=[0]*len(current))
    gap_ns = current[0].planning_source_ns-previous[0].planning_source_ns
    if not 0 < gap_ns <= MAXIMUM_GAP_NS:
        return dict(pair_evaluations=[], edges=[],
                    forward=[0]*len(previous), reverse=[0]*len(current))
    displacement = np.asarray(displacement_xy, dtype=float)
    if displacement.shape != (2,) or not np.isfinite(displacement).all():
        raise ValueError('invalid owner constant-velocity displacement')
    pair_evaluations = []
    edges = []
    gap_s = gap_ns/1e9
    reach_radius = (POSTED_SPEED_LIMIT_MPS*gap_s
                    + .5*ACCELERATION_STD_MPS2*gap_s**2
                    + REACH_POSITION_ALLOWANCE_M)
    for first_index, first in enumerate(previous):
        predicted = translate(first.shape, xoff=float(displacement[0]),
                              yoff=float(displacement[1]))
        for second_index, second in enumerate(current):
            if first.sensor_kind != second.sensor_kind:
                continue
            yaw_delta = abs(math.atan2(
                math.sin(second.model['native_heading_rad']
                         - first.model['native_heading_rad']),
                math.cos(second.model['native_heading_rad']
                         - first.model['native_heading_rad'])))
            direct = _metrics(first.shape, second.shape)
            shifted = _metrics(predicted, second.shape)
            raw_center_distance = float(np.linalg.norm(
                np.asarray(first.observation.center_xy, dtype=float)
                - np.asarray(second.observation.center_xy, dtype=float)))
            # This is the established Case1 physical reachability upper
            # bound.  Native link, heading, object index, nearest-neighbour,
            # overlap, and owner CV may be diagnostic fields only: using any
            # of them to discard an edge would make the uniqueness proof less
            # conservative.
            accepted = bool(raw_center_distance <= reach_radius+1e-12)
            row = dict(
                previous_index=first_index, current_index=second_index,
                previous_object_index=first.object_index,
                current_object_index=second.object_index,
                native_link=first.model.get('native_link'),
                native_heading_delta_rad=yaw_delta,
                source_gap_s=gap_s,
                physical_reach_radius_m=reach_radius,
                raw_center_distance_m=raw_center_distance,
                direct=direct, owner_cv_shifted=shifted,
                overlap_heading_link_and_owner_cv_are_diagnostic_only=True,
                accepted=accepted,
            )
            pair_evaluations.append(row)
            if accepted:
                edges.append(row)
    forward = [0]*len(previous)
    reverse = [0]*len(current)
    for edge in edges:
        forward[edge['previous_index']] += 1
        reverse[edge['current_index']] += 1
    return dict(pair_evaluations=pair_evaluations, edges=edges,
                forward=forward, reverse=reverse)


def _candidate_receipt(candidate):
    component = candidate.sidecar['components'][0]
    return dict(
        object_index=candidate.object_index,
        frame_source_ns=component['frame_source_ns'],
        frame_session_id=component['frame_session_id'],
        frame_status_seq=component['frame_status_seq'],
        frame_seq=component['frame_seq'],
        frame_obstacle_digest=component['frame_obstacle_digest'],
        footprint_indices=list(component['footprint_indices']),
        piece_sha256=list(component['piece_sha256']),
        raw_center_xy=list(map(float, candidate.observation.center_xy)),
        fitted_center_xy=list(map(float, candidate.fitted.center_xy)),
        native_link=candidate.model.get('native_link'),
        native_heading_rad=float(candidate.model['native_heading_rad']),
    )


def _transition_receipt(previous, current, displacement, graph):
    return dict(
        previous_candidates=[_candidate_receipt(row) for row in previous],
        current_candidates=[_candidate_receipt(row) for row in current],
        owner_cv_displacement_xy_m=list(map(float, displacement)),
        physical_reachability_contract=dict(
            source_gap_s=(current[0].planning_source_ns
                          - previous[0].planning_source_ns)/1e9,
            posted_speed_limit_mps=POSTED_SPEED_LIMIT_MPS,
            acceleration_std_mps2=ACCELERATION_STD_MPS2,
            position_allowance_m=REACH_POSITION_ALLOWANCE_M,
            relation=('RAW_CENTER_DISTANCE_LE_SPEED_DT_PLUS_HALF_ACCEL_DT2_'
                      'PLUS_POSITION_ALLOWANCE')),
        evaluated_pair_count=len(graph['pair_evaluations']),
        accepted_edge_count=len(graph['edges']),
        forward_degrees=list(graph['forward']),
        reverse_degrees=list(graph['reverse']),
        pair_evaluations=graph['pair_evaluations'],
    )


def _owner_displacement(record, owner_id):
    row = record.before_tracks.get(owner_id)
    if row is None:
        return None
    dt = (record.source_ns-row['filter_source_ns']) / 1e9
    if not 0. < dt <= MAXIMUM_GAP_NS/1e9:
        return None
    return np.asarray(row['state'][2:], dtype=float)*dt


def trace_role(records, sensor_kind, target_index, target_object_index,
               owner_id):
    selected = {}
    target_candidates = records[target_index].candidates[sensor_kind]
    matches = [index for index, row in enumerate(target_candidates)
               if row.object_index == target_object_index]
    if len(matches) != 1:
        raise ValueError('target role component is not unique')
    selected[target_index] = matches[0]
    transitions = []
    proofs = {}

    for current_index in range(target_index, 0, -1):
        current_selected = selected[current_index]
        displacement = _owner_displacement(records[current_index], owner_id)
        if displacement is None:
            break
        graph = transition_graph(
            records[current_index-1].candidates[sensor_kind],
            records[current_index].candidates[sensor_kind], displacement)
        receipt = _transition_receipt(
            records[current_index-1].candidates[sensor_kind],
            records[current_index].candidates[sensor_kind], displacement,
            graph)
        predecessors = [edge for edge in graph['edges']
                        if edge['current_index'] == current_selected]
        if len(predecessors) != 1:
            transitions.append(dict(direction='backward',
                previous_source_ns=records[current_index-1].source_ns,
                source_ns=records[current_index].source_ns,
                selected_reverse_degree=len(predecessors), ready=False,
                graph=receipt))
            break
        edge = predecessors[0]
        forward_degree = graph['forward'][edge['previous_index']]
        reverse_degree = graph['reverse'][edge['current_index']]
        ready = forward_degree == reverse_degree == 1
        transitions.append(dict(direction='backward',
            previous_source_ns=records[current_index-1].source_ns,
            source_ns=records[current_index].source_ns,
            selected_forward_degree=forward_degree,
            selected_reverse_degree=reverse_degree,
            all_candidate_edge_count=len(graph['edges']), edge=edge,
            graph=receipt, ready=ready))
        if not ready:
            break
        selected[current_index-1] = edge['previous_index']
        proofs[current_index] = dict(
            forward_degree=forward_degree, reverse_degree=reverse_degree,
            previous_index=edge['previous_index'],
            current_index=edge['current_index'])

    for current_index in range(target_index, len(records)-1):
        if current_index not in selected:
            break
        displacement = _owner_displacement(records[current_index+1], owner_id)
        if displacement is None:
            break
        graph = transition_graph(
            records[current_index].candidates[sensor_kind],
            records[current_index+1].candidates[sensor_kind], displacement)
        receipt = _transition_receipt(
            records[current_index].candidates[sensor_kind],
            records[current_index+1].candidates[sensor_kind], displacement,
            graph)
        successors = [edge for edge in graph['edges']
                      if edge['previous_index'] == selected[current_index]]
        if len(successors) != 1:
            transitions.append(dict(direction='forward',
                previous_source_ns=records[current_index].source_ns,
                source_ns=records[current_index+1].source_ns,
                selected_forward_degree=len(successors), ready=False,
                graph=receipt))
            break
        edge = successors[0]
        forward_degree = graph['forward'][edge['previous_index']]
        reverse_degree = graph['reverse'][edge['current_index']]
        ready = forward_degree == reverse_degree == 1
        transitions.append(dict(direction='forward',
            previous_source_ns=records[current_index].source_ns,
            source_ns=records[current_index+1].source_ns,
            selected_forward_degree=forward_degree,
            selected_reverse_degree=reverse_degree,
            all_candidate_edge_count=len(graph['edges']), edge=edge,
            graph=receipt, ready=ready))
        if not ready:
            break
        selected[current_index+1] = edge['current_index']
        proofs[current_index+1] = dict(
            forward_degree=forward_degree, reverse_degree=reverse_degree,
            previous_index=edge['previous_index'],
            current_index=edge['current_index'])
    return selected, proofs, transitions


def _lineage_samples(records, selections, proofs, sensor_kind, end_index):
    indices = [index for index in sorted(selections) if index <= end_index]
    if end_index not in selections:
        return []
    suffix = []
    for index in reversed(indices):
        if suffix and index != suffix[-1]-1:
            break
        suffix.append(index)
        if (len(suffix) >= MINIMUM_SOURCES
                and records[end_index].source_ns-records[index].source_ns
                    >= MINIMUM_SPAN_NS):
            break
    suffix.reverse()
    if (len(suffix) < MINIMUM_SOURCES
            or records[end_index].source_ns-records[suffix[0]].source_ns
               < MINIMUM_SPAN_NS):
        return []
    result = []
    for offset, index in enumerate(suffix):
        proof = proofs.get(index)
        if offset and (proof is None
                       or proof['previous_index'] != selections[suffix[offset-1]]
                       or proof['current_index'] != selections[index]):
            return []
        lineage = (dict(forward_degree=0, reverse_degree=0)
                   if proof is None else dict(
                       forward_degree=proof['forward_degree'],
                       reverse_degree=proof['reverse_degree']))
        result.append(records[index].candidates[sensor_kind][
            selections[index]].sample(lineage))
    return result


def _target_seed(tracker):
    partitions = align_filter_component_provenance(
        tracker.replay_filter_input['observations'],
        tracker.source_component_provenance)
    owners = tracker.replay_filter_input['owners']
    owned = [owner for owner in owners
             if isinstance(owner, (int, np.integer)) and owner > 0]
    if (len(owners) != len(partitions) or len(owned) != 1
            or any(owner is not None and owner not in owned
                   for owner in owners)):
        raise ValueError(
            'target does not have one exact positive owner: '
            f'owners={owners!r}, partition_count={len(partitions)}')
    owner_id = int(owned[0])
    components = {}
    anchor_rows = []
    for partition in partitions:
        sidecars = partition['source_sidecars']
        rows = [component for sidecar in sidecars
                for component in sidecar['components']]
        for row in rows:
            if row['sensor_kind'] in components:
                raise ValueError('target role component is not unique')
            components[row['sensor_kind']] = row['object_index']
            anchor_rows.append(dict(
                filter_input_index=partition['filter_input_index'],
                owner=(None if owners[partition['filter_input_index']] is None
                       else int(owners[partition['filter_input_index']])),
                sensor_kind=row['sensor_kind'],
                object_index=row['object_index'],
                frame_source_ns=row['frame_source_ns'],
                frame_session_id=row['frame_session_id'],
                frame_status_seq=row['frame_status_seq'],
                frame_seq=row['frame_seq'],
                footprint_indices=list(row['footprint_indices']),
                piece_sha256=list(row['piece_sha256']),
                exact_piece_partition=partition['exact_piece_partition'],
            ))
    if set(components) != {MAIN, ROOF}:
        raise ValueError('target lacks exact main/roof roles')
    return owner_id, components, dict(
        owners=[None if owner is None else int(owner) for owner in owners],
        partition_count=len(partitions), components=anchor_rows,
        anchor_basis=('EXACT_FILTER_INPUT_COMPONENT_PROVENANCE_NOT_'
                      'OBJECT_INDEX_NEAREST_NEIGHBOUR'))


def replay_records(trial, profile, target_source_ns, radius_ns):
    summary = json.loads((trial/'summary.json').read_text())
    if (not summary.get('rosbag_metadata_present')
            or summary.get('rosbag_exit_code') != 0):
        raise ValueError('closed successful recorder output required')
    raw_profile = yaml.safe_load(profile.read_text())
    if not isinstance(raw_profile, dict) or len(raw_profile) != 1:
        raise ValueError('one tracking node profile required')
    config = next(iter(raw_profile.values()))['ros__parameters']
    frames, online = load_inputs(trial)
    tracker = make_tracker(config)
    session = None
    records = []
    target_seed = None
    for _, value in online:
        source = value['source_stamp_ns']
        if value['tracker_session_id'] != session:
            tracker.reset();session = value['tracker_session_id']
        scene = value.get('observation_scene') or {}
        supplemental = scene.get('supplemental_source_ns')
        main = frames['main'].get(source)
        roof = frames['roof'].get(supplemental)
        rear = frames['rear'].get(supplemental)
        if main is None or roof is None or rear is None:
            continue
        keep = abs(source-target_source_ns) <= radius_ns
        before_tracks = {identifier: dict(
            state=track.state.copy(), observed_ns=track.observed_ns,
            filter_source_ns=tracker.filter.source_ns)
            for identifier, track in tracker.filter.tracks.items()}
        envelope = dict(main, d_roof_source_frame=roof,
                        d_rear_source_frame=rear)
        base = tracker.filter.measurement_var
        tracker.filter.measurement_var = base + (
            30./3.6*abs(supplemental-source)/1e9)**2
        try:
            tracker.update(envelope, value['ego_source_pose'][0])
        finally:
            tracker.filter.measurement_var = base
        if source == target_source_ns:
            target_seed = _target_seed(tracker)
        if keep:
            records.append(SourceRecord(
                source, supplemental, None, before_tracks, value,
                raw_frames={MAIN: main, ROOF: roof}))
    if target_seed is None:
        raise ValueError('target source was not replayed')
    target_indices = [index for index,row in enumerate(records)
                      if row.source_ns == target_source_ns]
    if len(target_indices) != 1:
        raise ValueError('target source record cardinality mismatch')
    # Candidate fitting is deliberately deferred until the exact tracking
    # replay is complete.  Diagnostic calls must not perturb the tracker that
    # establishes the target owner/component anchor.
    for record in records:
        ego = record.tracking_snapshot['ego_source_pose'][0]
        record.candidates = {
            kind: build_role_candidates(
                record.raw_frames[kind], kind, record.source_ns, ego, tracker,
                before_tracks=record.before_tracks)
            for kind in (MAIN, ROOF)
        }
        record.raw_frames = None
    return config, records, target_indices[0], target_seed


def _path_sample(trial, target_source_ns):
    summary = json.loads((trial/'summary.json').read_text())
    started = summary['drive_started_ros_ns']
    candidates = []
    with (trial/'samples-finalized.jsonl').open() as stream:
        for line in stream:
            row = json.loads(line)
            tracking = row.get('values', {}).get('/dynamic_tracking/tracks')
            if (not isinstance(tracking, dict)
                    or tracking.get('source_stamp_ns') != target_source_ns
                    or not row.get('local_path_points')):
                continue
            age = row.get('ages_s', {}).get('/planning/local_path')
            if not isinstance(age, (int, float)) or not math.isfinite(age):
                continue
            candidates.append((age, row))
    if not candidates:
        raise ValueError('no target-source path sample')
    row = min(candidates, key=lambda value:value[0])[1]
    now_ns = started+round(row['t']*1e9)
    ego = row['values']['/ego_vehicle_status']
    return dict(
        t=row['t'], now_ns=now_ns,
        source_age_s=(now_ns-target_source_ns)/1e9,
        local_path_age_s=row['ages_s']['/planning/local_path'],
        points=row['local_path_points'], pose=row['values']['pose'],
        actual_speed_kmh=ego['speed_kmh'],
        target_speed_kmh=row['values']['/planning/target_speed'],
    )


def _model_receipt(samples, shadow=None):
    """Expose the exact OLS rows and bounded hidden-center generators."""
    if not samples:
        return dict(ready=False, reason='D_COLLISION_SHADOW_WARMUP')
    sources = np.asarray([row['planning_source_ns'] for row in samples],
                         dtype=np.int64)
    centers = np.asarray([row['raw_center_xy'] for row in samples],
                         dtype=float)
    fitted = np.asarray([row['fitted_center_xy'] for row in samples],
                        dtype=float)
    times = (sources-sources[0]).astype(float)/1e9
    centered_time = times-times.mean()
    denominator = float(centered_time@centered_time)
    velocity = centered_time@(centers-centers.mean(axis=0))/denominator
    intercept = centers.mean(axis=0)-times.mean()*velocity
    residuals = centers-(intercept+times[:, None]*velocity)
    interval_rows = []
    support_radii = []
    for sample, raw_center, fitted_center in zip(samples, centers, fitted):
        radius = float(np.linalg.norm(raw_center-fitted_center))
        intervals = sample['interval_axes']
        for interval in intervals:
            axis = np.asarray(interval['axis'], dtype=float)
            projection = float(fitted_center@axis)
            radius = max(radius,
                         float(np.linalg.norm(raw_center-fitted_center))
                         + abs(float(interval['low'])-projection),
                         float(np.linalg.norm(raw_center-fitted_center))
                         + abs(float(interval['high'])-projection))
        support_radii.append(radius)
        interval_rows.append(dict(
            source_ns=sample['planning_source_ns'],
            observed_position_axes=sample['observed_position_axes'],
            unobserved_position_intervals=(
                sample['unobserved_position_intervals']),
            fitted_center_xy=sample['fitted_center_xy'],
            raw_center_xy=sample['raw_center_xy'],
            interval_axes=intervals,
            center_support_radius_m=radius,
        ))
    receipt = dict(
        ready=True,
        sources=list(map(int, sources)),
        relative_source_times_s=times.tolist(),
        centered_source_times_s=centered_time.tolist(),
        ols_denominator_s2=denominator,
        raw_centers_xy_m=centers.tolist(),
        ols_intercept_xy_m=intercept.tolist(),
        ols_source_velocity_xy_mps=velocity.tolist(),
        ols_residual_norms_m=np.linalg.norm(residuals, axis=1).tolist(),
        maximum_ols_residual_m=float(np.max(np.linalg.norm(
            residuals, axis=1))),
        hidden_center_intervals=interval_rows,
        maximum_hidden_center_support_radius_m=max(support_radii),
        sample_contracts=samples,
    )
    if shadow is not None:
        receipt['prepared_shadow'] = dict(
            center_xy=list(shadow.center_xy),
            source_velocity_xy_mps=list(shadow.source_velocity_xy_mps),
            velocity_xy_mps=list(shadow.velocity_xy_mps),
            position_sigma_m=shadow.position_sigma_m,
            velocity_sigma_mps=shadow.velocity_sigma_mps,
            velocity_support_mps=shadow.velocity_support_mps,
            maximum_fit_residual_m=shadow.maximum_fit_residual_m,
            maximum_center_support_radius_m=(
                shadow.maximum_center_support_radius_m),
            raw_support_radius_m=shadow.raw_support_radius_m,
            time_basis=shadow.time_basis,
            time_models=[list(row) for row in shadow.time_models],
            lineage_digest=shadow.lineage_digest,
            contract_digest=shadow.contract_digest,
        )
    return receipt


def _ready_intervals(prepared_rows, target_index):
    intervals = []
    current = []
    for row in prepared_rows:
        adjacent = (current and row['record_index']
                    == current[-1]['record_index']+1)
        if row['ready'] and (not current or adjacent):
            current.append(row)
            continue
        if current:
            intervals.append(current)
            current = []
        if row['ready']:
            current = [row]
    if current:
        intervals.append(current)
    receipts = [dict(
        first_source_ns=rows[0]['source_ns'],
        last_source_ns=rows[-1]['source_ns'],
        source_count=len(rows),
        sources=[row['source_ns'] for row in rows],
        contains_target=any(row['record_index'] == target_index for row in rows),
    ) for rows in intervals]
    target = next((row for row in receipts if row['contains_target']), None)
    return receipts, target


def audit(trial, profile, target_source_ns, radius_ns=6_000_000_000,
          audit_speed_kmh=20.):
    config, records, target_index, (owner_id, components,
                                    target_anchor) = replay_records(
        trial, profile, target_source_ns, radius_ns)
    selections = {}
    proofs = {}
    transition_rows = {}
    for sensor_kind in (MAIN, ROOF):
        selected, role_proofs, transitions = trace_role(
            records, sensor_kind, target_index, components[sensor_kind],
            owner_id)
        selections[sensor_kind] = selected
        proofs[sensor_kind] = role_proofs
        transition_rows[sensor_kind] = transitions
    aligned = sorted(set(selections[MAIN]) & set(selections[ROOF]))
    prepared_rows = []
    prepared_by_index = {}
    for index in aligned:
        main_samples = _lineage_samples(
            records, selections[MAIN], proofs[MAIN], MAIN, index)
        roof_samples = _lineage_samples(
            records, selections[ROOF], proofs[ROOF], ROOF, index)
        if ([row['planning_source_ns'] for row in main_samples]
                != [row['planning_source_ns'] for row in roof_samples]):
            prepared = dict(ready=False,
                            reason='D_COLLISION_SHADOW_PAIR_MISMATCH')
        elif not main_samples:
            prepared = dict(ready=False, reason='D_COLLISION_SHADOW_WARMUP')
        else:
            prepared = prepare_collision_shadow_pair(
                owner_id, main_samples, roof_samples,
                kinematic_time=records[index].tracking_snapshot.get(
                    'kinematic_time'))
        row = dict(record_index=index, source_ns=records[index].source_ns,
                   window_sources=[sample['planning_source_ns']
                                   for sample in main_samples],
                   ready=prepared['ready'], reason=prepared['reason'])
        if prepared['ready']:
            row['shadows'] = [dict(
                hypothesis_kind=shadow.hypothesis_kind,
                sources=list(shadow.sources),
                source_velocity_xy_mps=list(shadow.source_velocity_xy_mps),
                velocity_xy_mps=list(shadow.velocity_xy_mps),
                position_sigma_m=shadow.position_sigma_m,
                velocity_sigma_mps=shadow.velocity_sigma_mps,
                velocity_support_mps=shadow.velocity_support_mps,
                maximum_fit_residual_m=shadow.maximum_fit_residual_m,
                maximum_center_support_radius_m=(
                    shadow.maximum_center_support_radius_m),
                raw_support_radius_m=shadow.raw_support_radius_m,
                time_basis=shadow.time_basis,
                time_models=[list(model) for model in shadow.time_models],
                lineage_digest=shadow.lineage_digest,
                contract_digest=shadow.contract_digest,
            ) for shadow in prepared['shadows']]
            prepared_by_index[index] = prepared
        prepared_rows.append(row)
    target_prepared = prepared_by_index.get(target_index)
    target_main_samples = _lineage_samples(
        records, selections[MAIN], proofs[MAIN], MAIN, target_index)
    target_roof_samples = _lineage_samples(
        records, selections[ROOF], proofs[ROOF], ROOF, target_index)
    path = _path_sample(trial, target_source_ns)
    if target_prepared is None:
        path_audit = dict(ready=False,
                          reason='D_COLLISION_SHADOW_TARGET_NOT_READY')
        actual_path_audit = dict(ready=False,
            reason='D_COLLISION_SHADOW_TARGET_NOT_READY')
    else:
        path_audit = assess_collision_shadows(
            path['points'], path['pose'], audit_speed_kmh,
            target_prepared['shadows'], sonata_geometry(),
            now_ns=path['now_ns'], source_ns=target_source_ns,
            horizon_s=2.3, margin_m=.4,
            minimum_speed_kmh=min(path['actual_speed_kmh'], audit_speed_kmh))
        actual_path_audit = assess_collision_shadows(
            path['points'], path['pose'], path['actual_speed_kmh'],
            target_prepared['shadows'], sonata_geometry(),
            now_ns=path['now_ns'], source_ns=target_source_ns,
            horizon_s=2.3, margin_m=.4,
            minimum_speed_kmh=path['actual_speed_kmh'])
    ready_sources = [row['source_ns'] for row in prepared_rows if row['ready']]
    intervals, target_interval = _ready_intervals(prepared_rows, target_index)
    before_ready = [source for source in ready_sources
                    if source <= target_source_ns]
    after_ready = [source for source in ready_sources
                   if source >= target_source_ns]
    strictly_after_ready = [source for source in ready_sources
                            if source > target_source_ns]
    selected_rows = {}
    for sensor_kind in (MAIN, ROOF):
        selected_rows[sensor_kind] = [dict(
            source_ns=records[index].source_ns,
            object_index=records[index].candidates[sensor_kind][
                selections[sensor_kind][index]].object_index,
            candidate_count=len(records[index].candidates[sensor_kind]))
            for index in sorted(selections[sensor_kind])]
    target_shadows = ({shadow.hypothesis_kind: shadow
                       for shadow in target_prepared['shadows']}
                      if target_prepared is not None else {})
    all_transition_rows = [row for rows in transition_rows.values()
                           for row in rows]
    evaluated_pair_count = sum(
        row['graph']['evaluated_pair_count'] for row in all_transition_rows)
    accepted_edge_count = sum(
        row['graph']['accepted_edge_count'] for row in all_transition_rows)
    graph_one_to_one = all(
        all(degree <= 1 for degree in row['graph']['forward_degrees'])
        and all(degree <= 1 for degree in row['graph']['reverse_degrees'])
        for row in all_transition_rows)
    selected_one_to_one = all(
        row['ready']
        and row.get('selected_forward_degree') == 1
        and row.get('selected_reverse_degree') == 1
        for row in all_transition_rows)
    fingerprint_paths = (
        trial/'summary.json', trial/'samples-finalized.jsonl',
        trial/'bag'/'metadata.yaml',
        trial/'native-bag-byte-verification.json',
        trial/'native-sqlite-byte-verification.jsonl', profile,
    )
    result = dict(
        schema='S4_D_COLLISION_SHADOW_LINEAGE_AUDIT_V2',
        scope=('OFFLINE_CLOSED_ORIGINAL_MAIN_ROOF_SOURCES_NO_ROS_NODE_'
               'NO_COMMAND_NO_SCENE_CHANGE_NO_DRIVING_PERMISSION'),
        trial=str(trial), profile=str(profile),
        audit_tool=dict(path=str(Path(__file__).resolve()),
                        sha256=sha256(__file__)),
        imported_module_fingerprints=_module_fingerprints(),
        input_fingerprints={str(path): dict(
            size_bytes=path.stat().st_size, sha256=sha256(path))
            for path in fingerprint_paths},
        trial_summary_sha256=sha256(trial/'summary.json'),
        profile_sha256=sha256(profile), target_source_ns=target_source_ns,
        owner_id=owner_id, target_object_indices=components,
        target_component_anchor=target_anchor,
        bidirectional_reachability_proof=dict(
            transition_count=len(all_transition_rows),
            evaluated_candidate_pair_count=evaluated_pair_count,
            accepted_edge_count=accepted_edge_count,
            every_candidate_pair_evaluated=(evaluated_pair_count == sum(
                len(row['graph']['previous_candidates'])
                * len(row['graph']['current_candidates'])
                for row in all_transition_rows)),
            every_accepted_graph_degree_at_most_one=graph_one_to_one,
            every_selected_transition_exactly_one_to_one=(
                selected_one_to_one),
            object_index_used_only_for_exact_target_provenance_anchor=True,
            nearest_neighbour_selection_used=False,
        ),
        fixed_contract=dict(
            maximum_gap_ns=MAXIMUM_GAP_NS,
            physical_reachability_formula=(
                '30_KMH_TIMES_DT_PLUS_HALF_1.5_MPS2_TIMES_DT_SQUARED_'
                'PLUS_0.6_M'),
            posted_speed_limit_mps=POSTED_SPEED_LIMIT_MPS,
            acceleration_std_mps2=ACCELERATION_STD_MPS2,
            reach_position_allowance_m=REACH_POSITION_ALLOWANCE_M,
            object_index_nearest_native_link_heading_overlap_and_owner_cv=(
                'DIAGNOSTIC_ONLY_NOT_EDGE_PERMISSION'),
            minimum_sources=MINIMUM_SOURCES,
            minimum_span_ns=MINIMUM_SPAN_NS,
            body_length_m=4.93, body_width_m=2.12,
            collision_shadow_acceleration_std_mps2=1.5,
            timed_horizon_s=2.3, timed_step_s=.1,
            minimum_timed_margin_m=.4,
            identity_permission=False, motion_permission=False),
        selected_lineages=selected_rows,
        transitions=transition_rows,
        aligned_selected_source_count=len(aligned),
        prepared_sources=prepared_rows,
        first_ready_source_ns=(ready_sources[0] if ready_sources else None),
        first_ready_source_at_or_before_target_ns=(
            before_ready[0] if before_ready else None),
        last_ready_source_at_or_before_target_ns=(
            before_ready[-1] if before_ready else None),
        first_ready_source_at_or_after_target_ns=(
            after_ready[0] if after_ready else None),
        first_ready_source_strictly_after_target_ns=(
            strictly_after_ready[0] if strictly_after_ready else None),
        ready_source_count=len(ready_sources),
        consecutive_ready_intervals=intervals,
        target_consecutive_ready_interval=target_interval,
        target_ready=target_source_ns in ready_sources,
        target_kinematic_time_evidence=records[
            target_index].tracking_snapshot.get('kinematic_time'),
        target_lineage_model_evidence={
            MAIN: _model_receipt(
                target_main_samples, target_shadows.get(MAIN)),
            ROOF: _model_receipt(
                target_roof_samples, target_shadows.get(ROOF)),
        },
        path_sample={key:value for key,value in path.items()
                     if key != 'points'},
        path_point_count=len(path['points']),
        conservative_audit_speed_kmh=audit_speed_kmh,
        target_path_audit_contract=dict(
            horizon_s=2.3, step_s=.1, minimum_margin_m=.4,
            source_ns=target_source_ns, now_ns=path['now_ns']),
        target_path_audits=dict(
            actual_to_conservative_speed_envelope=path_audit,
            actual_speed_only=actual_path_audit),
        production_application_authorized=False,
        reproduction=dict(
            requires_closed_trial=True,
            creates_ros_node=False, publishes_control=False,
            command=(
                'python3 tools/s4_d_collision_shadow_lineage_audit.py '
                f'{trial} --profile {profile} '
                f'--target-source-ns {target_source_ns} '
                '--output OUTPUT.json')),
    )
    return json_safe(result)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('trial', type=Path)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--target-source-ns', type=int, required=True)
    parser.add_argument('--target-radius-ns', type=int,
                        default=6_000_000_000)
    parser.add_argument('--audit-speed-kmh', type=float, default=20.)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    result = audit(args.trial, args.profile, args.target_source_ns,
                   args.target_radius_ns, args.audit_speed_kmh)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print(json.dumps(dict(
        target_ready=result['target_ready'],
        first_ready_source_ns=result['first_ready_source_ns'],
        ready_source_count=result['ready_source_count'],
        target_path_audits=result['target_path_audits']), indent=2))


if __name__ == '__main__':
    main()

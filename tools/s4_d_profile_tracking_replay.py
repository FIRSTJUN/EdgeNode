#!/usr/bin/env python3
"""Replay a CLOSED D trial with the exact recorded tracking profile.

This is an offline diagnostic.  It never creates a ROS node, publishes a
command, changes a scene, or grants driving permission.  The recorded
``/dynamic_tracking/tracks`` stream supplies only the source sequence and the
source-paired localization pose which the live tracker used.  Every obstacle
measurement is rebuilt from the three original recorded LiDAR frame topics.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import yaml

from s4_failure_forensics import messages
from edgenode_dynamic_tracking.tracker import TrafficTracker
from edgenode_dynamic_overtake.exact_native_projection import (
    enable as enable_exact_projection,
    nearest_native,
)
from edgenode_dynamic_overtake.fixed_sensor_calibration import sensor_profiles
from edgenode_dynamic_overtake.component_provenance import (
    BASIS as COMPONENT_PROVENANCE_BASIS,
    piece_sha256,
)
from edgenode_dynamic_overtake.road_kinematics import RoadObstacleTracking
from edgenode_dynamic_overtake.source_association import BASIS as ASSOCIATION_BASIS
from edgenode_dynamic_overtake.view_tracker import ViewConsistentTracker


FRAME_TOPICS = {
    '/perception/lidar_frame': 'main',
    '/perception/roof_front_lidar_frame': 'roof',
    '/perception/rear_lidar_frame': 'rear',
}

TRACKING_MODULES = (
    'view_tracker', 'surface_join', 'component_provenance',
    'duplicate_partial_surface', 'contained_partial_support',
    'source_body_measurement', 'road_kinematics', 'source_association',
    'prior_owned_view',
)


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def json_safe(value):
    """Return a detached JSON value without weakening finite-number checks."""
    def encode(row):
        if isinstance(row, np.ndarray):
            return row.tolist()
        if isinstance(row, np.generic):
            return row.item()
        raise TypeError(f'non-JSON replay evidence type: {type(row).__name__}')
    return json.loads(json.dumps(value, allow_nan=False, default=encode))


def align_filter_component_provenance(observations, source_sidecars):
    """Partition exact raw sidecars onto the final filter observations."""
    if source_sidecars is None:
        return None
    if not isinstance(source_sidecars, (list, tuple)):
        raise ValueError('replay component provenance must be a sequence')
    rows = []
    for filter_index, observation in enumerate(observations):
        desired = tuple(piece_sha256(piece) for piece in observation.footprints)
        if not desired or len(desired) != len(set(desired)):
            raise ValueError('filter observation pieces must be nonempty unique')
        desired_set = set(desired)
        matches = []
        covered = set()
        for source_index, sidecar in enumerate(source_sidecars):
            if (not isinstance(sidecar, dict)
                    or sidecar.get('basis') != COMPONENT_PROVENANCE_BASIS
                    or not isinstance(sidecar.get('components'), (list, tuple))):
                raise ValueError('invalid replay source component provenance')
            digests = tuple(digest for component in sidecar['components']
                            for digest in component.get('piece_sha256', ()))
            digest_set = set(digests)
            if (not digests or len(digests) != len(digest_set)
                    or not digest_set <= desired_set):
                continue
            if covered & digest_set:
                raise ValueError('component provenance overlaps filter pieces')
            matches.append(dict(source_observation_index=source_index,
                                sidecar=json_safe(sidecar)))
            covered.update(digest_set)
        if covered != desired_set:
            raise ValueError('component provenance does not cover filter input')
        rows.append(dict(
            filter_input_index=filter_index,
            footprint_piece_sha256=list(desired),
            source_observation_indices=[row['source_observation_index']
                                        for row in matches],
            source_sidecars=[row['sidecar'] for row in matches],
            exact_piece_partition=True,
        ))
    return rows


def observation_json(value, *, include_footprints=False):
    result = dict(
        center_xy=list(map(float, value.center_xy)),
        surface_center_xy=(None if value.surface_center_xy is None
                           else list(map(float, value.surface_center_xy))),
        model_length_m=value.model_length_m,
        model_width_m=value.model_width_m,
        point_axes=[np.asarray(v, dtype=float).tolist()
                    for v in getattr(value, 'point_axes', ())],
        interval_axes=[dict(axis=np.asarray(axis, dtype=float).tolist(),
                            low=float(low), high=float(high))
                       for axis, low, high in getattr(value, 'interval_axes', ())],
        raw_collision_piece_count=len(value.footprints),
    )
    if include_footprints:
        result['footprints'] = [[list(map(float, point)) for point in piece]
                                for piece in value.footprints]
    return result


def track_json(track):
    return dict(
        id=track.identifier,
        state=list(map(float, track.state)),
        covariance=np.asarray(track.covariance, dtype=float).tolist(),
        first_ns=track.first_ns,
        observed_ns=track.observed_ns,
        frames=track.frames,
        motion=track.motion,
        motion_sigma_mps=(None if not math.isfinite(track.motion_sigma)
                          else float(track.motion_sigma)),
        observation=observation_json(track.observation),
    )


def filter_json(value):
    tracks = {}
    for key, track in value.tracks.items():
        row = track_json(track)
        row.update(
            identifier=track.identifier,
            history=[[ns, list(map(float, position))]
                     for ns, position in track.history],
            motion_velocity=list(map(float, track.motion_velocity)),
            motion_sigma=(None if not math.isfinite(track.motion_sigma)
                          else float(track.motion_sigma)),
            motion_history_variances=[[ns, float(variance)] for ns, variance in
                                      getattr(track, 'motion_history_variances', ())],
            axis_motion_evidence=getattr(track, 'axis_motion_evidence', None),
            observation=observation_json(track.observation,
                                         include_footprints=True),
        )
        row.pop('id')
        row.pop('motion')
        row.pop('motion_sigma_mps')
        tracks[str(key)] = row
    histories = {}
    for key, row in value.axis_histories.items():
        histories[str(key)] = dict(
            axis=np.asarray(row['axis'], dtype=float).tolist(),
            rows=[[ns, float(position), float(bound)]
                  for ns, position, bound in row['rows']],
        )
    return dict(
        measurement_var=float(value.measurement_var),
        acceleration_var=float(value.acceleration_var),
        lateral_var=float(value.lateral_var),
        max_missed_ns=value.max_missed_ns,
        source_ns=value.source_ns,
        _next_id=value._next_id,
        process_modes={str(key): bool(enabled)
                       for key, enabled in value.process_modes.items()},
        axis_histories=histories,
        tracks=tracks,
    )


def make_tracker(config):
    base = TrafficTracker(
        config['mgeo_dir'],
        measurement_std_m=config['measurement_std_m'],
        acceleration_std_mps2=config['acceleration_std_mps2'],
        max_missed_s=config['max_missed_sec'],
        vehicle_length_prior_m=config['vehicle_length_prior_m'],
        vehicle_width_prior_m=config['vehicle_width_prior_m'],
        hdmap_dir=config['hdmap_dir'],
    )
    tracker = ViewConsistentTracker.from_existing(base)
    if config.get('d_exact_native_segment_projection'):
        enable_exact_projection(tracker.matcher)
    tracker.rear_roi_max_x_m = config['d_rear_tracking_roi_max_x_m']
    tracker.rear_edge_margin_m = config['d_rear_tracking_edge_margin_m']
    tracker.rear_sensor_offset_x_m = sensor_profiles()['roof']['offset_x_m']

    def heading(center):
        row = nearest_native(tracker.matcher, center)
        return math.radians(row[1]) if row is not None and row[0] <= 2.2 else None

    tracker.filter = RoadObstacleTracking(
        config['measurement_std_m'], config['acceleration_std_mps2'],
        config['max_missed_sec'], heading_provider=heading)
    enabled = config.get('d_source_support_association') == ASSOCIATION_BASIS
    tracker.source_support_association = enabled
    tracker.filter.source_support_association = enabled
    tracker.identity_ambiguity_hold_enabled = enabled

    original_update = tracker.filter.update

    def capture_update(source_ns, observations, *, source_owners=None):
        tracker.replay_filter_before = filter_json(tracker.filter)
        tracker.replay_filter_input = dict(
            source_ns=source_ns,
            observations=list(observations),
            owners=(None if source_owners is None else list(source_owners)),
        )
        return original_update(source_ns, observations,
                               source_owners=source_owners)

    tracker.filter.update = capture_update
    return tracker


def load_inputs(trial):
    topics = tuple(FRAME_TOPICS) + ('/dynamic_tracking/tracks',)
    frames = {name: {} for name in FRAME_TOPICS.values()}
    online = []
    last = None
    for topic, receipt_ns, message in messages(trial, topics, 0, 2**63-1):
        value = json.loads(message.data)
        if topic in FRAME_TOPICS:
            if value.get('status', {}).get('state', '').startswith('READY_'):
                frames[FRAME_TOPICS[topic]][value['status']['source_stamp_ns']] = value
            continue
        source = value.get('source_stamp_ns')
        if not value.get('ready') or type(source) is not int or source == last:
            continue
        last = source
        online.append((receipt_ns, value))
    return frames, online


def replay(trial, profile, output, target_source, target_radius,
           diagnostic_context=None):
    if output.exists():
        raise FileExistsError(output)
    summary = json.loads((trial / 'summary.json').read_text())
    if not summary.get('rosbag_metadata_present') or summary.get('rosbag_exit_code') != 0:
        raise ValueError('closed successful recorder output required')
    raw_profile = yaml.safe_load(profile.read_text())
    if len(raw_profile) != 1:
        raise ValueError('one tracking node profile required')
    config = next(iter(raw_profile.values()))['ros__parameters']
    if config.get('d_source_support_association') != ASSOCIATION_BASIS:
        raise ValueError('R4 source support association profile required')
    frames, online = load_inputs(trial)
    tracker = make_tracker(config)
    session = None
    replayed = []
    missing = []
    exact_id_matches = 0
    exact_state_matches = 0
    target_detail = None
    target_neighborhood = []
    for receipt_ns, value in online:
        source = value['source_stamp_ns']
        if value['tracker_session_id'] != session:
            tracker.reset()
            session = value['tracker_session_id']
        scene = value.get('observation_scene') or {}
        supplemental = scene.get('supplemental_source_ns')
        main = frames['main'].get(source)
        roof = frames['roof'].get(supplemental)
        rear = frames['rear'].get(supplemental)
        if main is None or roof is None or rear is None:
            missing.append(dict(source_ns=source, supplemental_source_ns=supplemental,
                                main=main is not None, roof=roof is not None,
                                rear=rear is not None))
            continue
        envelope = dict(main, d_roof_source_frame=roof, d_rear_source_frame=rear)
        base_variance = tracker.filter.measurement_var
        tracker.filter.measurement_var = base_variance + (
            30. / 3.6 * abs(supplemental-source) / 1e9) ** 2
        try:
            tracks = tracker.update(envelope, value['ego_source_pose'][0])
        finally:
            tracker.filter.measurement_var = base_variance
        online_tracks = value['tracks']
        online_ids = [row['id'] for row in online_tracks]
        replay_ids = [row.identifier for row in tracks]
        ids_equal = online_ids == replay_ids
        exact_id_matches += ids_equal
        online_states = {row['id']: np.asarray(row['center_xy'] + row['velocity_xy_mps'])
                         for row in online_tracks}
        replay_states = {row.identifier: np.asarray(row.state) for row in tracks}
        common = sorted(online_states.keys() & replay_states.keys())
        maximum_state_delta = max((float(np.max(np.abs(
            online_states[key]-replay_states[key]))) for key in common), default=None)
        states_equal = (ids_equal and
                        ((not online_ids and not replay_ids) or
                         (maximum_state_delta is not None and
                          maximum_state_delta <= 1e-9)))
        exact_state_matches += states_equal
        row = dict(
            receipt_ns=receipt_ns,
            source_ns=source,
            supplemental_source_ns=supplemental,
            session_id=session,
            online_ids=online_ids,
            replay_ids=replay_ids,
            ids_equal=ids_equal,
            maximum_common_state_abs_delta=maximum_state_delta,
            exact_states_equal=states_equal,
            online_tracks=[dict(id=t['id'], frames=t['frames'],
                                observed_ns=t['observed_ns'], usable=t['usable'],
                                visibility=t['visibility'], center_xy=t['center_xy'],
                                velocity_xy_mps=t['velocity_xy_mps'])
                           for t in online_tracks],
            replay_tracks=[track_json(t) for t in tracks],
        )
        replayed.append(row)
        if abs(source-target_source) <= target_radius:
            detail = dict(row)
            detail.update(
                ego_source_pose=value['ego_source_pose'][0],
                online_observation_models=value.get('observation_models', []),
                replay_observation_models=tracker.observation_models,
                replay_source_component_provenance=json_safe(getattr(
                    tracker, 'source_component_provenance', None)),
                replay_filter_input_component_provenance=
                    align_filter_component_provenance(
                        tracker.replay_filter_input['observations'],
                        getattr(tracker, 'source_component_provenance', None)),
                replay_source_association_evidence=tracker.source_association_evidence,
                replay_filter_source_part_associations=
                    tracker.filter.source_part_associations,
                replay_filter_input=dict(
                    source_ns=tracker.replay_filter_input['source_ns'],
                    owners=tracker.replay_filter_input['owners'],
                    observations=[observation_json(o, include_footprints=True)
                                  for o in tracker.replay_filter_input['observations']],
                ),
                replay_filter_before=tracker.replay_filter_before,
                main_status=main['status'], roof_status=roof['status'],
                rear_status=rear['status'],
            )
            target_neighborhood.append(detail)
            if source == target_source:
                target_detail = detail
    if target_detail is None:
        raise ValueError('target source was not replayed exactly')
    module_files = {}
    for module in TRACKING_MODULES:
        imported = __import__('edgenode_dynamic_overtake.' + module,
                              fromlist=['__file__'])
        module_files[str(Path(imported.__file__).resolve())] = sha256(imported.__file__)
    result = dict(
        scope=('OFFLINE_CLOSED_R4_EXACT_PROFILE_THREE_ORIGINAL_LIDAR_SOURCES_'
               'NO_ROS_NODE_NO_COMMAND_NO_SCENE_CHANGE_NO_DRIVING_PERMISSION'),
        replay_tool_sha256=sha256(__file__),
        diagnostic_context=diagnostic_context,
        trial=str(trial), profile=str(profile), profile_sha256=sha256(profile),
        imported_module_sha256=module_files,
        target_source_ns=target_source,
        online_unique_ready_sources=len(online),
        replayed_sources=len(replayed), missing_sources=missing,
        exact_id_sequence_matches=exact_id_matches,
        exact_state_matches_1e_9=exact_state_matches,
        all_id_sequences_exact=(exact_id_matches == len(replayed)),
        all_states_exact_1e_9=(exact_state_matches == len(replayed)),
        target=target_detail, target_neighborhood=target_neighborhood,
        rows=replayed,
    )
    output.write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial', type=Path)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--target-source-ns', type=int, required=True)
    parser.add_argument('--target-radius-ns', type=int, default=0)
    args = parser.parse_args()
    result = replay(args.trial, args.profile, args.output,
                    args.target_source_ns, args.target_radius_ns)
    print(json.dumps({key: value for key, value in result.items()
                      if key not in ('rows', 'target')}, indent=2))
    print(json.dumps(dict(target_online_ids=result['target']['online_ids'],
                          target_replay_ids=result['target']['replay_ids'],
                          target_maximum_common_state_abs_delta=
                          result['target']['maximum_common_state_abs_delta']),
                     indent=2))


if __name__ == '__main__':
    main()

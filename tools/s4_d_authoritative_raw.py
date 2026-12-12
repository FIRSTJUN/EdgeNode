#!/usr/bin/env python3
"""Fail-closed contract for D bags that keep raw LiDAR in the ray CAS only.

The default trial format still records both PointCloud2 topics in rosbag.  This
module supports an explicit D-only capture profile where those two large
messages are omitted from rosbag *only* after the independent ray observer has
proved that it is preserving both original CDR streams.  Pointer/status,
Planning, Tracking, Ego and Control topics remain in rosbag.
"""
import json
import os
from pathlib import Path

import yaml


OMITTED_RAW_TOPICS = ('/lidar/points', '/lidar_rear/points')
GROUPS = {
    'rear': 'raw_cloud_cdr_files',
    'main': 'main_raw_cloud_cdr_files',
}
POINTER_TOPICS = {
    'rear': '/dynamic_overtake/rear_raw_cloud',
    'main': '/dynamic_overtake/paired_main_raw_cloud',
}
LIVE_STATUS = 'authoritative-raw-live.json'
PROFILE = 'D_RAY_AUTHORITATIVE_RAW_V1'
REPRESENTATIONS = ('native_cas', 'exact_files')
MINIMUM_PREARM_POINTER_COVERAGE_S = .7


def _endpoint_gid(value):
    """Return a JSON-safe endpoint identifier without weakening identity checks."""
    if value is None:
        return None
    if isinstance(value, bytes):
        return value.hex()
    try:
        return bytes(value).hex()
    except (TypeError, ValueError):
        return str(value)


def validate_recorder_subscriptions(information, recorder_node_name,
                                    reliable_policy=None):
    """Prove the owned recorder has one RELIABLE reader for both pointers.

    ``information`` is a mapping from topic name to TopicEndpointInfo rows.
    The recorder is launched with a unique node name, so an unrelated bag or
    the trial observer cannot satisfy this admission gate.
    """
    if not recorder_node_name or recorder_node_name.startswith('/'):
        raise ValueError('Recorder node name must be a nonempty relative ROS name')
    proof = {}
    for role, topic in POINTER_TOPICS.items():
        matches = [row for row in information.get(topic, ())
                   if getattr(row, 'node_name', None) == recorder_node_name]
        if len(matches) != 1:
            raise ValueError(f'Owned recorder subscription unavailable: {role}')
        endpoint = matches[0]
        reliability = getattr(getattr(endpoint, 'qos_profile', None),
                              'reliability', None)
        if reliable_policy is not None:
            reliable = reliability == reliable_policy
        else:
            reliable = getattr(reliability, 'name', None) == 'RELIABLE'
        if not reliable:
            raise ValueError(f'Owned recorder pointer subscription is not RELIABLE: {role}')
        proof[role] = dict(topic=topic, node_name=recorder_node_name,
                           node_namespace=getattr(endpoint, 'node_namespace', None),
                           endpoint_gid=_endpoint_gid(getattr(endpoint, 'endpoint_gid', None)),
                           reliability='RELIABLE')
    return dict(success=True, recorder_node_name=recorder_node_name,
                subscriptions=proof)


def validate_prearm_pointer_coverage(records, now_ns,
                                     minimum_coverage_s=MINIMUM_PREARM_POINTER_COVERAGE_S,
                                     maximum_latest_age_s=.6):
    """Require post-match pointer receipt and source spans before drive arm.

    Records must be cleared immediately after the owned recorder subscriptions
    are proven.  Therefore both spans describe evidence produced while that
    recorder was already matched, rather than historical data queued in the
    trial observer.  The unchanged closed audit remains authoritative after
    shutdown and still requires every drive-window source pointer.
    """
    if (type(now_ns) is not int or now_ns <= 0 or
            not 0 < minimum_coverage_s or not 0 < maximum_latest_age_s):
        raise ValueError('Invalid pre-arm pointer coverage bounds')
    proof = {}
    for role in GROUPS:
        rows = list(records.get(role, ()))
        if len(rows) < 2:
            raise ValueError(f'Insufficient post-match pointer records: {role}')
        sources = {}
        previous_source = None
        previous_receipt = None
        for row in rows:
            source = row.get('source_ns')
            receipt = row.get('receipt_ros_ns')
            sha = row.get('sha256')
            size = row.get('bytes')
            if (type(source) is not int or source <= 0 or
                    type(receipt) is not int or receipt <= 0 or
                    not isinstance(sha, str) or len(sha) != 64 or
                    type(size) is not int or size <= 0):
                raise ValueError(f'Invalid original CDR pointer record: {role}')
            key = (sha, size)
            if source in sources and sources[source] != key:
                raise ValueError(f'Conflicting original CDR pointer record: {role}')
            sources[source] = key
            if previous_source is not None and source < previous_source:
                raise ValueError(f'Regressing original CDR pointer source: {role}')
            if previous_receipt is not None and receipt < previous_receipt:
                raise ValueError(f'Regressing original CDR pointer receipt: {role}')
            previous_source, previous_receipt = source, receipt
        unique_sources = sorted(sources)
        source_span = (unique_sources[-1] - unique_sources[0]) / 1e9
        receipt_span = (rows[-1]['receipt_ros_ns'] - rows[0]['receipt_ros_ns']) / 1e9
        latest_age = (now_ns - unique_sources[-1]) / 1e9
        if source_span < minimum_coverage_s or receipt_span < minimum_coverage_s:
            raise ValueError(f'Post-match pointer coverage shorter than minimum: {role}')
        if not -.05 <= latest_age <= maximum_latest_age_s:
            raise ValueError(f'Post-match pointer source is stale: {role}')
        proof[role] = dict(records=len(rows), unique_sources=len(unique_sources),
                           first_source_ns=unique_sources[0],
                           latest_source_ns=unique_sources[-1],
                           source_span_s=source_span, receipt_span_s=receipt_span,
                           latest_source_age_s=latest_age)
    return dict(success=True, minimum_coverage_s=minimum_coverage_s,
                maximum_latest_age_s=maximum_latest_age_s, coverage=proof)


def select_bag_topics(topics, enabled=False):
    """Return an ordered topic list; changing the default is forbidden."""
    values = list(topics)
    if len(values) != len(set(values)):
        raise ValueError('Duplicate rosbag topic')
    if not enabled:
        return values
    missing = [topic for topic in OMITTED_RAW_TOPICS if topic not in values]
    if missing:
        raise ValueError('Authoritative-raw profile expected raw topics: ' + ','.join(missing))
    selected = [topic for topic in values if topic not in OMITTED_RAW_TOPICS]
    if any(topic in selected for topic in OMITTED_RAW_TOPICS):
        raise AssertionError('Raw PointCloud2 topic was not removed')
    return selected


def _status_value(records, errors, written_ns, representation):
    if representation not in REPRESENTATIONS:
        raise ValueError('Unknown authoritative raw representation')
    groups = {}
    for role, name in GROUPS.items():
        rows = records.get(name, [])
        latest = max(rows, key=lambda row: row['source_ns']) if rows else None
        groups[role] = dict(records=len(rows), latest=latest)
    return dict(profile=PROFILE, representation=representation,
                written_ns=written_ns, groups=groups,
                errors=list(errors), raw_pointcloud_rosbag_copy_required=False)


def write_live_status(directory, records, errors, written_ns, representation):
    """Atomically expose only recorder-owned observations for pre-arm admission."""
    directory = Path(directory)
    target = directory / LIVE_STATUS
    pending = target.with_suffix('.pending')
    value = _status_value(records, errors, written_ns, representation)
    with pending.open('w') as stream:
        json.dump(value, stream, separators=(',', ':'))
        stream.flush()
        os.fsync(stream.fileno())
    pending.replace(target)
    return value


def _verify_record(directory, manifest, record):
    from s4_d_cas_evidence import read_source
    from edgenode_dynamic_overtake.raw_cloud_transport import source_stamp
    data = read_source(directory, manifest, record)
    if source_stamp(data) != record['source_ns']:
        raise ValueError('Original CDR source timestamp mismatch')
    return data


def validate_live_status(directory, now_ns, maximum_age_s=.6, expected_representation=None):
    """Require fresh, byte-verifiable original CDR from both fixed LiDARs."""
    directory = Path(directory)
    value = json.loads((directory / LIVE_STATUS).read_text())
    representation = value.get('representation')
    if (value.get('profile') != PROFILE or representation not in REPRESENTATIONS
            or value.get('errors') or
            (expected_representation is not None and representation != expected_representation)):
        raise ValueError('Authoritative raw recorder status is not healthy')
    ages = {}
    # A live status record has the same CAS row schema as the final manifest.
    manifest = ({'storage_format': 'D_EXACT_SOURCE_CAS_ZSTD_V1'}
                if representation == 'native_cas' else {})
    for role in GROUPS:
        group = value.get('groups', {}).get(role, {})
        record = group.get('latest')
        if group.get('records', 0) < 1 or not record:
            raise ValueError('Missing live original CDR stream: ' + role)
        _verify_record(directory, manifest, record)
        age = (now_ns - record['source_ns']) / 1e9
        if not -.05 <= age <= maximum_age_s:
            raise ValueError('Stale live original CDR stream: ' + role)
        ages[role] = age
    return dict(success=True, profile=PROFILE, representation=representation,
                maximum_age_s=maximum_age_s,
                source_age_s=ages,
                records={role: value['groups'][role]['records'] for role in GROUPS},
                omitted_rosbag_topics=list(OMITTED_RAW_TOPICS))


def _metadata_counts(bag):
    value = yaml.safe_load((Path(bag) / 'metadata.yaml').read_text())
    rows = value['rosbag2_bagfile_information']['topics_with_message_count']
    return {row['topic_metadata']['name']: row['message_count'] for row in rows}


def _prearm_abort_proof(summary):
    """Prove that a missing drive start means a disabled pre-arm abort.

    A pre-arm failure has no drive window by construction.  Do not silently
    reinterpret an incomplete driven-trial summary as such: the departure
    gate, every tracking permission sample, the final parameter state and the
    actuator-supervised stop must all independently say that motion remained
    disabled.
    """
    departure = summary.get('post_setup_departure_admission') or {}
    permission = summary.get('prearming_tracking_motion_permission') or {}
    rows = permission.get('rows')
    parameters = summary.get('final_parameters') or {}
    stop = summary.get('actual_ack_supervised_stop') or {}
    error = summary.get('error')
    if (departure.get('physical_motion_disabled') is not True or
            permission.get('success') is not False or
            not isinstance(rows, list) or len(rows) < 2 or
            parameters.get('enable_drive') is not False or
            summary.get('final_stop_confirmed') is not True or
            stop.get('success') is not True or
            not isinstance(error, str) or
            'while vehicle remained disabled' not in error):
        raise ValueError('Missing drive start without proven disabled pre-arm abort')
    for row in rows:
        command = row.get('command') or {}
        if (row.get('physical_zero') is not True or
                row.get('drive_status') != 'DISABLED' or
                command.get('accel') != 0.0 or command.get('steer') != 0.0 or
                not isinstance(command.get('brake'), (int, float)) or
                command['brake'] < .6):
            raise ValueError('Pre-arm abort contains a motion-enabled sample')
    return dict(success=True, scope='DISABLED_PREARM_ABORT_NO_DRIVE_WINDOW',
                samples=len(rows), physical_motion_disabled=True,
                drive_started=False, final_stop_confirmed=True)


def audit_closed_capture(trial, summary=None):
    """Verify every recorded pointer and every drive-window CDR after close.

    This is deliberately independent of the online Planning result.  It reads
    the closed bag's reliable pointer topics, the final CAS manifest and every
    unique original CDR blob.  Any gap makes the trial non-qualifying.
    """
    trial = Path(trial)
    summary = (dict(summary) if summary is not None else
               json.loads((trial / 'summary.json').read_text()))
    if summary.get('rosbag_exit_code') != 0 or summary.get('ray_source_archive_exit_code') != 0:
        raise ValueError('Recorders did not close successfully')
    start = summary.get('drive_started_ros_ns')
    prearm_abort = None
    if start is None:
        prearm_abort = _prearm_abort_proof(summary)
    elif type(start) is not int or start <= 0:
        raise ValueError('Invalid drive start timestamp')
    stop = summary.get('supervisor_stop_requested_ros_ns')
    if type(stop) is not int or stop <= 0 or (start is not None and stop < start):
        raise ValueError('Invalid supervisor stop timestamp')
    archive = trial / 'ray-source-archive'
    manifest = json.loads((archive / 'manifest.json').read_text())
    storage = manifest.get('storage_format')
    if storage == 'D_EXACT_SOURCE_CAS_ZSTD_V1':
        representation = 'native_cas'
    elif storage is None and manifest.get('scope') == 'EXACT_ATOMIC_TRANSPORT_BYTES_PRESERVED_BY_READ_ONLY_TRIAL_OBSERVER':
        representation = 'exact_files'
    else:
        raise ValueError('Final original CDR manifest representation is unsupported')
    if manifest.get('errors'):
        raise ValueError('Final original CDR manifest is not healthy')

    preserved = {}
    verified_blobs = set()
    logical_records = {}
    for role, group_name in GROUPS.items():
        logical_records[role] = len(manifest.get(group_name, []))
        sources = preserved[role] = {}
        for record in manifest.get(group_name, []):
            key = (record['source_ns'], record['sha256'], record['bytes'])
            prior = sources.get(record['source_ns'])
            if prior is not None and prior != key:
                raise ValueError('One source stamp has conflicting original CDR bytes')
            sources[record['source_ns']] = key
            blob_key = ((record.get('blob') or record['path']), record.get('blob_sha256'),
                        record['sha256'], record['bytes'], record['source_ns'])
            if blob_key not in verified_blobs:
                _verify_record(archive, manifest, record)
                verified_blobs.add(blob_key)

    from s4_failure_forensics import messages
    topics = ('/dynamic_overtake/rear_raw_cloud',
              '/dynamic_overtake/paired_main_raw_cloud')
    pointer_topics = {topics[0]: 'rear', topics[1]: 'main'}
    pointers = {role: {} for role in GROUPS}
    for topic, _, message in messages(trial, topics, 0, 2**63 - 1):
        role = pointer_topics[topic]
        reference = json.loads(message.data)
        key = (reference['source_ns'], reference['sha256'], reference['bytes'])
        if preserved[role].get(reference['source_ns']) != key:
            raise ValueError('Bag pointer has no byte-identical preserved CDR: ' + role)
        prior = pointers[role].get(reference['source_ns'])
        if prior is not None and prior != key:
            raise ValueError('Bag pointer changed for one source stamp: ' + role)
        pointers[role][reference['source_ns']] = key

    coverage = {}
    for role in GROUPS:
        if prearm_abort is None:
            first, last = start - 600_000_000, stop + 600_000_000
            window = {source for source in preserved[role] if first <= source <= last}
            missing = sorted(window - set(pointers[role]))
            if missing:
                raise ValueError(f'{role} drive-window CDR sources absent from closed bag pointers')
            if len(window) < 10 or len(pointers[role]) < 10:
                raise ValueError('Insufficient authoritative raw source coverage: ' + role)
            coverage[role] = dict(logical_records=logical_records[role],
                                  unique_preserved_sources=len(preserved[role]),
                                  bag_pointer_sources=len(pointers[role]),
                                  drive_window_sources=len(window), missing_sources=0)
        else:
            all_sources = sorted(pointers[role])
            # Recorder shutdown and scene restoration occur after the
            # supervisor requests the disabled stop.  Those later pointers
            # remain byte-audited above, but they are not part of the pre-arm
            # continuity window (the driven-trial contract likewise ends at
            # stop + 600 ms).
            sources = [source for source in all_sources
                       if source <= stop + 600_000_000]
            if len(sources) < 10:
                raise ValueError('Insufficient pre-arm authoritative raw coverage: ' + role)
            span_s = (sources[-1] - sources[0]) / 1e9
            gaps = [(right - left) / 1e9 for left, right in zip(sources, sources[1:])]
            latest_to_stop_s = (stop - sources[-1]) / 1e9
            if (span_s < MINIMUM_PREARM_POINTER_COVERAGE_S or
                    max(gaps, default=float('inf')) > .35 or
                    not -.6 <= latest_to_stop_s <= .6):
                raise ValueError('Discontinuous or stale pre-arm raw coverage: ' + role)
            coverage[role] = dict(logical_records=logical_records[role],
                                  unique_preserved_sources=len(preserved[role]),
                                  bag_pointer_sources=len(all_sources),
                                  drive_window_sources=0, prearm_pointer_sources=len(sources),
                                  post_stop_pointer_sources=len(all_sources) - len(sources),
                                  prearm_pointer_span_s=span_s,
                                  maximum_pointer_gap_s=max(gaps),
                                  latest_source_to_stop_s=latest_to_stop_s,
                                  missing_sources=0)

    counts = _metadata_counts(trial / 'bag')
    accidentally_recorded = {topic: counts.get(topic, 0) for topic in OMITTED_RAW_TOPICS
                             if counts.get(topic, 0)}
    if accidentally_recorded:
        raise ValueError('Raw PointCloud2 unexpectedly duplicated in rosbag')
    scope = ('CLOSED_RELIABLE_POINTERS_TO_BYTE_VERIFIED_EXACT_ORIGINAL_CDR_CAS'
             if prearm_abort is None else
             'CLOSED_DISABLED_PREARM_POINTERS_TO_BYTE_VERIFIED_EXACT_ORIGINAL_CDR_CAS')
    return dict(success=True, profile=PROFILE, representation=representation,
                scope=scope, prearm_abort=prearm_abort,
                omitted_rosbag_topics=list(OMITTED_RAW_TOPICS),
                omitted_topic_message_counts={topic: counts.get(topic, 0)
                                              for topic in OMITTED_RAW_TOPICS},
                coverage=coverage, verified_unique_cdr_artifacts=len(verified_blobs),
                safety_topics_unchanged=True)

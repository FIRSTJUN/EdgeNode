import json
import struct
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

TOOLS = Path(__file__).resolve().parents[1]
PACKAGE = Path(__file__).resolve().parents[2] / 'ros2_ws/src/edgenode_dynamic_overtake'
sys.path[:0] = [str(TOOLS), str(PACKAGE)]

import s4_d_authoritative_raw as authoritative
import s4_d_cas_evidence as cas
from s4_d_ray_archive import RayArchive


def test_d_runtime_profile_disables_only_noncontract_debug_clouds():
    root = TOOLS.parent
    value = lambda name: yaml.safe_load(
        (root / f'config/{name}/perception.yaml').read_text()
    )['lidar_obstacle_node']['ros__parameters']['publish_debug_clouds']
    assert value('s4_d') is False
    # The D-only load reduction must not alter the completed profiles.
    assert {name: value(name) for name in ('s4_a', 's4_b', 's4_c', 's4_v61')} == {
        's4_a': True, 's4_b': True, 's4_c': True, 's4_v61': True}


def cdr(source_ns):
    sec, nsec = divmod(source_ns, 1_000_000_000)
    # source_stamp only needs the real CDR encapsulation and Header stamp.
    return b'\x00\x01\x00\x00' + struct.pack('<iI', sec, nsec) + b'original-cdr'


def record(root, source_ns, path, representation='native_cas'):
    data = cdr(source_ns)
    if representation == 'native_cas':
        row = cas.put(root, data)
        row.update(path=path, source_ns=source_ns)
    else:
        target = root / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
        import hashlib
        row = dict(path=path, source_ns=source_ns,
                   sha256=hashlib.sha256(data).hexdigest(), bytes=len(data))
    return row


def test_default_topics_are_byte_for_byte_unchanged_and_opt_in_removes_only_raw():
    topics = ['/status', '/lidar/points', '/pointer', '/lidar_rear/points', '/control']
    assert authoritative.select_bag_topics(topics) == topics
    assert authoritative.select_bag_topics(topics, True) == ['/status', '/pointer', '/control']
    with pytest.raises(ValueError, match='expected raw topics'):
        authoritative.select_bag_topics(['/lidar/points'], True)
    with pytest.raises(ValueError, match='Duplicate'):
        authoritative.select_bag_topics(['/status', '/status'], True)


def test_live_admission_requires_fresh_byte_verified_both_streams(tmp_path):
    root = tmp_path / 'ray-source-archive'
    root.mkdir()
    now = 1_800_000_000_000_000_000
    records = dict(files=[], raw_cloud_cdr_files=[record(root, now - 100_000_000, 'rear/a.cdr')],
                   main_raw_cloud_cdr_files=[record(root, now - 90_000_000, 'main/a.cdr')])
    authoritative.write_live_status(root, records, [], now, 'native_cas')
    result = authoritative.validate_live_status(root, now)
    assert result['success'] and result['source_age_s'] == {'rear': .1, 'main': .09}

    authoritative.write_live_status(root, dict(records, main_raw_cloud_cdr_files=[]), [], now, 'native_cas')
    with pytest.raises(ValueError, match='Missing live'):
        authoritative.validate_live_status(root, now)
    authoritative.write_live_status(root, records, [], now, 'native_cas')
    (root / records['raw_cloud_cdr_files'][0]['blob']).write_bytes(b'corrupt')
    with pytest.raises(ValueError, match='archive hash'):
        authoritative.validate_live_status(root, now)


def test_live_admission_supports_exact_files_without_live_compression(tmp_path):
    root = tmp_path / 'ray-source-archive'
    root.mkdir()
    now = 1_800_000_000_000_000_000
    records = dict(files=[],
                   raw_cloud_cdr_files=[record(root, now - 100_000_000, 'rear/a.cdr', 'exact_files')],
                   main_raw_cloud_cdr_files=[record(root, now - 90_000_000, 'main/a.cdr', 'exact_files')])
    authoritative.write_live_status(root, records, [], now, 'exact_files')
    result = authoritative.validate_live_status(root, now, expected_representation='exact_files')
    assert result['success'] and result['representation'] == 'exact_files'
    with pytest.raises(ValueError, match='not healthy'):
        authoritative.validate_live_status(root, now, expected_representation='native_cas')


def endpoint(name, reliability='RELIABLE', gid=b'gid'):
    return SimpleNamespace(node_name=name, node_namespace='/', endpoint_gid=gid,
                           qos_profile=SimpleNamespace(
                               reliability=SimpleNamespace(name=reliability)))


def pointer(source_ns, receipt_ns, marker='a'):
    return dict(source_ns=source_ns, receipt_ros_ns=receipt_ns,
                sha256=marker * 64, bytes=1234)


def test_owned_recorder_requires_both_uniquely_named_reliable_pointer_readers():
    name = 's4_d_bag_owned_test'
    information = {
        topic: [endpoint('unrelated'), endpoint(name, gid=role.encode())]
        for role, topic in authoritative.POINTER_TOPICS.items()}
    result = authoritative.validate_recorder_subscriptions(information, name)
    assert result['success']
    assert set(result['subscriptions']) == {'rear', 'main'}
    assert all(row['reliability'] == 'RELIABLE'
               for row in result['subscriptions'].values())

    missing = dict(information)
    missing[authoritative.POINTER_TOPICS['main']] = [endpoint('unrelated')]
    with pytest.raises(ValueError, match='unavailable: main'):
        authoritative.validate_recorder_subscriptions(missing, name)
    best_effort = dict(information)
    best_effort[authoritative.POINTER_TOPICS['rear']] = [endpoint(name, 'BEST_EFFORT')]
    with pytest.raises(ValueError, match='not RELIABLE: rear'):
        authoritative.validate_recorder_subscriptions(best_effort, name)


def test_prearm_pointer_coverage_requires_post_match_source_and_receipt_spans():
    base = 1_800_000_000_000_000_000
    records = {role: [pointer(base + index * 100_000_000,
                              base + 20_000_000 + index * 100_000_000,
                              'a' if role == 'rear' else 'b')
                      for index in range(8)]
               for role in authoritative.GROUPS}
    result = authoritative.validate_prearm_pointer_coverage(records,
                                                             base + 750_000_000)
    assert result['success']
    assert result['minimum_coverage_s'] == .7
    assert all(value['source_span_s'] == .7 and value['receipt_span_s'] == .7
               for value in result['coverage'].values())

    short = {role: rows[:-1] for role, rows in records.items()}
    with pytest.raises(ValueError, match='shorter than minimum'):
        authoritative.validate_prearm_pointer_coverage(short, base + 750_000_000)
    stale = {role: list(rows) for role, rows in records.items()}
    with pytest.raises(ValueError, match='source is stale'):
        authoritative.validate_prearm_pointer_coverage(stale, base + 1_400_000_000)
    conflict = {role: list(rows) for role, rows in records.items()}
    conflict['main'].insert(1, dict(conflict['main'][0], sha256='c' * 64,
                                    receipt_ros_ns=base + 30_000_000))
    with pytest.raises(ValueError, match='Conflicting'):
        authoritative.validate_prearm_pointer_coverage(conflict, base + 750_000_000)


def test_exact_file_observer_hardlinks_complete_immutable_cdr_and_ledgers_it(tmp_path):
    root = tmp_path / 'ray-source-archive'
    observer = RayArchive(root, compact=False, require_authoritative_raw=True)
    source_ns = 1_800_000_000_000_000_000
    source = tmp_path / 'transport/source.cdr'
    source.parent.mkdir()
    source.write_bytes(cdr(source_ns))
    destination = root / 'raw-cloud-cdr/receiver/source.cdr'
    observer.save(source, destination, 'raw_cloud_cdr_files')
    row = observer.records['raw_cloud_cdr_files'][0]
    assert row['source_ns'] == source_ns and destination.read_bytes() == source.read_bytes()
    assert destination.stat().st_ino == source.stat().st_ino
    source.unlink()
    assert destination.read_bytes() == cdr(source_ns)


def closed_fixture(tmp_path, monkeypatch, missing_pointer=False, raw_bag_count=0,
                   representation='native_cas'):
    trial = tmp_path / 'trial'
    archive = trial / 'ray-source-archive'
    bag = trial / 'bag'
    archive.mkdir(parents=True)
    bag.mkdir()
    start = 1_800_000_000_000_000_000
    sources = [start + index * 100_000_000 for index in range(12)]
    rows = {'files': [], 'raw_cloud_cdr_files': [], 'main_raw_cloud_cdr_files': [],
            'errors': []}
    if representation == 'native_cas':
        rows['storage_format'] = cas.FORMAT
    else:
        rows['scope'] = 'EXACT_ATOMIC_TRANSPORT_BYTES_PRESERVED_BY_READ_ONLY_TRIAL_OBSERVER'
    pointers = []
    for role, group in authoritative.GROUPS.items():
        for index, source in enumerate(sources):
            row = record(archive, source, f'{role}/{source}.cdr', representation)
            rows[group].append(row)
            if not (missing_pointer and role == 'rear' and index == 5):
                topic = ('/dynamic_overtake/rear_raw_cloud' if role == 'rear'
                         else '/dynamic_overtake/paired_main_raw_cloud')
                ref = {key: row[key] for key in ('source_ns', 'sha256', 'bytes')}
                pointers.append((topic, source, SimpleNamespace(data=json.dumps(ref))))
    (archive / 'manifest.json').write_text(json.dumps(rows))
    summary = dict(rosbag_exit_code=0, ray_source_archive_exit_code=0,
                   drive_started_ros_ns=start,
                   supervisor_stop_requested_ros_ns=sources[-1])
    metadata = {'rosbag2_bagfile_information': {'topics_with_message_count': [
        {'topic_metadata': {'name': '/dynamic_overtake/rear_raw_cloud'}, 'message_count': 12},
        {'topic_metadata': {'name': '/dynamic_overtake/paired_main_raw_cloud'}, 'message_count': 12},
        {'topic_metadata': {'name': '/lidar/points'}, 'message_count': raw_bag_count},
    ]}}
    (bag / 'metadata.yaml').write_text(yaml.safe_dump(metadata))
    import s4_failure_forensics
    monkeypatch.setattr(s4_failure_forensics, 'messages',
                        lambda *args, **kwargs: iter(pointers))
    return trial, summary


def test_closed_audit_proves_pointer_to_cdr_coverage_and_raw_bag_absence(tmp_path, monkeypatch):
    trial, summary = closed_fixture(tmp_path, monkeypatch)
    result = authoritative.audit_closed_capture(trial, summary)
    assert result['success'] and result['verified_unique_cdr_artifacts'] == 12
    assert sum(value['logical_records'] for value in result['coverage'].values()) == 24
    assert result['omitted_topic_message_counts'] == {
        '/lidar/points': 0, '/lidar_rear/points': 0}
    assert all(value['missing_sources'] == 0 for value in result['coverage'].values())


def test_closed_audit_accepts_post_closed_sha_verified_exact_files(tmp_path, monkeypatch):
    trial, summary = closed_fixture(tmp_path, monkeypatch, representation='exact_files')
    result = authoritative.audit_closed_capture(trial, summary)
    assert result['success'] and result['representation'] == 'exact_files'
    assert result['verified_unique_cdr_artifacts'] == 24


def test_closed_audit_handles_only_proven_disabled_prearm_abort(tmp_path, monkeypatch):
    trial, summary = closed_fixture(tmp_path, monkeypatch)
    summary.pop('drive_started_ros_ns')
    summary.update(
        error='D tracking motion permission failed while vehicle remained disabled',
        post_setup_departure_admission=dict(physical_motion_disabled=True),
        prearming_tracking_motion_permission=dict(success=False, rows=[
            dict(physical_zero=True, drive_status='DISABLED',
                 command=dict(accel=0.0, brake=.65, steer=0.0)),
            dict(physical_zero=True, drive_status='DISABLED',
                 command=dict(accel=0.0, brake=.65, steer=0.0)),
        ]),
        final_parameters=dict(enable_drive=False), final_stop_confirmed=True,
        actual_ack_supervised_stop=dict(success=True))

    result = authoritative.audit_closed_capture(trial, summary)

    assert result['success']
    assert result['prearm_abort']['scope'] == 'DISABLED_PREARM_ABORT_NO_DRIVE_WINDOW'
    assert all(row['drive_window_sources'] == 0 and row['prearm_pointer_sources'] == 12
               for row in result['coverage'].values())


def test_closed_audit_rejects_missing_drive_start_without_complete_disabled_proof(
        tmp_path, monkeypatch):
    trial, summary = closed_fixture(tmp_path, monkeypatch)
    summary.pop('drive_started_ros_ns')
    with pytest.raises(ValueError, match='proven disabled pre-arm abort'):
        authoritative.audit_closed_capture(trial, summary)


def test_closed_audit_fails_on_pointer_gap_or_accidental_duplicate_raw(tmp_path, monkeypatch):
    trial, summary = closed_fixture(tmp_path, monkeypatch, missing_pointer=True)
    with pytest.raises(ValueError, match='absent from closed bag pointers'):
        authoritative.audit_closed_capture(trial, summary)

    other = tmp_path / 'other'
    other.mkdir()
    trial, summary = closed_fixture(other, monkeypatch, raw_bag_count=1)
    with pytest.raises(ValueError, match='unexpectedly duplicated'):
        authoritative.audit_closed_capture(trial, summary)

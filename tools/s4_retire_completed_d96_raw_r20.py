#!/usr/bin/env python3
"""Retire only the completed D96 bag and four ray/CDR payload roots.

The D96 failure has been fully reduced, its byte-identical detector change was
validated by the preserved D97 shadow reports, and D97 subsequently completed
ENTRY -> HOLD -> RETURN -> NORMAL in actual MORAI.  This tool never selects a
JSON/YAML/log, canonical sample, runtime source, route, map, model or source
file.  It never signals a process.

``--dry-run`` performs every hash, SQLite, successor, reference and open-file
check without writing.  ``--apply`` first writes a durable PREPARED receipt,
then fsyncs one journal record for every exact-file unlink, and finally writes
the immutable completion receipt.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import sqlite3
import stat
import subprocess
import time


WORKSPACE = Path("/workspace")
DATA_ROOT = WORKSPACE / "local_data/s4_d_fixed_sensor_20261120"
D96_ROOT = (
    DATA_ROOT / "d96_follow_geometry_refresh_r1/"
    "d96_native_fixed_start5_npc25_k5_pass20_r1"
)
D97_R1 = DATA_ROOT / "d97_ground_neighbors_r1"
D97_R2 = DATA_ROOT / "d97_ground_neighbors_r2"
D97_SUCCESS = D97_R2 / "d97_native_fixed_start5_npc25_k5_pass20_r2"
R20_ROOT = (
    DATA_ROOT / "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124/bounded_past_pose_r20_20261124"
)
RETIREMENT_ROOT = WORKSPACE / "local_data/experiment_retirement_20261124"
RECEIPT = RETIREMENT_ROOT / "d96-completed-raw-retirement-r20.json"
PREPARED = RETIREMENT_ROOT / "d96-completed-raw-retirement-r20.prepared.json"
JOURNAL = RETIREMENT_ROOT / "d96-completed-raw-retirement-r20.deleted.jsonl"
AUTHORIZATION = (
    WORKSPACE / "local_data/experiment_retirement_20261123/user-authorization.json"
)
FIXED_SENSOR = WORKSPACE / "config/s4_d/user_fixed_sensors_20261120.json"
DDS_PROFILE = WORKSPACE / "config/s4_d/dds_udp_only_8m.xml"
D96_PROFILE = WORKSPACE / "config/s4_d/planning_follow_refresh_d96.yaml"

SCOPE = "COMPLETED_D96_BAG_AND_FOUR_RAY_PAYLOAD_ROOTS_ONLY_R20_20261124"
CONFIRMATION = SCOPE
EXPECTED_COUNT = 1_719
EXPECTED_LOGICAL_BYTES = 3_806_783_508
EXPECTED_ALLOCATED_BYTES = 3_811_540_992
EXPECTED_PATH_LIST_SHA256 = (
    "11e21f524d6167d18be292c5c5f2de8d7c34ed2d3e3803a28a171c4b1703b419"
)
EXPECTED_BAG_SHA256 = (
    "6faf9599ca4476bc48f4afb46bc696a544f4a690c9c12efdb5f09145e5d3826b"
)
EXPECTED_AUTHORIZATION_SHA256 = (
    "58f6f7d0c198a551c3c5206bbcb0b004811f1e99c7d58e995e17d2cc4d973d29"
)
EXPECTED_FIXED_SENSOR_SHA256 = (
    "d626c84ab53a4991b5a17317abf2b4815f0e3af81c2f857d2dabaabc537eb4f5"
)
EXPECTED_DDS_SHA256 = (
    "23eed805dd513cd098bf48dd4c5d4942b651af455401720129c2f439d44a5ee1"
)
EXPECTED_D96_PROFILE_SHA256 = (
    "f0e3ca2f2dd9658c622d157ecde3b4620023f7f35514ad825cdf040acc439dc2"
)
EXPECTED_R20_FROZEN_PIN_SHA256 = (
    "b117b5ac412693b8d5746cd37ce273646e7b4cd429db0d23dfabeab3469a593b"
)
EXPECTED_R20_FROZEN_RECEIPT_SHA256 = (
    "79157f1045dcbd41c02a4a2da1a591c0749c69b1373a5cb051d933292a5ff868"
)

RAY_ROOTS = (
    D96_ROOT / "ray-source-archive/7a5e7e9aee7f49e7a23d8a83505b6979",
    D96_ROOT / "ray-source-archive/main-raw-cloud-cdr",
    D96_ROOT / "ray-source-archive/raw-cloud-cdr/22c906a760cd4bf18d5d8454bf304aed",
    D96_ROOT / "ray-source-archive/raw-cloud-cdr/aea7eb10b1be4ee18aeb504988902067",
)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while block := stream.read(8 * 1024 * 1024):
            digest.update(block)
    return digest.hexdigest()


def load_object(path: Path) -> dict:
    value = json.loads(path.read_text(encoding="utf-8"))
    assert isinstance(value, dict), path
    return value


def regular_file(path: Path) -> os.stat_result:
    assert path.is_absolute(), path
    assert path.is_file() and not path.is_symlink(), path
    assert path.resolve() == path, path
    info = path.stat()
    assert stat.S_ISREG(info.st_mode), path
    return info


def proof(path: Path, *, digest: str | None = None) -> dict:
    info = regular_file(path)
    return {
        "path": str(path),
        "bytes": info.st_size,
        "allocated_bytes": info.st_blocks * 512,
        "sha256": digest if digest is not None else sha256(path),
        "device": info.st_dev,
        "inode": info.st_ino,
        "nlink": info.st_nlink,
        "mtime_ns": info.st_mtime_ns,
        "mode": stat.S_IMODE(info.st_mode),
    }


def validate_authorization() -> dict:
    assert sha256(AUTHORIZATION) == EXPECTED_AUTHORIZATION_SHA256
    value = load_object(AUTHORIZATION)
    assert value["used_data_delete_allowed"] is True
    assert value["unresolved_unique_data_delete_allowed"] is False
    assert value["morai_termination_or_restart_authorized"] is False
    assert Path(value["project_root"]) == WORKSPACE
    assert Path(value["allowed_data_root"]) == DATA_ROOT
    return proof(AUTHORIZATION, digest=EXPECTED_AUTHORIZATION_SHA256)


def candidate_paths() -> tuple[list[Path], dict]:
    bag = D96_ROOT / "bag/bag_0.db3"
    assert regular_file(bag).st_nlink == 1
    assert all(root.is_dir() and not root.is_symlink() for root in RAY_ROOTS)
    ray = sorted(
        (path for root in RAY_ROOTS for path in root.rglob("*") if path.is_file()),
        key=str,
    )
    selected = sorted([bag] + ray, key=str)
    listing = "".join(f"{path}\n" for path in selected).encode("utf-8")
    assert len(selected) == EXPECTED_COUNT
    assert len(selected) == len(set(selected))
    assert hashlib.sha256(listing).hexdigest() == EXPECTED_PATH_LIST_SHA256
    assert sum(path.stat().st_size for path in selected) == EXPECTED_LOGICAL_BYTES
    assert sum(path.stat().st_blocks * 512 for path in selected) == EXPECTED_ALLOCATED_BYTES
    return selected, {
        "bag_files": 1,
        "ray_files": len(ray),
        "ray_roots": [str(root) for root in RAY_ROOTS],
    }


def validate_exact_selection(paths: list[Path]) -> None:
    selected = set(paths)
    assert len(paths) == EXPECTED_COUNT and len(selected) == EXPECTED_COUNT
    identities = set()
    for path in paths:
        info = regular_file(path)
        assert path.is_relative_to(D96_ROOT)
        assert path.is_relative_to(DATA_ROOT)
        assert path.suffix not in (".json", ".yaml", ".py", ".log", ".gz")
        assert path.name not in (
            "samples.jsonl", "samples-finalized.jsonl", "samples-stream.jsonl"
        )
        assert info.st_nlink == 1, path
        identity = (info.st_dev, info.st_ino)
        assert identity not in identities, path
        identities.add(identity)
    assert D96_ROOT / "bag/bag_0.db3" in selected
    assert D96_ROOT / "bag/metadata.yaml" not in selected
    assert D96_ROOT / "ray-source-archive/manifest.json" not in selected


def validate_closed_d96() -> dict:
    summary = load_object(D96_ROOT / "summary.json")
    assert summary["error"] == "D trial reached an emergency stop"
    assert summary["phases"] == ["NORMAL", "AVOID_ENTRY", "AVOID_HOLD", "RETURN"]
    assert summary["stop_confirmed"] is True
    assert summary["final_stop_confirmed"] is True
    assert summary["restored"] is True
    assert summary["rosbag_exit_code"] == 0
    assert summary["ray_source_archive_exit_code"] == 0
    assert summary["rosbag_metadata_present"] is True
    assert summary["saved_route_unchanged"] is True
    actuator = summary["actual_actuator_after_stop"]
    assert actuator["vehicle_state"]["brake"] >= 0.79
    speed = sum(value * value for value in actuator["velocity"].values()) ** .5
    assert speed < .01

    bag = D96_ROOT / "bag/bag_0.db3"
    assert sha256(bag) == EXPECTED_BAG_SHA256
    connection = sqlite3.connect(f"file:{bag}?mode=ro&immutable=1", uri=True)
    try:
        assert connection.execute("pragma quick_check").fetchone() == ("ok",)
        assert connection.execute("select count(*) from messages").fetchone()[0] == 25_522
        assert connection.execute("select count(*) from topics").fetchone()[0] == 57
    finally:
        connection.close()
    return {
        "summary": proof(D96_ROOT / "summary.json"),
        "bag_sha256": EXPECTED_BAG_SHA256,
        "bag_messages": 25_522,
        "bag_topics": 57,
        "actual_stop_speed_mps": speed,
        "actual_brake": actuator["vehicle_state"]["brake"],
        "rosbag_exit_code": summary["rosbag_exit_code"],
        "ray_exit_code": summary["ray_source_archive_exit_code"],
    }


def validate_successors() -> list[dict]:
    expected = {
        D97_R1 / "entry-window-shadow.json":
            "f4a849c56ef9dc3c75fb9313ade40ef28e0537618d0bf20ae99395ef948ae5a7",
        D97_R1 / "failure-window-shadow.json":
            "b64384a9ed9449f2997fe5ab2d4ccf79ed3ad242477ab194c63b3c683c997dfa",
        D97_R2 / "unchanged-shadow-core-reuse.json":
            "52d728c3280b7711f735c64ac3dcafca9b6f2df0a7b0dd37ec3b31dcace22f87",
        D97_SUCCESS / "dynamic-overtake-audit-d97-first-actual-r2.json":
            "97a9a96c2b553be996008d6a900635d6ff2a9d0fa7a9c1e4031292362745bd91",
        D97_SUCCESS / "final-mission-audit-d97-first-actual-r2.json":
            "ff0d99cebd3e7ff1a5fd04ac9866a070d98ef3e72abf62fd1b6294f286bf0345",
        D97_SUCCESS / "summary.json":
            "b1ed1255aa0cee28c1cf040c51a1f146a024b9a81a015563a3bae2eff3f99008",
    }
    for path, digest in expected.items():
        assert sha256(path) == digest, path
    for path in (D97_R1 / "entry-window-shadow.json",
                 D97_R1 / "failure-window-shadow.json"):
        value = load_object(path)
        assert value["passed"] is True and len(value["results"]) == 9
        assert all(row["passed"] for row in value["results"])
        assert all(row["original_raw_and_all_points_unchanged"] is True
                   for row in value["results"])
        assert all(row["metadata_and_winning_boxes_equal"] is True
                   for row in value["results"])
        assert all(row["ground_statistics_equal"] is True
                   for row in value["results"])
        assert all(row["maximum_polygon_hausdorff_difference_m"] == 0.
                   for row in value["results"])
    reuse = load_object(D97_R2 / "unchanged-shadow-core-reuse.json")
    assert len(reuse["prior_reports"]) == 2
    dynamic = load_object(
        D97_SUCCESS / "dynamic-overtake-audit-d97-first-actual-r2.json")
    assert dynamic["success"] is True and dynamic["dynamic_completed"] == 1
    assert dynamic["ordered_dynamic_phases"] is True
    assert dynamic["actual_pass_during_hold"] is True
    assert dynamic["normal_after_return_hold_s"] >= 3.
    assert dynamic["minimum_actual_return_front_gap_m"] >= 8.
    assert dynamic["actual_actor_overlap_frames"] == []
    assert dynamic["restored"] is True and dynamic["stop_confirmed"] is True
    assert [event["state"] for event in dynamic["events"]] == [
        "NORMAL", "AVOID_ENTRY", "AVOID_HOLD", "RETURN", "NORMAL"
    ]
    final = load_object(D97_SUCCESS / "final-mission-audit-d97-first-actual-r2.json")
    assert final["collision_messages"] == 0
    assert final["sensor_hold_messages"] == 0
    assert final["unexpected_empty_path_messages"] == 0
    assert final["road_containment_unproven_frames"] == 0
    assert final["forbidden_boundary_contact_samples"] == {}
    assert final["physical_c3_contact_samples"] == {}
    assert final["restored"] is True
    return [proof(path, digest=digest) for path, digest in expected.items()]


def validate_r20_frozen() -> list[dict]:
    pin_path = R20_ROOT / "frozen-runtime-r20-pin.json"
    receipt_path = R20_ROOT / "frozen-runtime-r20.json"
    assert sha256(pin_path) == EXPECTED_R20_FROZEN_PIN_SHA256
    assert sha256(receipt_path) == EXPECTED_R20_FROZEN_RECEIPT_SHA256
    pin = load_object(pin_path)
    receipt = load_object(receipt_path)
    assert pin["scope"] == "R20_FROZEN_RUNTIME_IMMUTABLE_PIN"
    assert Path(pin["receipt"]) == receipt_path
    assert pin["receipt_sha256"] == EXPECTED_R20_FROZEN_RECEIPT_SHA256
    assert receipt["scope"] == "R20_IMMUTABLE_BOUNDED_PAST_POSE_D_RUNTIME"
    assert receipt["R31_applied"] is False
    assert receipt["safety_thresholds_relaxed"] is False
    assert receipt["sensor_configuration_changed"] is False
    assert receipt["process_signals_sent"] is False
    assert receipt["fixed_sensor_snapshot_sha256"] == EXPECTED_FIXED_SENSOR_SHA256
    assert receipt["dds_profile_sha256"] == EXPECTED_DDS_SHA256
    return [proof(pin_path, digest=EXPECTED_R20_FROZEN_PIN_SHA256),
            proof(receipt_path, digest=EXPECTED_R20_FROZEN_RECEIPT_SHA256)]


def preserved_hashes() -> dict[Path, str]:
    return {
        D96_ROOT / "summary.json":
            "857ca6b51c6a6a312ba273411c747a1fe6dbd9f9fae252f58508178c09d59b89",
        D96_ROOT / "bag/metadata.yaml":
            "61b29456e2c90fc260cc37800a89ec446eb828846e883431d4404697a44a9f16",
        D96_ROOT / "ray-source-archive/manifest.json":
            "f1a2ec42bfaa5c4e957e84ecb48a8549a7341d9fadc3345aa6b2fde2b706a7b2",
        D96_ROOT / "samples-finalized.jsonl":
            "958406a0c507451c861b42c4ba94dfbfbddbd740356a753672db190ca9fa08ae",
        D96_ROOT / "recovery-journal.json":
            "24e802f503c7ffd9503795cccff6a737be844006059f459490ca992d59bb90a3",
        D96_ROOT / "runtime-stage-manifest.json":
            "f4f683ff7cac85916eafb66ac87b5d8e663be83414d1640249f6cd288a43f4b4",
        D96_ROOT / "frozen-runtime-receipt.json":
            "5673c703adeb3a155e8348dae450bde67457d38058eb1a1d1ba5321d360a4a6e",
        D96_ROOT / "global-path.json":
            "38d4b4da6f45d9444cf709259813c1ea2d5ec9a12f031324cf9e4520f764d5f4",
        D96_ROOT / "preflight.json":
            "6add0beb0f29b7093be9933b71a1a6646a2f30a13948442661f252ab6f5a9853",
        D96_ROOT / "final-mission-audit-d96-first-actual-r1.json":
            "8ffe35e863ab1e397605c5a4c867fbe61c0eec474a8ed8c0da4f547588053b03",
        D96_ROOT / "dynamic-overtake-audit-d96-first-actual-r1.json":
            "65bf2325a59fba8a77047a400afc6c8903a798f7da959b43d49c1b1b1030c97c",
        D96_ROOT / "raw-cdr-source-audit-d96-first-actual-r1.json":
            "d3df9472e93e2405f10c5128c28e7b4edc8690ee469eb965e59d9851825649c3",
        D96_ROOT / "rear-ray-transport-audit-d96-first-actual-r1.json":
            "2348d374bf24bfc3ce1365501946d3adcecc332d942b01a82afe0eea25e23b7c",
        D96_ROOT / "original-imu-transport-audit-d96-first-actual-r1.json":
            "3645cd242b7860579688679fb6da9e3078b02e05f32bf4bed003f8d542879788",
        D96_ROOT / "whole-view-identity-audit-d96-first-actual-r1.json":
            "275f75b6f62fd94826a35a629e82650c8dec81766379f5d3db611d7038e1bcda",
        D96_ROOT / "strict-safety-d96-first-actual-r1.json":
            "cf6b1f454e944299ae978d946cd065ecdb8fd244e9a3e65d3b6d483bb9c3835d",
        D96_ROOT / "runtime-d-source.tar.gz":
            "f3fa68acf8041e3234a432af4cb74c46403c797a6a514092e59208b7f4fbaaf1",
        D96_ROOT / "runtime-perception-source.tar.gz":
            "b2f4c86985e6b3d3178648cb999bc1253663443d6bf7fa4425d2dbee92879076",
        D96_ROOT / "runtime-planning-source.tar.gz":
            "0b79b0cbd9110407fca0d9d16c7710af53a65d06551805a6f61937e1a536b65e",
        D96_ROOT / "source-snapshot.tar.gz":
            "0ae83bd86794f7970d72bf470e06d441279a998317e80596417ac8c96d331959",
        WORKSPACE / "docs/s4_d_follow_geometry_refresh_d96.md":
            "052e8cc7e3a2457bdbb2930f36258beb84814b457e32c18ac8e92ce00b70a5b1",
        WORKSPACE / "docs/s4_d_ground_neighbors_d97.md":
            "e2f5b3a08508f50e2eaf980e7004c1f34003a06478692f1c6b9a83def917f38f",
        WORKSPACE / "docs/validation/s4_d_d96_checkpoint_evidence.json":
            "5b4de6d2f4b25310f4d7fd71b940200a975b38332997889b09e294f4f58f17c5",
        WORKSPACE / "docs/validation/s4_d_d97_checkpoint_evidence.json":
            "a2f6801f2d2868f30e27336773157e2a5cc76dec75cf3ffa2d219cbe6dba7e5e",
    }


def validate_preserved() -> list[dict]:
    rows = []
    for path, expected in preserved_hashes().items():
        assert sha256(path) == expected, path
        rows.append(proof(path, digest=expected))
    assert sha256(FIXED_SENSOR) == EXPECTED_FIXED_SENSOR_SHA256
    assert sha256(DDS_PROFILE) == EXPECTED_DDS_SHA256
    assert sha256(D96_PROFILE) == EXPECTED_D96_PROFILE_SHA256
    for path in (
        WORKSPACE / "ros2_ws/src", WORKSPACE / "config", WORKSPACE / "docs",
        WORKSPACE / "local_data/kcity_mgeo", WORKSPACE / "local_data/kcity_hdmap",
        WORKSPACE / "local_data/kcity_routes", WORKSPACE / "local_data/map_original",
        WORKSPACE / ".git",
    ):
        assert path.exists(), path
    return rows


def validate_no_runtime_dependency(paths: list[Path]) -> dict:
    needles = [str(D96_ROOT / "bag/bag_0.db3")]
    needles += [str(root) for root in RAY_ROOTS]
    roots = [WORKSPACE / "ros2_ws/src", WORKSPACE / "config", R20_ROOT]
    references = {}
    for needle in needles:
        result = subprocess.run(
            ["rg", "--files-with-matches", "--fixed-strings", needle,
             *map(str, roots)], text=True, capture_output=True, check=False)
        assert result.returncode in (0, 1), result.stderr
        hits = [line for line in result.stdout.splitlines() if line]
        assert not hits, {needle: hits}
        references[needle] = hits
    return {"search_roots": list(map(str, roots)), "references": references,
            "selected_count": len(paths)}


def validate_not_open(rows: list[dict]) -> None:
    identities = {(row["device"], row["inode"]) for row in rows}
    selected_paths = {row["path"] for row in rows}
    root_string = str(D96_ROOT)
    for process in Path("/proc").glob("[0-9]*"):
        try:
            for descriptor in (process / "fd").iterdir():
                try:
                    info = descriptor.stat(); target = os.readlink(descriptor)
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
                assert (info.st_dev, info.st_ino) not in identities, (
                    f"selected inode open by pid {process.name}: {target}")
                assert target not in selected_paths, (
                    f"selected path open by pid {process.name}: {target}")
            try:
                mappings = (process / "maps").read_text(errors="replace").splitlines()
                command = (process / "cmdline").read_bytes().replace(
                    b"\0", b" ").decode(errors="replace")
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                mappings, command = [], ""
            assert not any(any(path in line for path in selected_paths)
                           for line in mappings), process
            if process.name != str(os.getpid()):
                assert root_string not in command, (
                    f"D96 trial referenced by pid {process.name}: {command}")
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue


def validate() -> dict:
    authorization = validate_authorization()
    closed = validate_closed_d96()
    successors = validate_successors()
    r20 = validate_r20_frozen()
    paths, breakdown = candidate_paths()
    validate_exact_selection(paths)
    preserved = validate_preserved()
    references = validate_no_runtime_dependency(paths)
    selected = [proof(path) for path in paths]
    validate_not_open(selected)
    disk = shutil.disk_usage(WORKSPACE)._asdict()
    return {
        "scope": SCOPE,
        "authorization": authorization,
        "closed_d96": closed,
        "successor_evidence": successors,
        "r20_frozen_evidence": r20,
        "selection": {
            "allowed_root": str(D96_ROOT),
            "path_list_sha256": EXPECTED_PATH_LIST_SHA256,
            "files": selected,
            "count": len(selected),
            "logical_bytes": sum(row["bytes"] for row in selected),
            "allocated_bytes": sum(row["allocated_bytes"] for row in selected),
            "breakdown": breakdown,
        },
        "preserved": preserved,
        "fixed_sensor_sha256": EXPECTED_FIXED_SENSOR_SHA256,
        "dds_profile_sha256": EXPECTED_DDS_SHA256,
        "d96_profile_sha256": EXPECTED_D96_PROFILE_SHA256,
        "current_runtime_dependencies": references,
        "open_fd_mmap_and_cmdline_clear": True,
        "process_signals_sent": False,
        "before_disk": disk,
        "validated_ns": time.time_ns(),
    }


def reverify_preserved(value: dict) -> None:
    for row in value["preserved"] + value["successor_evidence"] + value["r20_frozen_evidence"]:
        assert sha256(Path(row["path"])) == row["sha256"], row["path"]
    assert sha256(FIXED_SENSOR) == value["fixed_sensor_sha256"]
    assert sha256(DDS_PROFILE) == value["dds_profile_sha256"]
    assert sha256(D96_PROFILE) == value["d96_profile_sha256"]


def fsync_directory(path: Path) -> None:
    descriptor = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def atomic_write_new(path: Path, value: dict) -> None:
    assert not path.exists(), path
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.tmp-{os.getpid()}")
    assert not temporary.exists(), temporary
    try:
        with temporary.open("x", encoding="utf-8") as stream:
            json.dump(value, stream, ensure_ascii=False, indent=2)
            stream.write("\n"); stream.flush(); os.fsync(stream.fileno())
        os.replace(temporary, path)
        fsync_directory(path.parent)
    finally:
        if temporary.exists():
            temporary.unlink()


def apply(value: dict) -> dict:
    assert not any(path.exists() for path in (RECEIPT, PREPARED, JOURNAL))
    rows = value["selection"]["files"]
    paths = [Path(row["path"]) for row in rows]
    validate_exact_selection(paths)
    validate_not_open(rows)
    for row in rows:
        current = proof(Path(row["path"]))
        for key in ("bytes", "allocated_bytes", "sha256", "device", "inode",
                    "nlink", "mtime_ns", "mode"):
            assert current[key] == row[key], (row["path"], key)

    prepared = {
        **value, "status": "PREPARED_BEFORE_ANY_UNLINK",
        "final_receipt": str(RECEIPT), "per_file_journal": str(JOURNAL),
        "no_file_unlinked_at_this_record": True, "prepared_ns": time.time_ns(),
    }
    atomic_write_new(PREPARED, prepared)
    prepared_proof = proof(PREPARED)
    with JOURNAL.open("x", encoding="utf-8") as journal:
        journal.write(json.dumps({
            "status": "PREPARED_JOURNAL_OPENED", "scope": SCOPE,
            "prepared": prepared_proof, "candidate_count": len(rows),
            "created_ns": time.time_ns(),
        }, ensure_ascii=False) + "\n")
        journal.flush(); os.fsync(journal.fileno()); fsync_directory(JOURNAL.parent)
        for index, row in enumerate(rows, start=1):
            Path(row["path"]).unlink()
            journal.write(json.dumps({
                "status": "EXACT_FILE_UNLINKED", "index": index,
                "total": len(rows), "path": row["path"], "bytes": row["bytes"],
                "allocated_bytes": row["allocated_bytes"], "sha256": row["sha256"],
                "unlinked_ns": time.time_ns(),
            }, ensure_ascii=False) + "\n")
            journal.flush(); os.fsync(journal.fileno())
        journal.write(json.dumps({
            "status": "ALL_EXACT_FILES_UNLINKED", "count": len(rows),
            "completed_ns": time.time_ns(),
        }, ensure_ascii=False) + "\n")
        journal.flush(); os.fsync(journal.fileno())
    for parent in sorted({path.parent for path in paths}, key=str):
        fsync_directory(parent)
    fsync_directory(JOURNAL.parent)
    assert all(not path.exists() for path in paths)
    reverify_preserved(value)
    after = shutil.disk_usage(WORKSPACE)._asdict()
    result = {
        **value,
        "result": "SUCCESS_EXACT_FILES_UNLINKED",
        "deleted_count": len(rows),
        "logical_bytes_removed": value["selection"]["logical_bytes"],
        "allocated_bytes_listed": value["selection"]["allocated_bytes"],
        "after_disk": after,
        "observed_free_bytes_increase": after["free"] - value["before_disk"]["free"],
        "prepared_record": prepared_proof,
        "per_file_journal": proof(JOURNAL),
        "directories_removed": 0,
        "json_yaml_log_source_config_map_model_files_removed": 0,
        "preserved_reverified_after_unlink": True,
        "process_signals_sent": False,
        "completed_ns": time.time_ns(),
    }
    atomic_write_new(RECEIPT, result)
    return result


def printable(value: dict, dry_run: bool) -> dict:
    return {
        "scope": value["scope"], "dry_run": dry_run,
        "candidate_count": value["selection"]["count"],
        "logical_bytes": value["selection"]["logical_bytes"],
        "allocated_bytes": value["selection"]["allocated_bytes"],
        "before_free_bytes": value["before_disk"]["free"],
        "projected_free_bytes": (
            value["before_disk"]["free"] + value["selection"]["allocated_bytes"]),
        "open_fd_mmap_and_cmdline_clear": value["open_fd_mmap_and_cmdline_clear"],
        "preserved_files": len(value["preserved"]),
        "successor_evidence_files": len(value["successor_evidence"]),
        "receipt": None if dry_run else str(RECEIPT),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dry-run", action="store_true")
    mode.add_argument("--apply", action="store_true")
    parser.add_argument("--confirm", required=True)
    args = parser.parse_args()
    if args.confirm != CONFIRMATION:
        parser.error(f"--confirm must exactly equal {CONFIRMATION!r}")
    value = validate()
    if args.apply:
        value = apply(value)
    print(json.dumps(printable(value, args.dry_run), ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

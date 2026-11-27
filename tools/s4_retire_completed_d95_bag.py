#!/usr/bin/env python3
"""Retire exactly one closed, analyzed D95 rosbag SQLite database.

The D95 failure verdict, samples, ray/CDR archive, metadata, source snapshots,
runtime archives, reports and audit JSON remain in place.  ``--dry-run``
performs the full validation and creates an immutable prepared receipt.
``--apply`` repeats every check, requires an exact confirmation string, and
unlinks only the pinned database path.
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
D95_ROOT = DATA_ROOT / "d95_new_account_recovery_r2"
TRIAL = D95_ROOT / "d95_native_fixed_start5_npc25_k5_pass20_r2"
TARGET = TRIAL / "bag/bag_0.db3"
AUTHORIZATION = (
    WORKSPACE / "local_data/experiment_retirement_20261123/user-authorization.json"
)
R6_ROOT = (
    DATA_ROOT
    / "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124/"
    "control_recovery_identity_split_r6_20261124"
)
INVENTORY = R6_ROOT / "storage-retirement-inventory-r1.json"
PREPARED = R6_ROOT / "d95-completed-bag-retirement-r1.prepared.json"
JOURNAL = R6_ROOT / "d95-completed-bag-retirement-r1.deleted.jsonl"
RECEIPT = R6_ROOT / "d95-completed-bag-retirement-r1.json"
CHECKPOINT = WORKSPACE / "docs/validation/s4_d_d95_checkpoint_evidence.json"
SCOPE = "COMPLETED_ANALYZED_D95_CLOSED_ROSBAG_DB_ONLY_20261124"
CONFIRMATION = SCOPE
NEXT_TRIAL_REQUIRED_BYTES = 16_860_357_512

BASE = (
    DATA_ROOT
    / "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124"
)
PROTECTED = {
    BASE / "control_recovery_authoritative_raw_r4_20261124/"
    "random_route_2026112206_02/summary.json":
        "8b4a0264471b32c9b41a0916e3bc669b5d57859f2c43ac4250e8a6eced862cc4",
    BASE / "control_recovery_identity_split_r5_20261124/"
    "case2_identity_split_trial_r5/random_route_2026112206_02/summary.json":
        "0e6bb5e9ab2ee0ca38d89fdf53eb4516eaaf0e267ba075d392d2b5089fd76e8f",
}

EXPECTED_TARGET = {
    "device": 66_308,
    "inode": 27_795_817,
    "bytes": 3_123_490_816,
    "allocated_bytes": 3_123_490_816,
    "mtime_ns": 1_795_352_843_042_488_245,
    "mode": 0o644,
    "hardlink_count": 1,
    "sha256": "c1ac38231b1f8dae4c742a66ebfcc13d5fb81d0b61170ad40d6b89d8b7caadc7",
    "messages": 45_487,
    "topics": 57,
}
EXPECTED_SHA256 = {
    AUTHORIZATION:
        "58f6f7d0c198a551c3c5206bbcb0b004811f1e99c7d58e995e17d2cc4d973d29",
    INVENTORY:
        "5a6edd45d13c1bc2309305df98d615b5b4474c705b41010c9035f1fe03db75a3",
    WORKSPACE / "docs/s4_d_new_account_d95.md":
        "0a3ca3fc9e70ee30672fa683bc52ab55b4a557e969b0c6f745605164743a158d",
    WORKSPACE / "docs/s4_d_follow_geometry_refresh_d96.md":
        "052e8cc7e3a2457bdbb2930f36258beb84814b457e32c18ac8e92ce00b70a5b1",
    CHECKPOINT:
        "fe6192d7bda4da63e1f2bd9ed791015152b7179ac1b10288ad816c3dea769d90",
    D95_ROOT / "first-actual-admission-bottleneck-analysis-r1.json":
        "5ec89ce1551ce246740b6d0c03e89e40bf28c2c91d07cfdfca16c04da3ff1024",
    D95_ROOT / "d95-owned-stop-after-first-actual.json":
        "7ce2e9c3285a327dbfdabf41e3d014bd9aa5340e513fd8325649a27ee82eb5bb",
    TRIAL / "summary.json":
        "3195099c82995bf99d0738edab19f352544be216aed17fdf4af670ef348ec310",
    TRIAL / "bag/metadata.yaml":
        "6b573658a63e556dd0f6ac29b3e8334d96cc511b7bb3c41430055658f53578e9",
}
RETAINED_RUNTIME_PATHS = (
    TRIAL / "samples-finalized.jsonl",
    TRIAL / "ray-source-archive/manifest.json",
    TRIAL / "source-snapshot.tar.gz",
    TRIAL / "runtime-d-source.tar.gz",
    TRIAL / "runtime-perception-source.tar.gz",
    TRIAL / "runtime-planning-source.tar.gz",
    TRIAL / "runtime-stage-manifest.json",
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


def immutable_file(path: Path) -> os.stat_result:
    assert path.is_absolute(), path
    assert path.is_file() and not path.is_symlink(), path
    assert path.resolve() == path, path
    info = path.stat()
    assert stat.S_ISREG(info.st_mode), path
    return info


def proof(path: Path, *, digest: str | None = None) -> dict:
    info = immutable_file(path)
    return {
        "path": str(path),
        "sha256": digest if digest is not None else sha256(path),
        "bytes": info.st_size,
        "allocated_bytes": info.st_blocks * 512,
        "device": info.st_dev,
        "inode": info.st_ino,
        "mtime_ns": info.st_mtime_ns,
        "mode": stat.S_IMODE(info.st_mode),
        "hardlink_count": info.st_nlink,
    }


def write_new(path: Path, value: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    descriptor = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def validate_scope() -> None:
    assert WORKSPACE.resolve() == WORKSPACE
    assert DATA_ROOT.resolve() == DATA_ROOT and DATA_ROOT.is_dir()
    assert D95_ROOT.resolve() == D95_ROOT and D95_ROOT.is_dir()
    assert TRIAL.resolve() == TRIAL and TRIAL.is_dir()
    assert TARGET.parent == TRIAL / "bag" and TARGET.name == "bag_0.db3"
    assert TARGET.is_relative_to(DATA_ROOT)
    assert not any(TARGET.is_relative_to(path.parent) for path in PROTECTED)


def validate_authorization_and_inventory() -> tuple[dict, dict]:
    assert sha256(AUTHORIZATION) == EXPECTED_SHA256[AUTHORIZATION]
    authorization = load_object(AUTHORIZATION)
    assert authorization["used_data_delete_allowed"] is True
    assert authorization["unresolved_unique_data_delete_allowed"] is False
    assert authorization["morai_termination_or_restart_authorized"] is False
    assert Path(authorization["project_root"]) == WORKSPACE
    assert Path(authorization["allowed_data_root"]) == DATA_ROOT

    assert sha256(INVENTORY) == EXPECTED_SHA256[INVENTORY]
    inventory = load_object(INVENTORY)
    assert inventory["mode"] == "READ_ONLY_INVENTORY_NO_DELETION_EXECUTED"
    assert inventory["policy"] == {
        "project_only": True,
        "nas_or_external_paths_touched": False,
        "r4_or_r5_unresolved_raw_selected": False,
        "code_config_map_model_route_git_selected": False,
        "completed_trial_raw_only": True,
    }
    selected = inventory["selected_candidate"]
    assert Path(selected["path"]) == TARGET
    assert selected["logical_bytes"] == EXPECTED_TARGET["bytes"]
    assert selected["allocated_bytes"] == EXPECTED_TARGET["allocated_bytes"]
    assert selected["sha256"] == EXPECTED_TARGET["sha256"]
    assert selected["inode"] == EXPECTED_TARGET["inode"]
    assert selected["hardlink_count"] == 1
    assert selected["completion_evidence"]["metadata_message_count"] == 45_487
    assert inventory["deletion"]["executed"] is False
    return proof(AUTHORIZATION, digest=EXPECTED_SHA256[AUTHORIZATION]), proof(
        INVENTORY, digest=EXPECTED_SHA256[INVENTORY]
    )


def validate_closed_and_analyzed() -> dict:
    for path, expected in EXPECTED_SHA256.items():
        assert sha256(path) == expected, path

    summary = load_object(TRIAL / "summary.json")
    assert summary["error"] == (
        "D dynamic overtake and NORMAL return not completed within supervision duration"
    )
    assert summary["stop_confirmed"] is True
    assert summary["restored"] is True
    assert summary["saved_route_unchanged"] is True
    assert summary["rosbag_exit_code"] == 0
    assert summary["rosbag_metadata_present"] is True
    assert summary["ray_source_archive_exit_code"] == 0
    assert summary["sample_seal"]["canonical_source"] == "samples-finalized.jsonl"
    assert summary["sample_seal"]["sha256"] == (
        "84188b0e89afee3bbd6ce1f16f6ec415f66c9e2dd124dccc36f9d9dec2057aa6"
    )

    analysis = load_object(D95_ROOT / "first-actual-admission-bottleneck-analysis-r1.json")
    assert analysis["safety_bounds_not_to_be_narrowed"] is True
    assert analysis["rejections"]["D_PREPARED_APPROACH_CONSUMED"] == 70
    assert "폐기·재준비" in analysis["candidate_next_change"]

    stop = load_object(D95_ROOT / "d95-owned-stop-after-first-actual.json")
    assert stop["parameters_before_stop"]["enable_drive"] is False
    assert stop["before"]["ctrl_publishers"] == 1
    assert stop["before"]["values"]["/ctrl_cmd"]["brake"] >= 0.6
    assert abs(stop["before"]["values"]["/ego_vehicle_status"]["speed_kmh"]) < 0.001
    assert stop["control_publishers_after_stop"] == 0

    d95_text = (WORKSPACE / "docs/s4_d_new_account_d95.md").read_text()
    d96_text = (WORKSPACE / "docs/s4_d_follow_geometry_refresh_d96.md").read_text()
    assert "소모된 준비 경로를 폐기·갱신하지 않아 최초 진입 창을 놓쳤다" in d95_text
    assert "변경은 D의 선택적 준비 경로 관리에 한정한다" in d96_text
    assert "이 처리는 진입 허가를 부여하지 않는다" in d96_text

    checkpoint = load_object(CHECKPOINT)
    assert checkpoint["D_complete"] is False
    assert checkpoint["E_started"] is checkpoint["F_started"] is False
    checkpoint_rows = []
    for row in checkpoint["files"]:
        path = Path(row["path"])
        assert path != TARGET
        assert immutable_file(path).st_size == row["bytes"]
        assert sha256(path) == row["sha256"], path
        checkpoint_rows.append({
            "path": str(path), "bytes": row["bytes"], "sha256": row["sha256"]
        })
    return {
        "summary": proof(TRIAL / "summary.json", digest=EXPECTED_SHA256[TRIAL / "summary.json"]),
        "analysis": proof(
            D95_ROOT / "first-actual-admission-bottleneck-analysis-r1.json",
            digest=EXPECTED_SHA256[D95_ROOT / "first-actual-admission-bottleneck-analysis-r1.json"],
        ),
        "owned_stop": proof(
            D95_ROOT / "d95-owned-stop-after-first-actual.json",
            digest=EXPECTED_SHA256[D95_ROOT / "d95-owned-stop-after-first-actual.json"],
        ),
        "checkpoint_index": proof(CHECKPOINT, digest=EXPECTED_SHA256[CHECKPOINT]),
        "checkpoint_files": checkpoint_rows,
        "d96_successor_fix_documented": True,
    }


def validate_target() -> dict:
    row = proof(TARGET)
    for key in (
        "device", "inode", "bytes", "allocated_bytes", "mtime_ns", "mode",
        "hardlink_count", "sha256",
    ):
        assert row[key] == EXPECTED_TARGET[key], (key, row[key], EXPECTED_TARGET[key])
    connection = sqlite3.connect(f"file:{TARGET}?mode=ro&immutable=1", uri=True)
    try:
        assert connection.execute("pragma quick_check").fetchone() == ("ok",)
        messages = connection.execute("select count(*) from messages").fetchone()[0]
        topics = connection.execute("select count(*) from topics").fetchone()[0]
        assert messages == EXPECTED_TARGET["messages"]
        assert topics == EXPECTED_TARGET["topics"]
    finally:
        connection.close()
    row["sqlite_quick_check"] = "ok"
    row["sqlite_messages"] = messages
    row["sqlite_topics"] = topics
    return row


def validate_not_open(target: dict) -> dict:
    identity = (target["device"], target["inode"])
    matching_fds = []
    matching_maps = []
    for process in Path("/proc").glob("[0-9]*"):
        try:
            for descriptor in (process / "fd").iterdir():
                try:
                    info = descriptor.stat()
                    link = os.readlink(descriptor)
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
                if (info.st_dev, info.st_ino) == identity or link == str(TARGET):
                    matching_fds.append({
                        "pid": int(process.name), "fd": descriptor.name, "target": link
                    })
            try:
                maps = (process / "maps").read_text(errors="replace").splitlines()
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                maps = []
            for line in maps:
                if str(TARGET) in line:
                    matching_maps.append({"pid": int(process.name), "line": line})
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
    assert not matching_fds, matching_fds
    assert not matching_maps, matching_maps
    return {
        "method": "exact /proc/[0-9]*/fd inode and maps path scan",
        "matching_open_fds": matching_fds,
        "matching_mmaps": matching_maps,
        "clear": True,
    }


def validate_no_runtime_dependency() -> dict:
    search_roots = [WORKSPACE / name for name in ("ros2_ws", "config")]
    search_roots.append(WORKSPACE / "tools")
    command = [
        "rg", "--files-with-matches", "--fixed-strings", "--hidden",
        "--glob", "!s4_retire_completed_d95_bag.py", str(TARGET),
        *map(str, search_roots),
    ]
    result = subprocess.run(command, text=True, capture_output=True, check=False)
    assert result.returncode in (0, 1), result.stderr
    hits = [line for line in result.stdout.splitlines() if line]
    assert not hits, hits
    return {"search_roots": list(map(str, search_roots)), "exact_path_hits": hits}


def validate_retained() -> dict:
    rows = [proof(path) for path in RETAINED_RUNTIME_PATHS]
    samples = next(row for row in rows if row["path"].endswith("samples-finalized.jsonl"))
    assert samples["sha256"] == "84188b0e89afee3bbd6ce1f16f6ec415f66c9e2dd124dccc36f9d9dec2057aa6"
    ray_files = [
        path for path in (TRIAL / "ray-source-archive").rglob("*")
        if path.is_file() and not path.is_symlink()
    ]
    assert len(ray_files) == 2_946
    return {
        "files": rows,
        "ray_archive_files": len(ray_files),
        "ray_archive_present": True,
        "all_result_json_and_reports_preserved": True,
    }


def validate_protected() -> list[dict]:
    rows = []
    for path, expected in PROTECTED.items():
        digest = sha256(path)
        assert digest == expected, path
        rows.append(proof(path, digest=digest))
    return rows


def validate() -> dict:
    validate_scope()
    authorization, inventory = validate_authorization_and_inventory()
    closed = validate_closed_and_analyzed()
    target = validate_target()
    opened = validate_not_open(target)
    dependency = validate_no_runtime_dependency()
    retained = validate_retained()
    protected = validate_protected()
    return {
        "scope": SCOPE,
        "authorized_scope": {
            "completed_experiment_data_delete_allowed": True,
            "unresolved_unique_data_delete_allowed": False,
            "allowed_data_root": str(DATA_ROOT),
            "authorization": authorization,
        },
        "inventory": inventory,
        "selection": [target],
        "selection_count": 1,
        "logical_bytes": target["bytes"],
        "allocated_bytes": target["allocated_bytes"],
        "closed_and_analyzed": closed,
        "open_file_check": opened,
        "runtime_dependency_check": dependency,
        "retained": retained,
        "protected_unresolved": protected,
        "next_trial_required_bytes": NEXT_TRIAL_REQUIRED_BYTES,
        "disk": shutil.disk_usage(WORKSPACE)._asdict(),
    }


def compare_live_to_prepared(live: dict, prepared: dict) -> None:
    assert prepared["scope"] == SCOPE
    assert prepared["mode"] == "DRY_RUN_FULL_VALIDATION_NO_DELETION"
    assert prepared["selection"] == live["selection"]
    assert prepared["retained"] == live["retained"]
    assert prepared["protected_unresolved"] == live["protected_unresolved"]
    assert prepared["closed_and_analyzed"] == live["closed_and_analyzed"]
    assert prepared["open_file_check"]["clear"] is True
    assert live["open_file_check"]["clear"] is True


def dry_run() -> dict:
    assert not PREPARED.exists(), PREPARED
    assert not JOURNAL.exists() and not RECEIPT.exists()
    value = validate()
    value.update({
        "mode": "DRY_RUN_FULL_VALIDATION_NO_DELETION",
        "deletion_executed": False,
        "confirmation_required_for_apply": CONFIRMATION,
        "created_ns": time.time_ns(),
    })
    write_new(PREPARED, value)
    return value


def apply(prepared_path: Path, confirmation: str) -> dict:
    assert confirmation == CONFIRMATION
    assert prepared_path.resolve() == PREPARED
    assert PREPARED.is_file() and not PREPARED.is_symlink()
    assert not JOURNAL.exists() and not RECEIPT.exists()
    prepared_sha = sha256(PREPARED)
    prepared = load_object(PREPARED)
    live = validate()
    compare_live_to_prepared(live, prepared)

    before = shutil.disk_usage(WORKSPACE)._asdict()
    selected = live["selection"][0]
    with JOURNAL.open("x", encoding="utf-8") as journal:
        journal.write(json.dumps({
            "state": "PRE_DELETE_REVALIDATED",
            "scope": SCOPE,
            "selected": selected,
            "prepared_receipt": str(PREPARED),
            "prepared_receipt_sha256": prepared_sha,
            "open_fd_and_mmap_clear": True,
            "time_ns": time.time_ns(),
        }, ensure_ascii=False) + "\n")
        journal.flush()
        os.fsync(journal.fileno())

        # The only destructive operation in this tool.  All path, inode,
        # hardlink, full-byte SHA and open-file checks above fail closed.
        TARGET.unlink()
        descriptor = os.open(TARGET.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(descriptor)
        finally:
            os.close(descriptor)
        assert not TARGET.exists()

        journal.write(json.dumps({
            "state": "DELETED_EXACT_TARGET",
            "scope": SCOPE,
            "path": selected["path"],
            "device": selected["device"],
            "inode": selected["inode"],
            "bytes": selected["bytes"],
            "allocated_bytes": selected["allocated_bytes"],
            "sha256": selected["sha256"],
            "time_ns": time.time_ns(),
        }, ensure_ascii=False) + "\n")
        journal.flush()
        os.fsync(journal.fileno())

    retained_after = validate_retained()
    protected_after = validate_protected()
    assert retained_after == live["retained"]
    assert protected_after == live["protected_unresolved"]
    after = shutil.disk_usage(WORKSPACE)._asdict()
    value = {
        "scope": SCOPE,
        "mode": "APPLIED_EXACT_ONE_FILE_DELETION",
        "prepared_receipt": str(PREPARED),
        "prepared_receipt_sha256": prepared_sha,
        "deletion_journal": str(JOURNAL),
        "deletion_journal_sha256": sha256(JOURNAL),
        "files_deleted": 1,
        "deleted": [selected],
        "logical_bytes_deleted": selected["bytes"],
        "allocated_bytes_deleted": selected["allocated_bytes"],
        "target_absent": not TARGET.exists(),
        "before_disk": before,
        "after_disk": after,
        "observed_available_bytes_delta": after["free"] - before["free"],
        "next_trial_required_bytes": NEXT_TRIAL_REQUIRED_BYTES,
        "next_trial_space_requirement_satisfied": (
            after["free"] >= NEXT_TRIAL_REQUIRED_BYTES
        ),
        "retained_after": retained_after,
        "protected_unresolved_after": protected_after,
        "code_config_map_model_route_git_deleted": False,
        "nas_or_external_paths_touched": False,
        "morai_or_ros_process_touched": False,
        "completed_ns": time.time_ns(),
    }
    write_new(RECEIPT, value)
    return value


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dry-run", action="store_true")
    mode.add_argument("--apply", action="store_true")
    parser.add_argument("--prepared", type=Path, default=PREPARED)
    parser.add_argument("--confirmation", default="")
    args = parser.parse_args()
    value = dry_run() if args.dry_run else apply(args.prepared, args.confirmation)
    print(json.dumps({
        "scope": value["scope"],
        "mode": value["mode"],
        "files": value["files_deleted"] if args.apply else value["selection_count"],
        "allocated_bytes": value.get(
            "allocated_bytes_deleted", value.get("allocated_bytes")
        ),
        "receipt": str(RECEIPT if args.apply else PREPARED),
    }, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

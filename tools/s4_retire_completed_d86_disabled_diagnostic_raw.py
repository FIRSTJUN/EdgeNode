#!/usr/bin/env python3
"""Retire only the completed D86 disabled diagnostic bag and ray/CDR bytes.

This diagnostic never enabled driving and did not reproduce the moving-only
tuple/list fault.  The later moving D86 capture and D87 fix evidence are kept.
Dry-run records every selected path and full-byte SHA256.  Apply repeats all
checks, compares the live selection with the immutable plan, and unlinks only
those exact files.  It never sends a process signal.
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
TRIAL = DATA_ROOT / "d86_same_placement_disabled_pair_diagnostic_r1"
BAG = TRIAL / "bag/bag_0.db3"
RAY_ROOT = TRIAL / "ray-source-archive"
AUTHORIZATION = (
    WORKSPACE / "local_data/experiment_retirement_20261123/user-authorization.json"
)
R6 = (
    DATA_ROOT
    / "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124/"
    "control_recovery_identity_split_r6_20261124"
)
PLAN = R6 / "d86-disabled-diagnostic-raw-retirement-r1.prepared.json"
JOURNAL = R6 / "d86-disabled-diagnostic-raw-retirement-r1.deleted.jsonl"
RECEIPT = R6 / "d86-disabled-diagnostic-raw-retirement-r1.json"
MARKER = TRIAL / "RAW_DATA_RETIRED_D86_DISABLED_DIAGNOSTIC_20261124.json"
SCOPE = "COMPLETED_D86_DISABLED_DIAGNOSTIC_BAG_RAY_CDR_ONLY_20261124"
CONFIRMATION = SCOPE
NEXT_TRIAL_REQUIRED_BYTES = 16_860_357_512
EXPECTED_RAW_FILES = 2_094
EXPECTED_RAW_BYTES = 2_504_131_277
EXPECTED_BAG_BYTES = 2_047_705_088
EXPECTED_MESSAGES = 29_420

RETAINED_SHA256 = {
    WORKSPACE / "docs/s4_d_pair_diagnostic_d86.md":
        "2975d28f20c89a63b46b4d0e227a7ce77800d40caf82e264845908259a0ad6b4",
    WORKSPACE / "docs/validation/s4_d_d86_checkpoint_evidence.json":
        "c344cb9b5ced18a0b3cd96cfcfddef65d0e37f94e4dc5365af8034967d0e4523",
    WORKSPACE / "docs/s4_d_tuple_source_fix_d87.md":
        "7a7a3ef65e1115cbf68aeca5316d69783bee65becc62a2535e91bde020537b52",
    WORKSPACE / "docs/validation/s4_d_d87_checkpoint_evidence.json":
        "bd64d74acd63a586e0bed194fa441797c413b7e01a3e4cdcddec6249ee18275f",
    DATA_ROOT / "d86-confirmed-tuple-list-source-fault-r2.json":
        "600fdb8751d035c36552915aa7fa6368884c3cc83048fa6a2c91e78e96a6bfc3",
    DATA_ROOT / "d86-owned-stop-after-confirmed-tuple-fault-r2.json":
        "660778f36e0c8ed06dbf2b4a7b9867e2f3efbb308af9921237e9473ef4a06fb5",
    TRIAL / "summary.json":
        "1f507e4157c6b0cbaed2af201527fb3abdb3fbaf0f99bec890621a563a7b38d0",
    TRIAL / "bag/metadata.yaml":
        "991f2414ac1c6314b8f9890b5390a805ef93947c49515fc5ff8e3909977ca847",
    RAY_ROOT / "manifest.json":
        "a17d914bbe6967121c9340c760fe625887cd083cd0df2387ae9a334c67440b51",
}
PROTECTED_SHA256 = {
    R6 / "d100-identity-split-r6-passive90.json":
        "dd84a8926cf5c12c20bdbc8eab6b852ad2e2b4aabdcd0e5eca32c271226ab085",
    R6 / "stack-control-ack-r6.json":
        "273503124ad1777233fe4aeac539417e6661e628d39e9c61e5b5688db50bdee3",
    R6 / "d100-identity-split-r6-actual-getters-and-diagnostics.json":
        "b460388876d64cb6d8040861ca0d052261dc65b424a940ee7aacf83b7f2c276a",
}


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while block := stream.read(8 * 1024 * 1024):
            digest.update(block)
    return digest.hexdigest()


def write_new(path: Path, value: object) -> None:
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


def immutable(path: Path) -> os.stat_result:
    assert path.is_absolute() and path.is_file() and not path.is_symlink(), path
    assert path.resolve() == path, path
    info = path.stat()
    assert stat.S_ISREG(info.st_mode) and info.st_nlink == 1, path
    return info


def file_proof(path: Path) -> dict:
    info = immutable(path)
    return {
        "path": str(path),
        "bytes": info.st_size,
        "allocated_bytes": info.st_blocks * 512,
        "device": info.st_dev,
        "inode": info.st_ino,
        "mtime_ns": info.st_mtime_ns,
        "mode": stat.S_IMODE(info.st_mode),
        "hardlink_count": info.st_nlink,
        "sha256": sha256(path),
    }


def selected_paths() -> list[Path]:
    paths = [BAG]
    paths.extend(sorted(
        path for path in RAY_ROOT.rglob("*")
        if path.is_file() and path.suffix in {".bin", ".cdr"}
    ))
    assert len(paths) == EXPECTED_RAW_FILES + 1
    assert sum(path.stat().st_size for path in paths[1:]) == EXPECTED_RAW_BYTES
    assert paths[0].stat().st_size == EXPECTED_BAG_BYTES
    assert all(path.is_relative_to(TRIAL) for path in paths)
    return paths


def validate_authorization() -> dict:
    assert sha256(AUTHORIZATION) == (
        "58f6f7d0c198a551c3c5206bbcb0b004811f1e99c7d58e995e17d2cc4d973d29"
    )
    value = json.loads(AUTHORIZATION.read_text())
    assert value["used_data_delete_allowed"] is True
    assert value["unresolved_unique_data_delete_allowed"] is False
    assert value["morai_termination_or_restart_authorized"] is False
    assert Path(value["allowed_data_root"]) == DATA_ROOT
    return file_proof(AUTHORIZATION)


def validate_completion() -> dict:
    retained = []
    for path, expected in RETAINED_SHA256.items():
        proof = file_proof(path)
        assert proof["sha256"] == expected, path
        retained.append(proof)
    summary = json.loads((TRIAL / "summary.json").read_text())
    assert summary["error"] == (
        "INTENTIONAL_END_DISABLED_PAIR_EXCEPTION_DIAGNOSIS_NO_ENABLE_TRUE_SENT"
    )
    assert summary["stop_confirmed"] is summary["final_stop_confirmed"] is True
    assert summary["restored"] is summary["saved_route_unchanged"] is True
    assert summary["rosbag_exit_code"] == 0
    assert summary["rosbag_metadata_present"] is True
    assert summary["ray_source_archive_exit_code"] == 0
    assert summary["final_parameters"]["enable_drive"] is False
    assert summary["sample_seal"]["terminal_error_rows_preserved"] is True
    d87 = (WORKSPACE / "docs/s4_d_tuple_source_fix_d87.md").read_text()
    assert "tuple/list 예외와 tracker 오류는0건" in d87
    assert "이 오류 수정은 실제 이동에서 재검증됐다" in d87
    return {
        "trial_was_drive_disabled": True,
        "trial_closed_restored_and_stopped": True,
        "moving_fault_captured_elsewhere": True,
        "successor_fix_verified_in_actual_motion": True,
        "retained": retained,
    }


def validate_bag() -> dict:
    connection = sqlite3.connect(f"file:{BAG}?mode=ro&immutable=1", uri=True)
    try:
        assert connection.execute("pragma quick_check").fetchone() == ("ok",)
        messages = connection.execute("select count(*) from messages").fetchone()[0]
        topics = connection.execute("select count(*) from topics").fetchone()[0]
    finally:
        connection.close()
    assert messages == EXPECTED_MESSAGES
    return {"quick_check": "ok", "messages": messages, "topics": topics}


def validate_not_open(selection: list[dict]) -> dict:
    identities = {(row["device"], row["inode"]) for row in selection}
    exact_paths = {row["path"] for row in selection}
    fds, maps = [], []
    for process in Path("/proc").glob("[0-9]*"):
        try:
            for descriptor in (process / "fd").iterdir():
                try:
                    info = descriptor.stat()
                    link = os.readlink(descriptor)
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
                if (info.st_dev, info.st_ino) in identities or link in exact_paths:
                    fds.append({"pid": int(process.name), "fd": descriptor.name, "path": link})
            try:
                lines = (process / "maps").read_text(errors="replace").splitlines()
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                lines = []
            for line in lines:
                if str(TRIAL) in line:
                    maps.append({"pid": int(process.name), "line": line})
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
    assert not fds and not maps, (fds, maps)
    return {"matching_fds": fds, "matching_mmaps": maps, "clear": True}


def validate_no_runtime_dependency() -> dict:
    needles = [str(BAG), str(RAY_ROOT / "raw-cloud-cdr")]
    roots = [WORKSPACE / "ros2_ws", WORKSPACE / "config", WORKSPACE / "tools"]
    hits = []
    for needle in needles:
        result = subprocess.run(
            ["rg", "-l", "-F", "--glob", "!s4_retire_completed_d86_disabled_diagnostic_raw.py",
             needle, *map(str, roots)],
            text=True, capture_output=True, check=False,
        )
        assert result.returncode in (0, 1), result.stderr
        hits.extend(line for line in result.stdout.splitlines() if line)
    assert not hits, hits
    return {"search_roots": list(map(str, roots)), "exact_path_hits": hits}


def validate_protected() -> list[dict]:
    rows = []
    for path, expected in PROTECTED_SHA256.items():
        proof = file_proof(path)
        assert proof["sha256"] == expected, path
        rows.append(proof)
    return rows


def validate() -> dict:
    assert DATA_ROOT.resolve() == DATA_ROOT and TRIAL.resolve() == TRIAL
    assert not MARKER.exists()
    paths = selected_paths()
    selection = [file_proof(path) for path in paths]
    logical = sum(row["bytes"] for row in selection)
    allocated = sum(row["allocated_bytes"] for row in selection)
    return {
        "scope": SCOPE,
        "authorization": validate_authorization(),
        "selection": selection,
        "selection_count": len(selection),
        "logical_bytes": logical,
        "allocated_bytes": allocated,
        "bag_validation": validate_bag(),
        "completion": validate_completion(),
        "open_file_check": validate_not_open(selection),
        "runtime_dependency_check": validate_no_runtime_dependency(),
        "protected_current_r6": validate_protected(),
        "next_trial_required_bytes": NEXT_TRIAL_REQUIRED_BYTES,
        "disk": shutil.disk_usage(WORKSPACE)._asdict(),
        "code_config_map_model_route_git_selected": False,
        "nas_or_external_paths_touched": False,
        "morai_or_ros_process_touched": False,
    }


def dry_run() -> dict:
    assert not PLAN.exists() and not JOURNAL.exists() and not RECEIPT.exists()
    value = validate()
    value.update({
        "mode": "DRY_RUN_FULL_VALIDATION_NO_DELETION",
        "deletion_executed": False,
        "confirmation_required_for_apply": CONFIRMATION,
        "created_ns": time.time_ns(),
    })
    write_new(PLAN, value)
    return value


def apply(confirmation: str) -> dict:
    assert confirmation == CONFIRMATION
    assert PLAN.is_file() and not PLAN.is_symlink()
    assert not JOURNAL.exists() and not RECEIPT.exists() and not MARKER.exists()
    plan_sha = sha256(PLAN)
    prepared = json.loads(PLAN.read_text())
    live = validate()
    assert prepared["scope"] == SCOPE
    assert prepared["mode"] == "DRY_RUN_FULL_VALIDATION_NO_DELETION"
    for key in ("selection", "completion", "bag_validation", "protected_current_r6"):
        assert live[key] == prepared[key], key
    before = shutil.disk_usage(WORKSPACE)._asdict()
    write_new(JOURNAL, {
        "state": "PRE_DELETE_REVALIDATED",
        "scope": SCOPE,
        "prepared_receipt": str(PLAN),
        "prepared_receipt_sha256": plan_sha,
        "selection_count": live["selection_count"],
        "logical_bytes": live["logical_bytes"],
        "allocated_bytes": live["allocated_bytes"],
        "open_fd_and_mmap_clear": True,
        "time_ns": time.time_ns(),
    })
    for row in live["selection"]:
        path = Path(row["path"])
        current = file_proof(path)
        assert current == row
        path.unlink()
    for directory in sorted(
        (path for path in RAY_ROOT.rglob("*") if path.is_dir()),
        key=lambda path: len(path.parts), reverse=True,
    ):
        try:
            directory.rmdir()
        except OSError:
            pass
    for directory in (BAG.parent, RAY_ROOT):
        descriptor = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(descriptor)
        finally:
            os.close(descriptor)
    assert all(not Path(row["path"]).exists() for row in live["selection"])
    retained_after = validate_completion()
    protected_after = validate_protected()
    after = shutil.disk_usage(WORKSPACE)._asdict()
    marker = {
        "scope": SCOPE,
        "raw_data_available": False,
        "bag_database_deleted": True,
        "ray_cdr_bin_deleted": True,
        "manifest_and_results_retained": True,
        "prepared_receipt": str(PLAN),
        "prepared_receipt_sha256": plan_sha,
        "deleted_files": live["selection_count"],
        "logical_bytes_deleted": live["logical_bytes"],
        "completed_ns": time.time_ns(),
    }
    write_new(MARKER, marker)
    value = {
        "scope": SCOPE,
        "mode": "APPLIED_EXACT_LIST_DELETION",
        "prepared_receipt": str(PLAN),
        "prepared_receipt_sha256": plan_sha,
        "deletion_journal": str(JOURNAL),
        "deletion_journal_sha256": sha256(JOURNAL),
        "marker": str(MARKER),
        "marker_sha256": sha256(MARKER),
        "files_deleted": live["selection_count"],
        "logical_bytes_deleted": live["logical_bytes"],
        "allocated_bytes_deleted": live["allocated_bytes"],
        "all_selected_paths_absent": True,
        "before_disk": before,
        "after_disk": after,
        "observed_available_bytes_delta": after["free"] - before["free"],
        "next_trial_required_bytes": NEXT_TRIAL_REQUIRED_BYTES,
        "next_trial_space_requirement_satisfied": after["free"] >= NEXT_TRIAL_REQUIRED_BYTES,
        "retained_after": retained_after,
        "protected_current_r6_after": protected_after,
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
    parser.add_argument("--confirmation", default="")
    args = parser.parse_args()
    value = dry_run() if args.dry_run else apply(args.confirmation)
    print(json.dumps({
        "scope": value["scope"],
        "mode": value["mode"],
        "files": value["files_deleted"] if args.apply else value["selection_count"],
        "allocated_bytes": (
            value["allocated_bytes_deleted"] if args.apply
            else value["allocated_bytes"]
        ),
        "receipt": str(RECEIPT if args.apply else PLAN),
    }, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

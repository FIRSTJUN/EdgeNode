#!/usr/bin/env python3
"""Retire only completed D95 ray/CDR payload bytes.

The D95 failure was fully reduced, the D96 successor fix is preserved, and the
closed D95 rosbag database has already been retired under a separate receipt.
This tool deliberately selects only regular ``.bin`` and ``.cdr`` files below
the exact D95 ray archive.  Its manifest, result JSON, reports, samples, source
snapshots, runtime archives, code, maps and configuration remain untouched.

``--dry-run`` hashes every selected file and writes a new immutable plan.
``--apply`` revalidates that exact plan, verifies that no process has the data
open, and unlinks only the planned files.  It never sends a process signal.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import stat
import subprocess
import time


WORKSPACE = Path("/workspace")
DATA_ROOT = WORKSPACE / "local_data/s4_d_fixed_sensor_20261120"
D95_ROOT = DATA_ROOT / "d95_new_account_recovery_r2"
TRIAL = D95_ROOT / "d95_native_fixed_start5_npc25_k5_pass20_r2"
RAY_ROOT = TRIAL / "ray-source-archive"
AUTHORIZATION = (
    WORKSPACE / "local_data/experiment_retirement_20261123/user-authorization.json"
)
R6_ROOT = (
    DATA_ROOT
    / "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124/"
    "control_recovery_identity_split_r6_20261124"
)
PRIOR_BAG_RECEIPT = R6_ROOT / "d95-completed-bag-retirement-r1.json"
PLAN = R6_ROOT / "d95-completed-ray-cdr-retirement-r2.prepared.json"
JOURNAL = R6_ROOT / "d95-completed-ray-cdr-retirement-r2.deleted.jsonl"
RECEIPT = R6_ROOT / "d95-completed-ray-cdr-retirement-r2.json"
MARKER = TRIAL / "RAW_RAY_CDR_RETIRED_D95_20261124.json"
SCOPE = "COMPLETED_ANALYZED_D95_RAY_CDR_BIN_ONLY_20261124"
CONFIRMATION = SCOPE
NEXT_TRIAL_REQUIRED_BYTES = 16_860_357_512
EXPECTED_FILES = 2_945
EXPECTED_LOGICAL_BYTES = 3_497_293_707
EXPECTED_ALLOCATED_BYTES = 3_505_459_200
EXPECTED_SUFFIX_COUNTS = {".bin": 1_178, ".cdr": 1_767}

PINNED_SHA256 = {
    AUTHORIZATION:
        "58f6f7d0c198a551c3c5206bbcb0b004811f1e99c7d58e995e17d2cc4d973d29",
    PRIOR_BAG_RECEIPT:
        "6d97835f10199bb0597b8461f6a7b21e399336b014cf5025fc7494bbbb1599b4",
    TRIAL / "summary.json":
        "3195099c82995bf99d0738edab19f352544be216aed17fdf4af670ef348ec310",
    D95_ROOT / "first-actual-admission-bottleneck-analysis-r1.json":
        "5ec89ce1551ce246740b6d0c03e89e40bf28c2c91d07cfdfca16c04da3ff1024",
    WORKSPACE / "docs/s4_d_follow_geometry_refresh_d96.md":
        "052e8cc7e3a2457bdbb2930f36258beb84814b457e32c18ac8e92ce00b70a5b1",
    D95_ROOT / "d95-owned-stop-after-first-actual.json":
        "7ce2e9c3285a327dbfdabf41e3d014bd9aa5340e513fd8325649a27ee82eb5bb",
    RAY_ROOT / "manifest.json":
        "f14da14095762f1b34d59e88c1ae82a4f27a2de0073d710b88f0c1e1df53c024",
    TRIAL / "samples-finalized.jsonl":
        "84188b0e89afee3bbd6ce1f16f6ec415f66c9e2dd124dccc36f9d9dec2057aa6",
}


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while block := stream.read(8 * 1024 * 1024):
            digest.update(block)
    return digest.hexdigest()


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


def immutable_file(path: Path, *, allow_hardlink: bool = False) -> os.stat_result:
    assert path.is_absolute() and path.is_file() and not path.is_symlink(), path
    assert path.resolve() == path, path
    info = path.stat()
    assert stat.S_ISREG(info.st_mode), path
    if not allow_hardlink:
        assert info.st_nlink == 1, path
    return info


def file_proof(path: Path, *, allow_hardlink: bool = False) -> dict:
    info = immutable_file(path, allow_hardlink=allow_hardlink)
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


def validate_scope() -> None:
    assert WORKSPACE.resolve() == WORKSPACE
    assert DATA_ROOT.resolve() == DATA_ROOT and DATA_ROOT.is_dir()
    assert D95_ROOT.resolve() == D95_ROOT and D95_ROOT.is_dir()
    assert TRIAL.resolve() == TRIAL and TRIAL.is_dir()
    assert RAY_ROOT.resolve() == RAY_ROOT and RAY_ROOT.is_dir()
    assert RAY_ROOT.is_relative_to(DATA_ROOT)
    assert not RAY_ROOT.is_symlink()
    assert not MARKER.exists()


def selected_paths() -> list[Path]:
    paths = sorted(
        path for path in RAY_ROOT.rglob("*")
        if path.is_file() and path.suffix in {".bin", ".cdr"}
    )
    suffix_counts = {
        suffix: sum(path.suffix == suffix for path in paths)
        for suffix in EXPECTED_SUFFIX_COUNTS
    }
    assert len(paths) == EXPECTED_FILES
    assert suffix_counts == EXPECTED_SUFFIX_COUNTS
    assert sum(path.stat().st_size for path in paths) == EXPECTED_LOGICAL_BYTES
    assert sum(path.stat().st_blocks * 512 for path in paths) == EXPECTED_ALLOCATED_BYTES
    for path in paths:
        assert path.is_relative_to(RAY_ROOT), path
        assert path.suffix in {".bin", ".cdr"}, path
        assert path.resolve() == path and not path.is_symlink(), path
        parent = path.parent
        while parent != RAY_ROOT:
            assert parent.is_dir() and not parent.is_symlink(), parent
            parent = parent.parent
        immutable_file(path)
    return paths


def validate_pinned_completion() -> dict:
    proofs = []
    for path, expected in PINNED_SHA256.items():
        proof = file_proof(
            path, allow_hardlink=(path == TRIAL / "samples-finalized.jsonl"))
        assert proof["sha256"] == expected, path
        proofs.append(proof)

    authorization = json.loads(AUTHORIZATION.read_text())
    assert authorization["used_data_delete_allowed"] is True
    assert authorization["unresolved_unique_data_delete_allowed"] is False
    assert authorization["morai_termination_or_restart_authorized"] is False
    assert Path(authorization["project_root"]) == WORKSPACE
    assert Path(authorization["allowed_data_root"]) == DATA_ROOT

    prior = json.loads(PRIOR_BAG_RECEIPT.read_text())
    assert prior["scope"] == "COMPLETED_ANALYZED_D95_CLOSED_ROSBAG_DB_ONLY_20261124"
    assert prior["mode"] == "APPLIED_EXACT_ONE_FILE_DELETION"
    assert prior["files_deleted"] == 1 and prior["target_absent"] is True
    assert prior["code_config_map_model_route_git_deleted"] is False
    assert prior["nas_or_external_paths_touched"] is False
    assert prior["morai_or_ros_process_touched"] is False
    assert not (TRIAL / "bag/bag_0.db3").exists()

    summary = json.loads((TRIAL / "summary.json").read_text())
    assert summary["error"] == (
        "D dynamic overtake and NORMAL return not completed within supervision duration")
    assert summary["stop_confirmed"] is True
    assert summary["restored"] is summary["saved_route_unchanged"] is True
    assert summary["rosbag_exit_code"] == 0
    assert summary["ray_source_archive_exit_code"] == 0
    assert summary["sample_seal"]["canonical_source"] == "samples-finalized.jsonl"

    analysis = json.loads(
        (D95_ROOT / "first-actual-admission-bottleneck-analysis-r1.json").read_text())
    assert analysis["safety_bounds_not_to_be_narrowed"] is True
    assert analysis["rejections"]["D_PREPARED_APPROACH_CONSUMED"] == 70
    assert "폐기·재준비" in analysis["candidate_next_change"]

    d96 = (WORKSPACE / "docs/s4_d_follow_geometry_refresh_d96.md").read_text()
    assert "변경은 D의 선택적 준비 경로 관리에 한정한다" in d96
    assert "이 처리는 진입 허가를 부여하지 않는다" in d96

    stop = json.loads((D95_ROOT / "d95-owned-stop-after-first-actual.json").read_text())
    assert stop["parameters_before_stop"]["enable_drive"] is False
    assert stop["control_publishers_after_stop"] == 0
    assert stop["before"]["values"]["/ctrl_cmd"]["brake"] >= .6
    assert abs(stop["before"]["values"]["/ego_vehicle_status"]["speed_kmh"]) < .001

    return {
        "failure_analysis_complete": True,
        "bounded_successor_fix_documented": True,
        "closed_recorders": True,
        "owned_stack_stopped_without_morai_signal": True,
        "prior_bag_retirement_complete": True,
        "retained_pinned_files": proofs,
    }


def validate_not_open(selection: list[dict]) -> dict:
    identities = {(row["device"], row["inode"]) for row in selection}
    exact_paths = {row["path"] for row in selection}
    matching_fds, matching_mmaps, matching_cmdlines = [], [], []
    for process in Path("/proc").glob("[0-9]*"):
        try:
            pid = int(process.name)
            for descriptor in (process / "fd").iterdir():
                try:
                    info = descriptor.stat()
                    link = os.readlink(descriptor)
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
                if (info.st_dev, info.st_ino) in identities or link in exact_paths:
                    matching_fds.append(
                        {"pid": pid, "fd": descriptor.name, "path": link})
            try:
                lines = (process / "maps").read_text(errors="replace").splitlines()
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                lines = []
            for line in lines:
                if str(RAY_ROOT) in line:
                    matching_mmaps.append({"pid": pid, "line": line})
            try:
                raw = (process / "cmdline").read_bytes()
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                raw = b""
            command = raw.replace(b"\0", b" ").decode(errors="replace")
            if str(RAY_ROOT) in command or str(TRIAL) in command:
                matching_cmdlines.append({"pid": pid, "command": command})
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
    assert not matching_fds, matching_fds
    assert not matching_mmaps, matching_mmaps
    assert not matching_cmdlines, matching_cmdlines
    return {
        "matching_fds": matching_fds,
        "matching_mmaps": matching_mmaps,
        "matching_process_cmdlines": matching_cmdlines,
        "clear": True,
    }


def validate_no_runtime_dependency() -> dict:
    roots = [WORKSPACE / "ros2_ws", WORKSPACE / "config", WORKSPACE / "tools"]
    result = subprocess.run(
        ["rg", "-l", "-F", "--glob", "!s4_retire_completed_d95_ray_cdr.py",
         str(RAY_ROOT), *map(str, roots)],
        text=True, capture_output=True, check=False)
    assert result.returncode in (0, 1), result.stderr
    hits = [line for line in result.stdout.splitlines() if line]
    assert not hits, hits
    return {
        "search_roots": list(map(str, roots)),
        "exact_archive_path_hits": hits,
        "current_runtime_independent_of_d95_raw": True,
    }


def validate() -> dict:
    validate_scope()
    paths = selected_paths()
    selection = [file_proof(path) for path in paths]
    logical = sum(row["bytes"] for row in selection)
    allocated = sum(row["allocated_bytes"] for row in selection)
    assert logical == EXPECTED_LOGICAL_BYTES
    assert allocated == EXPECTED_ALLOCATED_BYTES
    return {
        "scope": SCOPE,
        "selection": selection,
        "selection_count": len(selection),
        "suffix_counts": EXPECTED_SUFFIX_COUNTS,
        "logical_bytes": logical,
        "allocated_bytes": allocated,
        "completion": validate_pinned_completion(),
        "open_and_process_check": validate_not_open(selection),
        "runtime_dependency_check": validate_no_runtime_dependency(),
        "disk": shutil.disk_usage(WORKSPACE)._asdict(),
        "retained_manifest": str(RAY_ROOT / "manifest.json"),
        "result_json_reports_and_samples_selected": False,
        "code_config_map_model_route_git_selected": False,
        "nas_or_external_paths_touched": False,
        "morai_or_ros_process_touched": False,
    }


def dry_run() -> dict:
    assert not PLAN.exists() and not JOURNAL.exists() and not RECEIPT.exists()
    value = validate()
    value.update({
        "mode": "DRY_RUN_FULL_BYTE_PLAN_NO_DELETION",
        "deletion_executed": False,
        "confirmation_required_for_apply": CONFIRMATION,
        "created_ns": time.time_ns(),
    })
    write_new(PLAN, value)
    return value


def append_journal(stream, value: dict, *, sync: bool = False) -> None:
    stream.write(json.dumps(value, ensure_ascii=False, separators=(",", ":")) + "\n")
    if sync:
        stream.flush()
        os.fsync(stream.fileno())


def apply(confirmation: str) -> dict:
    assert confirmation == CONFIRMATION
    assert PLAN.is_file() and not PLAN.is_symlink()
    assert not JOURNAL.exists() and not RECEIPT.exists() and not MARKER.exists()
    prepared_sha = sha256(PLAN)
    prepared = json.loads(PLAN.read_text())
    live = validate()
    assert prepared["scope"] == SCOPE
    assert prepared["mode"] == "DRY_RUN_FULL_BYTE_PLAN_NO_DELETION"
    for key in (
            "selection", "selection_count", "suffix_counts", "logical_bytes",
            "allocated_bytes", "completion", "runtime_dependency_check"):
        assert live[key] == prepared[key], key
    before = shutil.disk_usage(WORKSPACE)._asdict()
    deleted = 0
    with JOURNAL.open("x", encoding="utf-8") as stream:
        append_journal(stream, {
            "event": "PRE_DELETE_REVALIDATED",
            "scope": SCOPE,
            "prepared_receipt": str(PLAN),
            "prepared_receipt_sha256": prepared_sha,
            "selection_count": live["selection_count"],
            "logical_bytes": live["logical_bytes"],
            "allocated_bytes": live["allocated_bytes"],
            "open_fd_mmap_and_process_cmdline_clear": True,
            "time_ns": time.time_ns(),
        }, sync=True)
        for row in live["selection"]:
            path = Path(row["path"])
            assert file_proof(path) == row
            path.unlink()
            deleted += 1
            append_journal(stream, {
                "event": "DELETED",
                "index": deleted,
                "path": row["path"],
                "bytes": row["bytes"],
                "allocated_bytes": row["allocated_bytes"],
                "sha256": row["sha256"],
                "device": row["device"],
                "inode": row["inode"],
                "time_ns": time.time_ns(),
            }, sync=(deleted % 64 == 0))
        append_journal(stream, {
            "event": "ALL_SELECTED_FILES_DELETED",
            "files_deleted": deleted,
            "time_ns": time.time_ns(),
        }, sync=True)

    removed_directories = []
    for directory in sorted(
            (path for path in RAY_ROOT.rglob("*") if path.is_dir()),
            key=lambda path: len(path.parts), reverse=True):
        try:
            directory.rmdir()
            removed_directories.append(str(directory))
        except OSError:
            pass
    descriptor = os.open(RAY_ROOT, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)

    assert deleted == EXPECTED_FILES
    assert all(not Path(row["path"]).exists() for row in live["selection"])
    assert (RAY_ROOT / "manifest.json").is_file()
    retained_after = validate_pinned_completion()
    assert not list(RAY_ROOT.rglob("*.bin"))
    assert not list(RAY_ROOT.rglob("*.cdr"))
    after = shutil.disk_usage(WORKSPACE)._asdict()
    marker = {
        "scope": SCOPE,
        "ray_cdr_raw_available": False,
        "manifest_result_json_reports_samples_preserved": True,
        "prepared_receipt": str(PLAN),
        "prepared_receipt_sha256": prepared_sha,
        "files_deleted": deleted,
        "logical_bytes_deleted": live["logical_bytes"],
        "allocated_bytes_deleted": live["allocated_bytes"],
        "completed_ns": time.time_ns(),
    }
    write_new(MARKER, marker)
    value = {
        "scope": SCOPE,
        "mode": "APPLIED_EXACT_RAY_CDR_LIST_DELETION",
        "prepared_receipt": str(PLAN),
        "prepared_receipt_sha256": prepared_sha,
        "deletion_journal": str(JOURNAL),
        "deletion_journal_sha256": sha256(JOURNAL),
        "marker": str(MARKER),
        "marker_sha256": sha256(MARKER),
        "files_deleted": deleted,
        "logical_bytes_deleted": live["logical_bytes"],
        "allocated_bytes_deleted": live["allocated_bytes"],
        "all_selected_paths_absent": True,
        "removed_empty_directories": removed_directories,
        "before_disk": before,
        "after_disk": after,
        "observed_available_bytes_delta": after["free"] - before["free"],
        "next_trial_required_bytes": NEXT_TRIAL_REQUIRED_BYTES,
        "next_trial_space_requirement_satisfied": (
            after["free"] >= NEXT_TRIAL_REQUIRED_BYTES),
        "retained_after": retained_after,
        "manifest_result_json_reports_samples_preserved": True,
        "code_config_map_model_route_git_deleted": False,
        "nas_or_external_paths_touched": False,
        "morai_or_ros_process_touched": False,
        "completed_ns": time.time_ns(),
    }
    write_new(RECEIPT, value)
    return value


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dry-run", action="store_true")
    mode.add_argument("--apply", action="store_true")
    parser.add_argument("--confirm", default="")
    args = parser.parse_args()
    if args.dry_run:
        assert not args.confirm
        value = dry_run()
    else:
        value = apply(args.confirm)
    print(json.dumps({
        "scope": value["scope"],
        "mode": value["mode"],
        "selection_count": value.get("selection_count", value.get("files_deleted")),
        "logical_bytes": value.get("logical_bytes", value.get("logical_bytes_deleted")),
        "allocated_bytes": value.get(
            "allocated_bytes", value.get("allocated_bytes_deleted")),
        "receipt": str(PLAN if args.dry_run else RECEIPT),
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()

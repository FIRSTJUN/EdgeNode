#!/usr/bin/env python3
"""Retire only the closed, analyzed D90 raw representations.

The D90 failure, all result JSON/logs, canonical samples, metadata, manifest,
source snapshots, route, and runtime receipts remain.  Only the exact closed
rosbag database, archived ray CDR/bin payloads, and duplicate live stream are
candidates.  Current D100 unresolved trials are explicitly out of scope.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import stat
import time


DATA_ROOT = Path("/workspace/local_data/s4_d_fixed_sensor_20261120")
TRIAL = DATA_ROOT / "d90_queued_fixed_start5_npc25_k5_pass20_r2"
RETIREMENT_ROOT = Path("/workspace/local_data/experiment_retirement_20261123")
AUTHORIZATION = RETIREMENT_ROOT / "user-authorization.json"
SCOPE = "COMPLETED_D90_FAILURE_RAW_BAG_RAY_CDR_STREAM_ONLY_20261124"
TAG = "d90-queued-first-r2"
CONFIRMATION = "COMPLETED_D90_ONLY_DELETE_2909_FILES_6567433880_BYTES"
EXPECTED_COUNTS = {"bag_db3": 1, "cdr": 1744, "ray_bin": 1163, "stream": 1}
EXPECTED_LOGICAL_BYTES = 6_567_433_880
FOLLOWUP_SHA256 = {
    DATA_ROOT / "d91-original-d90-fresh-space-opportunities-r1.json":
        "56301168cbf1a324c727fc68e39c7d81fa610a3f93b9720922769e33df1f9c3b",
    DATA_ROOT / "d91-original-d90-native-handoff-opportunities-r2.json":
        "c8f7545776903e07e482005f177fbffc5fe4b140a12709e19057e977ec83abfd",
    Path("/workspace/docs/s4_d_normal_transaction_d90.md"):
        "2878b3b2d0d86b0874c7aa5644e9993b5bade809f7205ea816bb71144704830c",
    Path("/workspace/docs/s4_d_warmup_native_handoff_d91.md"):
        "b24327298561609f4cf6434bd2d392efd45c38b66c01b1a2ed61f13a11c44855",
}
PROTECTED_UNRESOLVED = (
    DATA_ROOT / "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124/control_recovery_actual_r2_20261124",
    DATA_ROOT / "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124/control_recovery_tracefree_r3b_20261124",
    DATA_ROOT / "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124/control_recovery_authoritative_raw_r4_20261124",
    DATA_ROOT / "d100_source_ready_wakeup_20261122_r8",
    DATA_ROOT / "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124/"
    "control_recovery_actor_truth_retry_r7b_20261124",
    DATA_ROOT / "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124/"
    "control_recovery_actor_truth_retry_r7b_20261124/"
    "case1_actor_truth_retry_trial_r7b",
)
NO_RUNTIME_DEPENDENCY_ROOTS = (
    Path("/workspace/ros2_ws/src/edgenode_dynamic_overtake"),
    Path("/workspace/ros2_ws/src/edgenode_bringup"),
    PROTECTED_UNRESOLVED[-2],
    PROTECTED_UNRESOLVED[-1],
)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while block := stream.read(8 * 1024 * 1024):
            digest.update(block)
    return digest.hexdigest()


def load(path: Path) -> object:
    return json.loads(path.read_text())


def write_new(path: Path, value: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())


def proof(path: Path) -> dict:
    info = path.stat()
    return {
        "path": str(path),
        "sha256": sha256(path),
        "bytes": info.st_size,
        "allocated_bytes": info.st_blocks * 512,
        "device": info.st_dev,
        "inode": info.st_ino,
        "nlink": info.st_nlink,
        "mode": stat.S_IMODE(info.st_mode),
        "mtime_ns": info.st_mtime_ns,
    }


def audit(stem: str) -> Path:
    return TRIAL / f"{stem}-{TAG}.json"


def validate_no_runtime_dependency() -> dict:
    token = TRIAL.name.encode()
    checked_files = 0
    checked_bytes = 0
    for root in NO_RUNTIME_DEPENDENCY_ROOTS:
        assert root.is_dir(), root
        for path in root.rglob("*"):
            if not path.is_file() or path.is_symlink():
                continue
            checked_files += 1
            checked_bytes += path.stat().st_size
            with path.open("rb") as stream:
                while block := stream.read(8 * 1024 * 1024):
                    assert token not in block, f"current dependency on D90: {path}"
    return {
        "roots": [str(path) for path in NO_RUNTIME_DEPENDENCY_ROOTS],
        "checked_files": checked_files,
        "checked_bytes": checked_bytes,
        "D90_trial_name_references": 0,
    }


def validate_closed_and_analyzed() -> dict:
    paths = {
        "summary": TRIAL / "summary.json",
        "closed_exits": audit("closed-independent-audit-exits"),
        "strict": audit("strict-safety"),
        "dynamic": audit("dynamic-overtake-audit"),
        "mission": audit("final-mission-audit"),
        "tracking": audit("tracking-analysis"),
        "ray": audit("rear-ray-transport-audit"),
        "raw_cdr": audit("raw-cdr-source-audit"),
        "imu": audit("original-imu-transport-audit"),
        "whole_view": audit("whole-view-identity-audit"),
        "canonical_samples": TRIAL / "samples-finalized.jsonl",
        "canonical_alias": TRIAL / "samples.jsonl",
        "stream": TRIAL / "samples-stream.jsonl",
        "bag_metadata": TRIAL / "bag/metadata.yaml",
        "ray_manifest": TRIAL / "ray-source-archive/manifest.json",
    }
    assert all(path.is_file() and not path.is_symlink() for path in paths.values())

    summary = load(paths["summary"])
    assert isinstance(summary, dict)
    assert summary["error"] == "D trial reached an emergency stop"
    assert summary["phases"] == ["NORMAL"]
    assert summary.get("dynamic_completed", 0) == 0
    assert summary["stop_confirmed"] is True
    assert summary["final_stop_confirmed"] is True
    assert summary["restored"] is True
    assert summary["rosbag_exit_code"] == 0
    assert summary["rosbag_metadata_present"] is True
    assert summary["ray_source_archive_exit_code"] == 0

    exits = load(paths["closed_exits"])
    assert isinstance(exits, list) and len(exits) == 6
    assert [row["exit_code"] for row in exits] == [0, 1, 0, 1, 0, 0]
    dynamic = load(paths["dynamic"])
    assert dynamic["success"] is False and dynamic["dynamic_completed"] == 0
    assert dynamic["stop_confirmed"] is True and dynamic["restored"] is True
    assert dynamic["maximum_truth_rpc_clock_error_s"] < 0.15
    mission = load(paths["mission"])
    assert mission["collision_messages"] == 0
    assert mission["unexpected_empty_path_messages"] == 0
    assert mission["road_containment_unproven_frames"] == 0
    assert mission["sensor_hold_messages"] == 7
    assert len(mission["armed_sensor_hold_events"]) == 1
    assert mission["armed_sensor_hold_events"][0]["reason"] == "SENSOR_SOURCE_STALE"
    assert mission["source_age_max_s"] > 0.6
    strict = load(paths["strict"])
    assert strict["all_six_zero"] is False
    tracking = load(paths["tracking"])
    assert tracking["success"] is True and tracking["source_ready_fraction"] == 1.0
    assert load(paths["raw_cdr"])["success"] is True
    assert load(paths["imu"])["success"] is True
    assert load(paths["ray"])["success"] is False
    assert load(paths["whole_view"])["success"] is False

    canonical = paths["canonical_samples"].stat()
    alias = paths["canonical_alias"].stat()
    stream = paths["stream"].stat()
    assert (canonical.st_dev, canonical.st_ino) == (alias.st_dev, alias.st_ino)
    assert canonical.st_nlink == 2 and alias.st_nlink == 2
    assert (stream.st_dev, stream.st_ino) != (canonical.st_dev, canonical.st_ino)

    authorization = load(AUTHORIZATION)
    assert authorization["used_data_delete_allowed"] is True
    assert authorization["unresolved_unique_data_delete_allowed"] is False
    assert Path(authorization["allowed_data_root"]) == DATA_ROOT
    for path, expected in FOLLOWUP_SHA256.items():
        assert sha256(path) == expected
    assert all(path.is_dir() for path in PROTECTED_UNRESOLVED)

    evidence = {name: proof(path) for name, path in paths.items()}
    evidence["authorization"] = proof(AUTHORIZATION)
    evidence["followup"] = {
        str(path): proof(path) for path in FOLLOWUP_SHA256
    }
    evidence["current_runtime_and_case1_no_D90_dependency"] = (
        validate_no_runtime_dependency()
    )
    return evidence


def candidate_groups() -> dict[str, list[Path]]:
    groups = {
        "bag_db3": sorted(TRIAL.glob("bag/bag_*.db3")),
        "cdr": sorted(TRIAL.glob("ray-source-archive/**/*.cdr")),
        "ray_bin": sorted(TRIAL.glob("ray-source-archive/**/*.bin")),
        "stream": [TRIAL / "samples-stream.jsonl"],
    }
    assert {name: len(paths) for name, paths in groups.items()} == EXPECTED_COUNTS
    rows = [path for paths in groups.values() for path in paths]
    assert len(rows) == len(set(rows))
    for path in rows:
        assert path.is_file() and not path.is_symlink()
        assert path.resolve() == path and path.is_relative_to(TRIAL)
        assert path.is_relative_to(DATA_ROOT)
        assert all(not path.is_relative_to(root) for root in PROTECTED_UNRESOLVED)
        assert path.stat().st_nlink == 1
    bag = set(groups["bag_db3"])
    assert {
        path for path in (TRIAL / "bag").iterdir() if path.is_file()
    } == bag | {TRIAL / "bag/metadata.yaml"}
    ray = set(groups["cdr"]) | set(groups["ray_bin"])
    assert {
        path for path in (TRIAL / "ray-source-archive").rglob("*") if path.is_file()
    } == ray | {TRIAL / "ray-source-archive/manifest.json"}
    return groups


def verify_not_open(rows: list[dict]) -> None:
    identities = {(row["device"], row["inode"]) for row in rows}
    prefix = str(TRIAL) + "/"
    for process in Path("/proc").glob("[0-9]*"):
        try:
            cmdline = (process / "cmdline").read_bytes().replace(b"\0", b" ")
            assert str(TRIAL).encode() not in cmdline, (
                f"running command references D90 trial: {process.name}"
            )
            for descriptor in (process / "fd").iterdir():
                try:
                    target = os.readlink(descriptor)
                    info = descriptor.stat()
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
                assert not target.startswith(prefix), (
                    f"open D90 trial file: {process.name}:{target}"
                )
                assert (info.st_dev, info.st_ino) not in identities, (
                    f"open selected inode: {process.name}:{target}"
                )
            try:
                mappings = (process / "maps").read_text(errors="replace").splitlines()
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                mappings = []
            assert not any(prefix in line for line in mappings), (
                f"mapped D90 trial file: {process.name}"
            )
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue


def retained_files(selected: set[Path]) -> list[Path]:
    return sorted(
        path for path in TRIAL.rglob("*")
        if path.is_file() and not path.is_symlink() and path not in selected
    )


def create_plan(output: Path) -> dict:
    assert not output.exists()
    evidence = validate_closed_and_analyzed()
    groups = candidate_groups()
    paths = [path for rows in groups.values() for path in rows]
    files = [proof(path) for path in paths]
    assert sum(row["bytes"] for row in files) == EXPECTED_LOGICAL_BYTES
    assert len({(row["device"], row["inode"]) for row in files}) == len(files)
    verify_not_open(files)
    retained = [proof(path) for path in retained_files(set(paths))]
    value = {
        "scope": SCOPE,
        "target": str(TRIAL),
        "analysis_complete_reason": (
            "D90 종료 실패의 경로 공간 부족 및 후반 SENSOR_SOURCE_STALE 원인이 "
            "결과/문서에 보존되고 D91 이후 후속 분석과 D100 검증으로 이관되었으며 "
            "현재 코드와 Case1이 이 원본 표현에 의존하지 않음"
        ),
        "historically_unresolved_now_closed": True,
        "protected_unresolved_roots": [str(path) for path in PROTECTED_UNRESOLVED],
        "protected_unresolved_untouched": True,
        "evidence": evidence,
        "files": files,
        "retained": retained,
        "selected_counts": {name: len(rows) for name, rows in groups.items()}
        | {"total": len(files)},
        "logical_bytes": sum(row["bytes"] for row in files),
        "allocated_bytes": sum(row["allocated_bytes"] for row in files),
        "before_disk": shutil.disk_usage("/workspace")._asdict(),
        "open_fd_and_mmap_clear": True,
        "canonical_samples_results_metadata_manifests_sources_retained": True,
        "created_ns": time.time_ns(),
    }
    write_new(output, value)
    return value


def validate_plan(plan_path: Path) -> dict:
    plan = load(plan_path)
    assert plan["scope"] == SCOPE and plan["target"] == str(TRIAL)
    validate_closed_and_analyzed()
    groups = candidate_groups()
    live = [path for rows in groups.values() for path in rows]
    assert [str(path) for path in live] == [row["path"] for row in plan["files"]]
    assert plan["logical_bytes"] == EXPECTED_LOGICAL_BYTES
    for row in plan["files"]:
        path = Path(row["path"])
        info = path.stat()
        assert stat.S_ISREG(info.st_mode) and not path.is_symlink()
        assert (
            info.st_dev, info.st_ino, info.st_size, info.st_blocks * 512,
            info.st_nlink, stat.S_IMODE(info.st_mode), info.st_mtime_ns,
        ) == (
            row["device"], row["inode"], row["bytes"], row["allocated_bytes"],
            row["nlink"], row["mode"], row["mtime_ns"],
        )
        assert sha256(path) == row["sha256"]
    for row in plan["retained"]:
        path = Path(row["path"])
        assert path.is_file() and not path.is_symlink()
        assert sha256(path) == row["sha256"]
    verify_not_open(plan["files"])
    return {
        "scope": SCOPE,
        "plan": str(plan_path),
        "plan_sha256": sha256(plan_path),
        "verified_files": len(plan["files"]),
        "logical_bytes": plan["logical_bytes"],
        "allocated_bytes": plan["allocated_bytes"],
        "open_fd_and_mmap_clear": True,
        "protected_unresolved_untouched": True,
        "verified_ns": time.time_ns(),
    }


def verify_row(row: dict) -> None:
    path = Path(row["path"])
    info = path.stat()
    assert stat.S_ISREG(info.st_mode) and not path.is_symlink()
    assert (
        info.st_dev, info.st_ino, info.st_size, info.st_blocks * 512,
        info.st_nlink, stat.S_IMODE(info.st_mode), info.st_mtime_ns,
    ) == (
        row["device"], row["inode"], row["bytes"], row["allocated_bytes"],
        row["nlink"], row["mode"], row["mtime_ns"],
    )
    assert sha256(path) == row["sha256"]


def apply_plan(plan_path: Path, receipt: Path, confirmation: str) -> dict:
    assert confirmation == CONFIRMATION, "explicit D90 deletion confirmation mismatch"
    assert not receipt.exists()
    verification = validate_plan(plan_path)
    plan = load(plan_path)
    before = shutil.disk_usage("/workspace")._asdict()
    journal = receipt.with_suffix(".deleted.jsonl")
    assert not journal.exists()
    with journal.open("x", encoding="utf-8") as stream:
        for row in plan["files"]:
            verify_row(row)
            stream.write(json.dumps({
                "event": "verified_immediately_before_unlink",
                **row,
            }, ensure_ascii=False) + "\n")
            stream.flush()
            os.fsync(stream.fileno())
            Path(row["path"]).unlink()
            stream.write(json.dumps({
                "event": "deleted",
                "path": row["path"],
                "sha256": row["sha256"],
                "bytes": row["bytes"],
                "allocated_bytes": row["allocated_bytes"],
            }, ensure_ascii=False) + "\n")
            stream.flush()
            os.fsync(stream.fileno())
    assert all(not Path(row["path"]).exists() for row in plan["files"])
    for row in plan["retained"]:
        assert sha256(Path(row["path"])) == row["sha256"]
    assert all(path.is_dir() for path in PROTECTED_UNRESOLVED)
    after = shutil.disk_usage("/workspace")._asdict()
    result = {
        **verification,
        "receipt_scope": SCOPE,
        "deleted_files": len(plan["files"]),
        "deleted_counts": plan["selected_counts"],
        "logical_bytes_removed": plan["logical_bytes"],
        "allocated_bytes_listed": plan["allocated_bytes"],
        "before_disk": before,
        "after_disk": after,
        "observed_free_bytes_increase": after["free"] - before["free"],
        "journal": str(journal),
        "all_retained_reverified": True,
        "protected_unresolved_untouched": True,
        "completed_ns": time.time_ns(),
    }
    write_new(receipt, result)
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("plan", "verify", "apply"))
    parser.add_argument("--plan", required=True, type=Path)
    parser.add_argument("--receipt", type=Path)
    parser.add_argument("--confirm")
    args = parser.parse_args()
    if args.action == "plan":
        result = create_plan(args.plan)
    elif args.action == "verify":
        result = validate_plan(args.plan)
    else:
        assert args.receipt is not None
        assert args.confirm is not None
        result = apply_plan(args.plan, args.receipt, args.confirm)
    print(json.dumps({
        key: value for key, value in result.items()
        if key not in {"files", "retained", "evidence"}
    }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()

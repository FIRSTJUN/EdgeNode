#!/usr/bin/env python3
"""Retire only the analyzed raw bag/ray payload of completed D100 case2.

The target and every permitted filename are intentionally fixed.  Current
R2/R3b failures, compact samples, JSON reports, manifests, metadata and source
snapshots are never deletion candidates.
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


BASE = Path(
    "/workspace/local_data/s4_d_fixed_sensor_20261120/"
    "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124"
)
ROOT = BASE / "control_recovery_actual_20261124"
TRIAL = ROOT / "random_route_2026112206_02"
PROTECTED = (
    BASE / "control_recovery_actual_r2_20261124",
    BASE / "control_recovery_tracefree_r3b_20261124",
)
AUTHORIZATION = Path(
    "/workspace/local_data/experiment_retirement_20261123/"
    "user-authorization.json"
)
REPORT = Path("/workspace/docs/s4_d_timing_trace_d100.md")
SCOPE = "COMPLETED_D100_CONTROL_RECOVERY_CASE2_RAW_BAG_RAY_ONLY_20261124"
EXPECTED_COUNTS = {"bag": 51, "ray": 2666}


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while block := stream.read(8 * 1024 * 1024):
            digest.update(block)
    return digest.hexdigest()


def proof(path: Path) -> dict:
    info = path.stat()
    return {
        "path": str(path),
        "sha256": sha256(path),
        "bytes": info.st_size,
        "allocated_bytes": info.st_blocks * 512,
        "device": info.st_dev,
        "inode": info.st_ino,
        "mode": stat.S_IMODE(info.st_mode),
        "mtime_ns": info.st_mtime_ns,
    }


def write_new(path: Path, value: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())


def load(path: Path) -> dict:
    value = json.loads(path.read_text())
    assert isinstance(value, dict), path
    return value


def candidates() -> list[Path]:
    assert TRIAL.is_dir() and TRIAL.resolve() == TRIAL
    for protected in PROTECTED:
        assert protected.is_dir() and protected.resolve() == protected
    bag = sorted((TRIAL / "bag").glob("bag_*.db3.zstd"))
    ray = sorted((TRIAL / "ray-source-archive/blobs").glob("*.zst"))
    assert len(bag) == EXPECTED_COUNTS["bag"]
    assert len(ray) == EXPECTED_COUNTS["ray"]
    rows = bag + ray
    for path in rows:
        assert path.is_file() and not path.is_symlink()
        assert path.resolve() == path and path.is_relative_to(TRIAL)
        assert all(not path.is_relative_to(root) for root in PROTECTED)
        relative = path.relative_to(TRIAL)
        assert (
            len(relative.parts) == 2
            and relative.parts[0] == "bag"
            and path.name.startswith("bag_")
            and path.name.endswith(".db3.zstd")
        ) or (
            len(relative.parts) == 3
            and relative.parts[:2] == ("ray-source-archive", "blobs")
            and path.suffix == ".zst"
        )
    bag_files = {path for path in (TRIAL / "bag").iterdir() if path.is_file()}
    assert bag_files == set(bag) | {TRIAL / "bag/metadata.yaml"}
    ray_root_files = {
        path for path in (TRIAL / "ray-source-archive").iterdir() if path.is_file()
    }
    assert ray_root_files == {TRIAL / "ray-source-archive/manifest.json"}
    assert {
        path for path in (TRIAL / "ray-source-archive/blobs").iterdir()
        if path.is_file()
    } == set(ray)
    return rows


def validate_closed_and_analyzed() -> dict:
    summary_path = TRIAL / "summary.json"
    summary = load(summary_path)
    assert summary["success"] is True
    assert summary["dynamic_completed"] == 1
    assert summary["phases"] == [
        "NORMAL", "AVOID_ENTRY", "AVOID_HOLD", "RETURN", "NORMAL"
    ]
    assert summary["normal_resumed_s"] >= 3.0
    assert summary["stop_confirmed"] is True
    assert summary["rosbag_exit_code"] == 0
    assert summary["rosbag_metadata_present"] is True
    assert summary["ray_source_archive_exit_code"] == 0
    assert summary["native_bag_full_byte_verification"]["success"] is True
    assert summary["saved_route_unchanged"] is True
    # The original cleanup exception is deliberately preserved.  A separate
    # immutable receipt proves the subsequent physical stop/P and restoration.
    assert summary["restore_error"] == "P단 요청 전 실제 브레이크·정지 확인 실패"

    progress_path = ROOT / "case2-control-recovery-progress.json"
    progress = load(progress_path)
    assert progress["safe_after_trial"] is True
    assert progress["profiles_unchanged"] is True
    assert progress["summary"]["success"] is True
    assert progress["summary"]["dynamic_completed"] == 1
    assert progress["outer_actual_ack_stop"]["success"] is True
    assert progress["outer_parked_brake"]["actual_stopped_before_park"][
        "vehicle_state"
    ]["gear_mode"] == "GEAR_MODE_P"

    restoration_path = ROOT / "separate-scene-restoration-after-case2.json"
    restoration = load(restoration_path)
    assert restoration["success"] is True
    assert restoration["source_trial_success"] is True
    assert restoration["trial_originals_modified"] is False
    assert restoration["actual_stopped"] is True
    assert restoration["actual_parked"] is True
    assert restoration["position_error_m"] < 0.05
    assert abs(restoration["yaw_error_deg"]) < 0.02

    byte_path = TRIAL / "native-bag-byte-verification.json"
    byte_proof = load(byte_path)
    assert byte_proof["success"] is True
    assert byte_proof["total_messages"] == 51828
    assert len(byte_proof["files"]) == EXPECTED_COUNTS["bag"]
    assert all(row["success"] for row in byte_proof["files"])

    view = ROOT / "case2-audit-view"
    for name in (
        "raw-cdr-source-audit-d100-control-recovery-case2-r1.json",
        "original-imu-transport-audit-d100-control-recovery-case2-r1.json",
        "whole-view-identity-audit-d100-control-recovery-case2-identity-r1.json",
    ):
        assert load(view / name)["success"] is True
    assert load(TRIAL / "rear-ray-transport-audit-d100-control-recovery-case2-native-r2.json")[
        "success"
    ] is True
    strict = load(view / "strict-safety-d100-control-recovery-case2-r1.json")
    assert strict["all_six_zero"] is True
    dynamic = load(view / "dynamic-overtake-audit-d100-control-recovery-case2-r1.json")
    assert dynamic["dynamic_completed"] == 1
    assert dynamic["ordered_dynamic_phases"] is True
    assert dynamic["actual_pass_during_hold"] is True
    assert dynamic["minimum_timestamped_actor_clearance_m"] > 0.4
    mission = load(view / "final-mission-audit-d100-control-recovery-case2-r1.json")
    assert mission["collision_messages"] == 0
    assert mission["sensor_hold_messages"] == 0
    assert mission["unexpected_empty_path_messages"] == 0
    assert mission["forbidden_boundary_contact_samples"] == {}
    assert mission["physical_c3_contact_samples"] == {}
    assert mission["road_containment_unproven_frames"] == 0

    authorization = load(AUTHORIZATION)
    assert authorization["used_data_delete_allowed"] is True
    assert authorization["unresolved_unique_data_delete_allowed"] is False
    assert Path(authorization["allowed_data_root"]) == BASE.parents[2]

    required_retained = (
        TRIAL / "bag/metadata.yaml",
        TRIAL / "ray-source-archive/manifest.json",
        TRIAL / "samples-finalized.jsonl",
        TRIAL / "source-snapshot.tar.gz",
        TRIAL / "runtime-d-source.tar.gz",
        TRIAL / "runtime-perception-source.tar.gz",
        TRIAL / "runtime-planning-source.tar.gz",
        TRIAL / "runtime-stage-manifest.json",
        REPORT,
    )
    assert all(path.is_file() and not path.is_symlink() for path in required_retained)
    return {
        "summary": proof(summary_path),
        "progress": proof(progress_path),
        "restoration": proof(restoration_path),
        "native_bag_verification": proof(byte_path),
        "raw_audit": proof(view / "raw-cdr-source-audit-d100-control-recovery-case2-r1.json"),
        "ray_audit": proof(TRIAL / "rear-ray-transport-audit-d100-control-recovery-case2-native-r2.json"),
        "imu_audit": proof(view / "original-imu-transport-audit-d100-control-recovery-case2-r1.json"),
        "strict_safety": proof(view / "strict-safety-d100-control-recovery-case2-r1.json"),
        "report": proof(REPORT),
        "authorization": proof(AUTHORIZATION),
    }


def verify_not_open(rows: list[dict]) -> None:
    identities = {(row["device"], row["inode"]) for row in rows}
    prefix = str(TRIAL) + "/"
    for process in Path("/proc").glob("[0-9]*"):
        try:
            cmdline = (process / "cmdline").read_bytes().replace(b"\0", b" ")
            assert str(TRIAL).encode() not in cmdline, f"running command references trial: {process.name}"
            for descriptor in (process / "fd").iterdir():
                try:
                    target = os.readlink(descriptor)
                    info = descriptor.stat()
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
                assert not target.startswith(prefix), f"open trial file: {process.name}:{target}"
                assert (info.st_dev, info.st_ino) not in identities, f"open selected inode: {process.name}:{target}"
            try:
                mappings = (process / "maps").read_text(errors="replace").splitlines()
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                mappings = []
            assert not any(prefix in line for line in mappings), f"mapped trial file: {process.name}"
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue


def retained_files(selected: set[Path]) -> list[Path]:
    rows = [
        path for path in TRIAL.rglob("*")
        if path.is_file() and not path.is_symlink() and path not in selected
    ]
    rows.extend(
        [
            ROOT / "case2-control-recovery-progress.json",
            ROOT / "separate-scene-restoration-after-case2.json",
            ROOT / "case2-audit-view/raw-cdr-source-audit-d100-control-recovery-case2-r1.json",
            ROOT / "case2-audit-view/original-imu-transport-audit-d100-control-recovery-case2-r1.json",
            ROOT / "case2-audit-view/strict-safety-d100-control-recovery-case2-r1.json",
            ROOT / "case2-audit-view/dynamic-overtake-audit-d100-control-recovery-case2-r1.json",
            ROOT / "case2-audit-view/final-mission-audit-d100-control-recovery-case2-r1.json",
            AUTHORIZATION,
            REPORT,
        ]
    )
    return sorted(set(rows))


def create_plan(output: Path) -> dict:
    assert not output.exists()
    evidence = validate_closed_and_analyzed()
    selected_paths = candidates()
    selected_rows = [proof(path) for path in selected_paths]
    verify_not_open(selected_rows)
    retained_rows = [proof(path) for path in retained_files(set(selected_paths))]
    before = shutil.disk_usage("/workspace")._asdict()
    value = {
        "scope": SCOPE,
        "target": str(TRIAL),
        "analysis_complete_reason": (
            "동일 case2의 전체 FSM/실제 통과/정지·복원과 raw/ray/IMU/ID/"
            "엄격 안전 감사를 보존했고, 후속 R2/R3b가 현재 미해결 원본임"
        ),
        "protected_unresolved_roots": list(map(str, PROTECTED)),
        "protected_unresolved_untouched": True,
        "evidence": evidence,
        "files": selected_rows,
        "retained": retained_rows,
        "selected_counts": {
            "bag": EXPECTED_COUNTS["bag"],
            "ray": EXPECTED_COUNTS["ray"],
            "total": len(selected_rows),
        },
        "logical_bytes": sum(row["bytes"] for row in selected_rows),
        "allocated_bytes": sum(row["allocated_bytes"] for row in selected_rows),
        "before_disk": before,
        "open_fd_and_mmap_clear": True,
        "all_json_reports_metadata_samples_manifests_and_sources_retained": True,
        "created_ns": time.time_ns(),
    }
    write_new(output, value)
    return value


def validate_plan(plan_path: Path) -> dict:
    plan = load(plan_path)
    assert plan["scope"] == SCOPE and plan["target"] == str(TRIAL)
    assert plan["protected_unresolved_roots"] == list(map(str, PROTECTED))
    validate_closed_and_analyzed()
    live = candidates()
    assert [str(path) for path in live] == [row["path"] for row in plan["files"]]
    for row in plan["files"]:
        path = Path(row["path"])
        info = path.stat()
        assert stat.S_ISREG(info.st_mode) and not path.is_symlink()
        assert (
            info.st_dev,
            info.st_ino,
            info.st_size,
            info.st_blocks * 512,
            stat.S_IMODE(info.st_mode),
            info.st_mtime_ns,
        ) == (
            row["device"],
            row["inode"],
            row["bytes"],
            row["allocated_bytes"],
            row["mode"],
            row["mtime_ns"],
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
        "protected_unresolved_untouched": True,
        "open_fd_and_mmap_clear": True,
        "verified_ns": time.time_ns(),
    }


def apply_plan(plan_path: Path, receipt: Path) -> dict:
    assert not receipt.exists()
    verification = validate_plan(plan_path)
    plan = load(plan_path)
    before = shutil.disk_usage("/workspace")._asdict()
    journal = receipt.with_suffix(".deleted.jsonl")
    assert not journal.exists()
    with journal.open("x", encoding="utf-8") as stream:
        for row in plan["files"]:
            stream.write(json.dumps(row, ensure_ascii=False) + "\n")
            stream.flush()
            os.fsync(stream.fileno())
            Path(row["path"]).unlink()
    assert all(not Path(row["path"]).exists() for row in plan["files"])
    for row in plan["retained"]:
        assert sha256(Path(row["path"])) == row["sha256"]
    # The unresolved raw containers must still exist after the exact unlink.
    for root in PROTECTED:
        assert (root / "random_route_2026112206_02/summary.json").is_file()
        assert (root / "random_route_2026112206_02/bag/metadata.yaml").is_file()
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
    args = parser.parse_args()
    if args.action == "plan":
        result = create_plan(args.plan)
    elif args.action == "verify":
        result = validate_plan(args.plan)
    else:
        assert args.receipt is not None
        result = apply_plan(args.plan, args.receipt)
    print(json.dumps({
        key: value for key, value in result.items()
        if key not in {"files", "retained", "evidence"}
    }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()

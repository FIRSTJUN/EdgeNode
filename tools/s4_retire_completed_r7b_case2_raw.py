#!/usr/bin/env python3
"""Retire only fully audited R7b case2 bag/ray/CDR payloads.

The exact trial and filename classes are fixed. Compact samples, reports,
manifests, source snapshots, maps, configuration, code, and unresolved trials
are never candidates.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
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
ROOT = BASE / "control_recovery_actor_truth_retry_r7b_20261124"
WRAPPER = ROOT / "case2_actor_truth_retry_trial_r7b"
TRIAL = WRAPPER / "random_route_2026112206_02"
AUTHORIZATION = Path(
    "/workspace/local_data/experiment_retirement_20261123/"
    "user-authorization.json"
)
AUDIT_TAG = "d100-r7b-case2-root-r1"
SCOPE = "COMPLETED_D100_R7B_CASE2_RAW_BAG_RAY_CDR_ONLY_20261124"
EXPECTED_COUNTS = {"bag_zstd": 27, "cdr": 2117, "ray_bin": 1408}


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while block := stream.read(8 * 1024 * 1024):
            digest.update(block)
    return digest.hexdigest()


def load(path: Path) -> dict:
    value = json.loads(path.read_text())
    assert isinstance(value, dict), path
    return value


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


def speed_mps(actor: dict) -> float:
    return math.sqrt(
        sum(float(value) ** 2 for value in actor.get("velocity", {}).values())
    )


def audit_path(stem: str) -> Path:
    return TRIAL / f"{stem}-{AUDIT_TAG}.json"


def validate_closed_and_analyzed() -> dict:
    summary_path = TRIAL / "summary.json"
    summary = load(summary_path)
    assert summary["success"] is True and not summary.get("error")
    assert summary["phases"] == [
        "NORMAL", "AVOID_ENTRY", "AVOID_HOLD", "RETURN", "NORMAL"
    ]
    assert summary["dynamic_completed"] == 1
    assert summary["normal_resumed_s"] >= 3.0
    assert summary["overtake_return_verified_before_goal"] is True
    goal = summary["autonomous_goal"]
    assert goal["reached"] is True and goal["verified_hold_s"] >= 5.0
    assert goal["position_error_m"] <= 0.8
    assert abs(math.degrees(goal["heading_error_rad"])) <= 8.0
    assert summary["stop_confirmed"] is True
    assert summary["final_stop_confirmed"] is True
    assert summary["restored"] is True
    assert summary["saved_route_unchanged"] is True
    assert summary["rosbag_exit_code"] == 0
    assert summary["ray_source_archive_exit_code"] == 0
    assert summary["native_bag_full_byte_verification"]["success"] is True
    assert summary["native_bag_full_byte_verification"]["chunks"] == 27
    assert summary["authoritative_raw_closed_audit"]["success"] is True
    assert all(
        value["missing_sources"] == 0
        for value in summary["authoritative_raw_closed_audit"]["coverage"].values()
    )
    assert sha256(TRIAL / "samples-finalized.jsonl") == summary["sample_seal"]["sha256"]

    progress_path = WRAPPER / "case2-actor-truth-retry-r7b-progress.json"
    progress = load(progress_path)
    assert progress["trial_exit"] == 0
    assert progress["safe_after_trial"] is True
    assert progress["profiles_unchanged"] is True
    assert progress["external_receipts_unchanged"] is True
    assert progress["frozen_runtime_unchanged"] is True
    assert progress["control_publishers_after_trial"] == 1
    assert progress["parameters_after_trial"]["enable_drive"] is False
    actual = progress["actual_after_outer_stop"]
    assert actual["vehicle_state"]["brake"] >= 0.6
    assert actual["vehicle_state"]["gear_mode"] == "GEAR_MODE_P"
    assert speed_mps(actual) < 0.05
    assert progress["summary"]["success"] is True
    assert progress["summary"]["dynamic_completed"] == 1

    guard_path = WRAPPER / "case2-actor-truth-retry-r7b-storage-guard.json"
    guard = load(guard_path)
    assert guard["success"] is True
    assert guard["child_exit"] == 0
    assert guard["storage_abort"] is False

    exits_path = audit_path("closed-independent-audit-exits")
    exits = json.loads(exits_path.read_text())
    assert len(exits) == 6 and all(row["exit_code"] == 0 for row in exits)
    strict = load(audit_path("strict-safety"))
    assert strict["all_six_zero"] is True

    dynamic_path = audit_path("dynamic-overtake-audit")
    dynamic = load(dynamic_path)
    assert dynamic["success"] is True
    assert dynamic["ordered_dynamic_phases"] is True
    assert dynamic["actual_pass_during_hold"] is True
    assert dynamic["minimum_actual_return_front_gap_m"] >= 8.0
    assert dynamic["minimum_timestamped_actor_clearance_m"] >= 0.4
    assert dynamic["actual_actor_overlap_frames"] == []
    assert dynamic["static_lateral_frames"] == []
    assert dynamic["maximum_truth_rpc_clock_error_s"] < 0.15

    mission_path = audit_path("final-mission-audit")
    mission = load(mission_path)
    assert mission["collision_messages"] == 0
    assert mission["sensor_hold_messages"] == 0
    assert mission["armed_sensor_hold_events"] == []
    assert mission["unexpected_empty_path_messages"] == 0
    assert mission["forbidden_boundary_contact_samples"] == {}
    assert mission["physical_c3_contact_samples"] == {}
    assert mission["road_containment_unproven_frames"] == 0
    assert mission["source_age_max_s"] <= 0.6

    tracking_path = audit_path("tracking-analysis")
    tracking = load(tracking_path)
    assert tracking["success"] is True
    assert tracking["source_ready_fraction"] == 1.0
    assert len(tracking["actors"]) == 1
    tracked = tracking["actors"][0]
    assert tracked["success"] is True
    assert tracked["dominant_id_fraction"] == 1.0
    assert tracked["false_static_frames"] == 0

    transport_paths = [
        audit_path("rear-ray-transport-audit"),
        audit_path("raw-cdr-source-audit"),
        audit_path("original-imu-transport-audit"),
    ]
    assert all(load(path)["success"] is True for path in transport_paths)

    authorization = load(AUTHORIZATION)
    assert authorization["used_data_delete_allowed"] is True
    assert authorization["unresolved_unique_data_delete_allowed"] is False
    assert Path(authorization["allowed_data_root"]) == BASE.parents[2]

    return {
        "summary": proof(summary_path),
        "progress": proof(progress_path),
        "storage_guard": proof(guard_path),
        "closed_audit_exits": proof(exits_path),
        "strict_safety": proof(audit_path("strict-safety")),
        "dynamic_audit": proof(dynamic_path),
        "mission_audit": proof(mission_path),
        "tracking_audit": proof(tracking_path),
        "ray_audit": proof(transport_paths[0]),
        "raw_cdr_audit": proof(transport_paths[1]),
        "imu_audit": proof(transport_paths[2]),
        "authorization": proof(AUTHORIZATION),
    }


def candidates() -> tuple[list[Path], dict[str, int]]:
    allowed_root = Path("/workspace/local_data/s4_d_fixed_sensor_20261120")
    assert TRIAL.is_dir() and TRIAL.resolve() == TRIAL
    assert TRIAL.is_relative_to(allowed_root)
    bag = sorted(TRIAL.glob("bag/bag_*.db3.zstd"))
    cdr = sorted(TRIAL.glob("ray-source-archive/**/*.cdr"))
    ray_bin = sorted(TRIAL.glob("ray-source-archive/**/*.bin"))
    counts = {"bag_zstd": len(bag), "cdr": len(cdr), "ray_bin": len(ray_bin)}
    assert counts == EXPECTED_COUNTS, counts
    rows = bag + cdr + ray_bin
    assert len(rows) == len(set(rows))
    for path in rows:
        assert path.is_file() and not path.is_symlink()
        assert path.resolve() == path and path.is_relative_to(TRIAL)
        relative = path.relative_to(TRIAL)
        if path in bag:
            assert len(relative.parts) == 2
            assert relative.parts[0] == "bag"
            assert path.name.startswith("bag_") and path.name.endswith(".db3.zstd")
        else:
            assert relative.parts[0] == "ray-source-archive"
            assert path.suffix in (".cdr", ".bin")

    bag_files = {path for path in (TRIAL / "bag").iterdir() if path.is_file()}
    assert bag_files == set(bag) | {TRIAL / "bag/metadata.yaml"}
    ray_files = {
        path for path in (TRIAL / "ray-source-archive").rglob("*") if path.is_file()
    }
    assert ray_files == set(cdr) | set(ray_bin) | {
        TRIAL / "ray-source-archive/manifest.json",
        TRIAL / "ray-source-archive/authoritative-raw-live.json",
    }
    return rows, counts


def verify_not_open(rows: list[dict]) -> None:
    identities = {(row["device"], row["inode"]) for row in rows}
    prefix = str(TRIAL) + "/"
    for process in Path("/proc").glob("[0-9]*"):
        try:
            cmdline = (process / "cmdline").read_bytes().replace(b"\0", b" ")
            assert str(TRIAL).encode() not in cmdline, (
                f"running command references trial: {process.name}"
            )
            for descriptor in (process / "fd").iterdir():
                try:
                    target = os.readlink(descriptor)
                    info = descriptor.stat()
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
                assert not target.startswith(prefix), f"open trial file: {process.name}:{target}"
                assert (info.st_dev, info.st_ino) not in identities, (
                    f"open selected inode: {process.name}:{target}"
                )
            try:
                mappings = (process / "maps").read_text(errors="replace").splitlines()
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                mappings = []
            assert not any(prefix in line for line in mappings), (
                f"mapped trial file: {process.name}"
            )
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue


def retained_files(selected: set[Path]) -> list[Path]:
    rows = [
        path for path in TRIAL.rglob("*")
        if path.is_file() and not path.is_symlink() and path not in selected
    ]
    rows.extend(
        path for path in WRAPPER.iterdir()
        if path.is_file() and not path.is_symlink()
    )
    rows.append(AUTHORIZATION)
    return sorted(set(rows))


def create_plan(output: Path) -> dict:
    assert not output.exists()
    evidence = validate_closed_and_analyzed()
    selected_paths, counts = candidates()
    selected_rows = [proof(path) for path in selected_paths]
    verify_not_open(selected_rows)
    retained_rows = [proof(path) for path in retained_files(set(selected_paths))]
    before = shutil.disk_usage("/workspace")._asdict()
    value = {
        "scope": SCOPE,
        "target": str(TRIAL),
        "analysis_complete_reason": (
            "실제 FSM 전 단계·단일 ID·움직이는 차체 간격·목적지 정지와 "
            "mission/ray/raw-CDR/IMU 독립 감사를 모두 보존함"
        ),
        "unresolved_trials_untouched": True,
        "evidence": evidence,
        "files": selected_rows,
        "retained": retained_rows,
        "selected_counts": counts | {"total": len(selected_rows)},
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
    validate_closed_and_analyzed()
    live, counts = candidates()
    assert counts == {key: plan["selected_counts"][key] for key in EXPECTED_COUNTS}
    assert [str(path) for path in live] == [row["path"] for row in plan["files"]]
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
        "unresolved_trials_untouched": True,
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

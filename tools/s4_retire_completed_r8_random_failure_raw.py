#!/usr/bin/env python3
"""Retire only the fully analyzed R8 random-route failure raw payloads.

The target, payload classes, and expected counts are fixed.  Planning creates
an immutable SHA/stat/inode inventory; applying revalidates every selected and
retained file before unlinking.  Metadata, manifests, reports, logs, source
snapshots, the recorded Global Path, configuration, code, maps, models, and all
newer/unresolved D trials are never candidates.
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


ALLOWED_ROOT = Path("/workspace/local_data/s4_d_fixed_sensor_20261120")
R8_ROOT = ALLOWED_ROOT / "d100_source_ready_wakeup_20261122_r8"
TRIAL = R8_ROOT / "random_route_2026112206_01_r3"
RETIREMENT_ROOT = Path("/workspace/local_data/experiment_retirement_20261123")
AUTHORIZATION = RETIREMENT_ROOT / "user-authorization.json"
AUTHORIZATION_SHA256 = (
    "58f6f7d0c198a551c3c5206bbcb0b004811f1e99c7d58e995e17d2cc4d973d29"
)
AUDIT_TAG = "d100-random-route-r8"
SCOPE = "COMPLETED_D100_R8_RANDOM_FAILURE_RAW_ONLY_20261124"
EXPECTED_COUNTS = {
    "bag_gzip": 1,
    "samples_gzip": 1,
    "ray_bin": 6326,
    "main_raw_cdr": 3164,
    "raw_cloud_cdr": 6328,
}
EXPECTED_TOTAL = 15820
EXPECTED_EXIT_CODES = [0, 1, 0, 1, 0, 0]
MARKER = TRIAL / "RAW_DATA_RETIRED.json"

CURRENT_BASE = (
    ALLOWED_ROOT
    / "d100_shared_endpoint_motion_20261123_r31/verification_20261124"
    / "failure_cause_continuation_20261124"
)
PROTECTED_ROOTS = (
    CURRENT_BASE / "control_recovery_tracefree_r3b_20261124",
    CURRENT_BASE / "control_recovery_identity_split_r6_20261124",
    CURRENT_BASE / "control_recovery_actor_truth_retry_r7b_20261124",
)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while block := stream.read(8 * 1024 * 1024):
            digest.update(block)
    return digest.hexdigest()


def load_dict(path: Path) -> dict:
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
    fsync_directory(path.parent)


def fsync_directory(path: Path) -> None:
    descriptor = os.open(path, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def proof(path: Path) -> dict:
    info = path.stat()
    assert stat.S_ISREG(info.st_mode) and not path.is_symlink()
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
    summary = load_dict(summary_path)
    assert summary.get("success") is not True
    assert summary["error"] == (
        "D dynamic overtake and NORMAL return not completed within supervision duration"
    )
    assert summary["phases"] == ["NORMAL"]
    assert summary["stop_confirmed"] is True
    assert summary["final_stop_confirmed"] is True
    assert summary["restored"] is True
    restoration = summary["restoration_errors"]
    assert set(restoration) == {"Ego"}
    assert restoration["Ego"]["position_xy_m"] <= 0.05
    assert abs(restoration["Ego"]["yaw_deg"]) <= 0.1
    assert summary["saved_route_unchanged"] is True
    assert summary["rosbag_exit_code"] == 0
    assert summary["rosbag_metadata_present"] is True
    assert summary["ray_source_archive_exit_code"] == 0
    assert summary["sample_seal"]["all_in_memory_rows"] == 5353
    assert summary["sample_seal"]["terminal_error_rows_preserved"] is True
    assert summary["final_parameters"]["enable_drive"] is False
    actual = summary["actual_actuator_after_stop"]
    assert actual["vehicle_state"]["brake"] >= 0.6
    assert speed_mps(actual) < 0.05
    final = summary["final"]["values"]
    assert final["/planning/drive_status"] == "DISABLED"
    assert final["/ctrl_cmd"]["brake"] >= 0.8
    assert final["/ego_vehicle_status"]["speed_kmh"] < 0.05

    exits_path = audit_path("closed-independent-audit-exits")
    exits = json.loads(exits_path.read_text())
    assert isinstance(exits, list) and len(exits) == 6
    assert [row["exit_code"] for row in exits] == EXPECTED_EXIT_CODES
    assert [Path(row["argv"][1]).name for row in exits] == [
        "s4_final_mission_audit.py",
        "s4_d_dynamic_audit.py",
        "s4_d_tracking_analysis.py",
        "s4_d_ray_transport_audit.py",
        "s4_d_raw_cloud_audit.py",
        "s4_d_imu_transport_audit.py",
    ]

    strict_path = audit_path("strict-safety")
    strict = load_dict(strict_path)
    assert strict["all_six_zero"] is True
    counts = strict["counts"]
    assert counts["collision_messages"] == 0
    assert counts["unexpected_empty_path_messages"] == 0
    assert counts["forbidden_boundary_contact_samples"] == {}
    assert counts["physical_c3_contact_samples"] == {}
    assert counts["road_containment_unproven_frames"] == 0
    assert counts["armed_sensor_hold_events"] == []

    dynamic_path = audit_path("dynamic-overtake-audit")
    dynamic = load_dict(dynamic_path)
    assert dynamic["success"] is False
    assert dynamic["dynamic_completed"] == 0
    assert dynamic["ordered_dynamic_phases"] is False
    assert dynamic["actual_pass_during_hold"] is False
    assert dynamic["events"] and all(
        row["state"] == "NORMAL"
        and row["strategy"] == "NORMAL"
        and row["completed"] == 0
        for row in dynamic["events"]
    )
    assert dynamic["actual_actor_overlap_frames"] == []
    assert dynamic["static_lateral_frames"] == []
    assert dynamic["maximum_truth_rpc_clock_error_s"] < 0.15

    mission_path = audit_path("final-mission-audit")
    mission = load_dict(mission_path)
    assert mission["collision_messages"] == 0
    assert mission["sensor_hold_messages"] == 0
    assert mission["armed_sensor_hold_events"] == []
    assert mission["unexpected_empty_path_messages"] == 0
    assert mission["forbidden_boundary_contact_samples"] == {}
    assert mission["physical_c3_contact_samples"] == {}
    assert mission["road_containment_unproven_frames"] == 0
    assert mission["source_age_max_s"] <= 0.6
    assert mission["restored"] is True

    tracking_path = audit_path("tracking-analysis")
    tracking = load_dict(tracking_path)
    assert tracking["success"] is True
    assert tracking["source_ready_fraction"] == 1.0
    assert len(tracking["actors"]) == 1
    actor = tracking["actors"][0]
    assert actor["success"] is True
    assert actor["match_fraction"] == 1.0
    assert actor["dominant_id_fraction"] == 1.0
    assert actor["false_static_frames"] == 0

    ray_path = audit_path("rear-ray-transport-audit")
    ray = load_dict(ray_path)
    assert ray["success"] is False
    assert ray["admitted_sensor_sources"] == 0
    assert ray["missing_admitted_sources"] == []
    assert ray["archive_independent_of_expired_scratch"] is True

    raw_path = audit_path("raw-cdr-source-audit")
    raw = load_dict(raw_path)
    assert raw["success"] is True
    assert raw["errors"] == []
    assert raw["bag_and_cdr_exact_message_field_matches"] == raw["bag_pointer_sources"]

    imu_path = audit_path("original-imu-transport-audit")
    imu = load_dict(imu_path)
    assert imu["success"] is True
    assert imu["errors"] == []
    assert imu["exact_all_field_matches"] == imu["original_bag_sources"]

    authorization = load_dict(AUTHORIZATION)
    assert sha256(AUTHORIZATION) == AUTHORIZATION_SHA256
    assert authorization["used_data_delete_allowed"] is True
    assert authorization["unresolved_unique_data_delete_allowed"] is False
    assert Path(authorization["allowed_data_root"]) == ALLOWED_ROOT
    assert authorization["morai_termination_or_restart_authorized"] is False

    return {
        "summary": proof(summary_path),
        "closed_audit_exits": proof(exits_path),
        "strict_safety": proof(strict_path),
        "dynamic_audit": proof(dynamic_path),
        "mission_audit": proof(mission_path),
        "tracking_audit": proof(tracking_path),
        "ray_audit": proof(ray_path),
        "raw_cdr_audit": proof(raw_path),
        "imu_audit": proof(imu_path),
        "authorization": proof(AUTHORIZATION),
    }


def candidates() -> tuple[list[Path], dict[str, int]]:
    assert TRIAL.is_dir() and TRIAL.resolve() == TRIAL
    assert TRIAL.is_relative_to(ALLOWED_ROOT)
    assert not MARKER.exists()
    for protected in PROTECTED_ROOTS:
        assert not TRIAL.is_relative_to(protected)

    bag = [TRIAL / "bag/bag_0.db3.gz"]
    samples = [TRIAL / "samples-original-bytes-c77b5913ebf72e0d7b1c.jsonl.gz"]
    ray_root = TRIAL / "ray-source-archive"
    ray_bin_root = ray_root / "3751759e08504590bcc37c321e605d8f"
    main_cdr_root = ray_root / "main-raw-cloud-cdr"
    raw_cdr_root = ray_root / "raw-cloud-cdr"
    ray_bin = sorted(ray_bin_root.glob("*.bin"))
    main_cdr = sorted(main_cdr_root.rglob("*.cdr"))
    raw_cdr = sorted(raw_cdr_root.rglob("*.cdr"))
    counts = {
        "bag_gzip": len(bag),
        "samples_gzip": len(samples),
        "ray_bin": len(ray_bin),
        "main_raw_cdr": len(main_cdr),
        "raw_cloud_cdr": len(raw_cdr),
    }
    assert counts == EXPECTED_COUNTS, counts
    rows = bag + samples + ray_bin + main_cdr + raw_cdr
    assert len(rows) == EXPECTED_TOTAL and len(rows) == len(set(rows))

    for path in rows:
        assert path.is_file() and not path.is_symlink()
        assert path.resolve() == path and path.is_relative_to(TRIAL)
        assert all(not path.is_relative_to(root) for root in PROTECTED_ROOTS)
    assert bag[0].name == "bag_0.db3.gz"
    assert samples[0].name == "samples-original-bytes-c77b5913ebf72e0d7b1c.jsonl.gz"
    assert all(path.parent == ray_bin_root and path.suffix == ".bin" for path in ray_bin)
    assert all(path.is_relative_to(main_cdr_root) and path.suffix == ".cdr" for path in main_cdr)
    assert all(path.is_relative_to(raw_cdr_root) and path.suffix == ".cdr" for path in raw_cdr)

    assert {path for path in (TRIAL / "bag").iterdir() if path.is_file()} == {
        bag[0], TRIAL / "bag/metadata.yaml"
    }
    assert {path for path in ray_bin_root.iterdir() if path.is_file()} == set(ray_bin)
    assert {
        path for path in main_cdr_root.rglob("*") if path.is_file()
    } == set(main_cdr)
    assert {
        path for path in raw_cdr_root.rglob("*") if path.is_file()
    } == set(raw_cdr)
    assert {path.name for path in ray_root.iterdir()} == {
        "3751759e08504590bcc37c321e605d8f",
        "main-raw-cloud-cdr",
        "raw-cloud-cdr",
        "manifest.json",
    }
    return rows, counts


def verify_not_open(rows: list[dict]) -> None:
    identities = {(row["device"], row["inode"]) for row in rows}
    prefix = str(TRIAL) + "/"
    encoded = str(TRIAL).encode()
    current_pid = str(os.getpid())
    for process in Path("/proc").glob("[0-9]*"):
        try:
            if process.name != current_pid:
                cmdline = (process / "cmdline").read_bytes().replace(b"\0", b" ")
                assert encoded not in cmdline, (
                    f"running command references trial: {process.name}"
                )
                try:
                    environ = (process / "environ").read_bytes().replace(b"\0", b" ")
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    environ = b""
                assert encoded not in environ, (
                    f"running environment references trial: {process.name}"
                )
            for descriptor in (process / "fd").iterdir():
                try:
                    target = os.readlink(descriptor)
                    info = descriptor.stat()
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
                assert not target.startswith(prefix), (
                    f"open trial file: {process.name}:{target}"
                )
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
    rows.append(AUTHORIZATION)
    required = {
        TRIAL / "bag/metadata.yaml",
        TRIAL / "bag_0.db3.original-before-lossless.json",
        TRIAL / "lossless-bag-preservation.json",
        TRIAL / "samples-lossless-preservation-r1.json",
        TRIAL / "summary.json",
        TRIAL / "global-path.json",
        TRIAL / "random-route-obstacle-manifest.json",
        TRIAL / "runtime-stage-manifest.json",
        TRIAL / "runtime-d-source.tar.gz",
        TRIAL / "runtime-perception-source.tar.gz",
        TRIAL / "runtime-planning-source.tar.gz",
        TRIAL / "source-snapshot.tar.gz",
        TRIAL / "ray-source-archive/manifest.json",
        audit_path("closed-independent-audit-exits"),
        audit_path("strict-safety"),
        audit_path("dynamic-overtake-audit"),
        audit_path("final-mission-audit"),
        audit_path("tracking-analysis"),
        audit_path("rear-ray-transport-audit"),
        audit_path("raw-cdr-source-audit"),
        audit_path("original-imu-transport-audit"),
    }
    assert required.issubset(set(rows))
    assert all(path.exists() for path in required)
    return sorted(set(rows))


def create_plan(output: Path) -> dict:
    assert output.parent.resolve() == RETIREMENT_ROOT
    assert not output.exists() and not MARKER.exists()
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
            "R8은 NORMAL-only 미진입 실패로 종료·정지·복원되었고, tracking/raw-CDR/IMU와 "
            "strict-six-zero 감사가 완료됐다. dynamic/ray 비통과는 원본 누락이 아니라 "
            "동적 진입 0·허가 사용 source 0을 뜻하며, 후속 R9~현재 R7b/Case1 분석이 원인을 대체한다."
        ),
        "authorization_sha256_pin": AUTHORIZATION_SHA256,
        "unresolved_trials_untouched": True,
        "current_r7b_case1_untouched": True,
        "morai_or_process_signals_sent": False,
        "evidence": evidence,
        "files": selected_rows,
        "retained": retained_rows,
        "selected_counts": counts | {"total": len(selected_rows)},
        "logical_bytes": sum(row["bytes"] for row in selected_rows),
        "allocated_bytes": sum(row["allocated_bytes"] for row in selected_rows),
        "before_disk": before,
        "projected_after_free_bytes": before["free"] + sum(
            row["allocated_bytes"] for row in selected_rows
        ),
        "open_fd_mmap_argv_environment_clear": True,
        "all_metadata_manifests_json_reports_logs_sources_global_path_retained": True,
        "raw_data_recovery_after_apply": False,
        "marker_on_apply": str(MARKER),
        "created_ns": time.time_ns(),
    }
    write_new(output, value)
    return value


def validate_plan(plan_path: Path) -> dict:
    plan = load_dict(plan_path)
    assert plan_path.parent.resolve() == RETIREMENT_ROOT
    assert plan["scope"] == SCOPE and plan["target"] == str(TRIAL)
    assert plan["authorization_sha256_pin"] == AUTHORIZATION_SHA256
    assert plan["current_r7b_case1_untouched"] is True
    assert not MARKER.exists()
    validate_closed_and_analyzed()
    live, counts = candidates()
    assert counts == {key: plan["selected_counts"][key] for key in EXPECTED_COUNTS}
    assert [str(path) for path in live] == [row["path"] for row in plan["files"]]
    assert len(plan["files"]) == EXPECTED_TOTAL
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
        "open_fd_mmap_argv_environment_clear": True,
        "verified_ns": time.time_ns(),
    }


def apply_plan(plan_path: Path, receipt: Path) -> dict:
    assert receipt.parent.resolve() == RETIREMENT_ROOT
    assert not receipt.exists() and not MARKER.exists()
    verification = validate_plan(plan_path)
    plan = load_dict(plan_path)
    before = shutil.disk_usage("/workspace")._asdict()
    journal = receipt.with_suffix(".deleted.jsonl")
    assert not journal.exists()
    with journal.open("x", encoding="utf-8") as stream:
        for row in plan["files"]:
            # Durable pre-unlink journal, followed immediately by one last
            # identity check, prevents a changed or reopened target from being
            # silently removed.
            stream.write(json.dumps(row, ensure_ascii=False) + "\n")
            stream.flush()
            os.fsync(stream.fileno())
            verify_not_open([row])
            path = Path(row["path"])
            current = proof(path)
            for key in (
                "sha256", "bytes", "allocated_bytes", "device", "inode",
                "nlink", "mode", "mtime_ns",
            ):
                assert current[key] == row[key]
            path.unlink()
        stream.flush()
        os.fsync(stream.fileno())
    fsync_directory(journal.parent)
    assert all(not Path(row["path"]).exists() for row in plan["files"])
    for row in plan["retained"]:
        assert sha256(Path(row["path"])) == row["sha256"]
    after = shutil.disk_usage("/workspace")._asdict()
    marker_value = {
        "scope": SCOPE,
        "plan": str(plan_path),
        "plan_sha256": verification["plan_sha256"],
        "deleted_files": len(plan["files"]),
        "deleted_counts": plan["selected_counts"],
        "logical_bytes_removed": plan["logical_bytes"],
        "allocated_bytes_listed": plan["allocated_bytes"],
        "raw_data_available": False,
        "raw_data_recoverable_from_project": False,
        "metadata_manifests_json_reports_logs_sources_global_path_retained": True,
        "journal": str(journal),
        "completed_ns": time.time_ns(),
    }
    write_new(MARKER, marker_value)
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
        "raw_data_retired_marker": proof(MARKER),
        "all_retained_reverified": True,
        "unresolved_trials_untouched": True,
        "current_r7b_case1_untouched": True,
        "morai_or_process_signals_sent": False,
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

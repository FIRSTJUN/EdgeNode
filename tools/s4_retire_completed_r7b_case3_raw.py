#!/usr/bin/env python3
"""Retire only fully audited R7b Case3 bag/ray/CDR and duplicate stream.

The exact successful trial and filename classes are fixed. Canonical samples,
JSON reports, metadata, manifests, source snapshots, maps, configuration,
code, and every unresolved trial are never candidates.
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
SESSION = BASE / "control_recovery_actor_truth_retry_r7b_20261124"
WRAPPER = SESSION / "case3_actor_truth_retry_trial_r7b"
TRIAL = WRAPPER / "random_route_2026112206_03"
AUTHORIZATION = Path(
    "/workspace/local_data/experiment_retirement_20261123/"
    "user-authorization.json"
)
PROTECTED_UNRESOLVED = (
    BASE / "control_recovery_actual_r2_20261124",
    BASE / "control_recovery_tracefree_r3b_20261124",
    BASE / "control_recovery_authoritative_raw_r4_20261124",
    BASE.parents[2]
    / "d100_source_ready_wakeup_20261122_r8/random_route_2026112206_01_r3",
)
ORIGINAL_TAG = "d100-r7b-case3-root-r1"
GOALFIX_TAG = "d100-r7b-case3-goalfix-r2"
SCOPE = "COMPLETED_D100_R7B_CASE3_RAW_BAG_RAY_CDR_STREAM_ONLY_20261124"
EXPECTED_COUNTS = {"bag_zstd": 29, "cdr": 2228, "ray_bin": 1485, "stream": 1}
EXPECTED_SHA256 = {
    "summary": "596c556d44bb46052b666a6b24fb9745ee074f15be0f7e2020d888b9ebcea399",
    "progress": "bc8ff6f6a002cb3cedffbb9a7ee74b4c1fd6e9a636e64a25c61dc4d05c5b7db8",
    "guard": "b2cad7fe92f91fb850638b6243d479e2ad127bcc8aa7d6b503ef61ed0f5cf36e",
    "closed_exits": "4e2f039ca3eef38b11bfdeada7425052a22efe33bee0c3abcf7ee0b2bd43d56a",
    "strict": "c767a9582429299f341fcd9b605472f90755615f74b0742f97fe532d9ee12df3",
    "dynamic": "324081bf4b4d01a6ab5a032bf71f74d96368a0346291f0f6f54ccb3d21411baa",
    "mission": "b6757985de349d4455c754cf5f4d5e8850f8f578a536c418cdf41715c7af84c7",
    "tracking": "d3ff3b1be01cfed31d5b11127fcf183fd356143f9db2a05dc7af3b219596173d",
    "ray": "47c30f1c00dcc41d1ef1ffd484f7b4490857cda7908dd80c895c9eac7c2dcc5c",
    "raw_cdr": "9d25ff91b6e8b630bb8871cce0fa8a004183125353153b82643fd0a7a71e23c9",
    "imu": "ba0b72cbac38e98b9620640a078211dc11f22de78536a8add833454465b16112",
    "goalfix": "98db82cc606cf1658a06f9118c56b5e1ac885d04f656e11f1ddd822146e075cb",
    "canonical_samples": "93dc0a4b6363673d675770cda8fe506a7ddad9578d2f00c964e88f6c9ad96e27",
    "stream": "0bbecba03f8cde8e82b8cd9823fc900683e98ba05ccc13ab1ecd7e86ea9e1893",
}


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


def audit_path(stem: str, tag: str = ORIGINAL_TAG) -> Path:
    return TRIAL / f"{stem}-{tag}.json"


def validate_closed_and_analyzed() -> dict:
    paths = {
        "summary": TRIAL / "summary.json",
        "progress": WRAPPER / "case3-actor-truth-retry-r7b-progress.json",
        "guard": WRAPPER / "case3-actor-truth-retry-r7b-storage-guard.json",
        "closed_exits": audit_path("closed-independent-audit-exits"),
        "strict": audit_path("strict-safety"),
        "dynamic": audit_path("dynamic-overtake-audit"),
        "mission": audit_path("final-mission-audit"),
        "tracking": audit_path("tracking-analysis"),
        "ray": audit_path("rear-ray-transport-audit"),
        "raw_cdr": audit_path("raw-cdr-source-audit"),
        "imu": audit_path("original-imu-transport-audit"),
        "goalfix": audit_path("final-mission-audit", GOALFIX_TAG),
        "canonical_samples": TRIAL / "samples-finalized.jsonl",
        "stream": TRIAL / "samples-stream.jsonl",
    }
    assert all(sha256(paths[name]) == expected for name, expected in EXPECTED_SHA256.items())

    summary = load(paths["summary"])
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
    bag_verification = summary["native_bag_full_byte_verification"]
    assert bag_verification == {"success": True, "total_messages": 57757, "chunks": 29}
    raw = summary["authoritative_raw_closed_audit"]
    assert raw["success"] is True
    assert raw["verified_unique_cdr_artifacts"] == 2228
    assert all(value["missing_sources"] == 0 for value in raw["coverage"].values())
    assert summary["sample_seal"]["sha256"] == EXPECTED_SHA256["canonical_samples"]

    canonical = paths["canonical_samples"]
    alias = TRIAL / "samples.jsonl"
    stream = paths["stream"]
    canonical_info, alias_info, stream_info = (
        canonical.stat(), alias.stat(), stream.stat()
    )
    assert (canonical_info.st_dev, canonical_info.st_ino) == (
        alias_info.st_dev, alias_info.st_ino
    )
    assert canonical_info.st_nlink >= 2
    assert (stream_info.st_dev, stream_info.st_ino) != (
        canonical_info.st_dev, canonical_info.st_ino
    )

    progress = load(paths["progress"])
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

    guard = load(paths["guard"])
    assert guard["success"] is True
    assert guard["child_exit"] == 0
    assert guard["storage_abort"] is False

    exits = json.loads(paths["closed_exits"].read_text())
    assert len(exits) == 6 and all(row["exit_code"] == 0 for row in exits)
    assert load(paths["strict"])["all_six_zero"] is True

    dynamic = load(paths["dynamic"])
    assert dynamic["success"] is True
    assert dynamic["ordered_dynamic_phases"] is True
    assert dynamic["actual_pass_during_hold"] is True
    assert dynamic["minimum_actual_return_front_gap_m"] >= 8.0
    assert dynamic["minimum_timestamped_actor_clearance_m"] >= 0.4
    assert dynamic["actual_actor_overlap_frames"] == []
    assert dynamic["static_lateral_frames"] == []
    assert dynamic["maximum_truth_rpc_clock_error_s"] < 0.15

    mission = load(paths["mission"])
    for key, empty in (
        ("collision_messages", 0),
        ("sensor_hold_messages", 0),
        ("armed_sensor_hold_events", []),
        ("unexpected_empty_path_messages", 0),
        ("forbidden_boundary_contact_samples", {}),
        ("physical_c3_contact_samples", {}),
        ("road_containment_unproven_frames", 0),
    ):
        assert mission[key] == empty
    assert mission["source_age_max_s"] <= 0.6

    tracking = load(paths["tracking"])
    assert tracking["success"] is True
    assert tracking["source_ready_fraction"] == 1.0
    assert len(tracking["actors"]) == 1
    tracked = tracking["actors"][0]
    assert tracked["success"] is True
    assert tracked["dominant_id_fraction"] == 1.0
    assert tracked["false_static_frames"] == 0
    assert all(load(paths[name])["success"] is True for name in ("ray", "raw_cdr", "imu"))

    goalfix = load(paths["goalfix"])
    independent = goalfix["independent_actual_goal"]
    assert independent["frames"] == 167
    assert independent["hold_s"] >= 5.0
    assert independent["max_speed_kmh"] <= 0.15
    assert independent["max_position_error_m"] <= 0.8
    assert independent["max_heading_error_rad"] <= math.radians(8.0)
    assert independent["contract"] == (
        "RECORDED_GOAL_STATE_AND_ALLOWED_PATH_FSM_DRIVE_PAIR_PLUS_"
        "ACTUAL_EGO_GEOMETRY_SPEED_ZERO_TARGET_BRAKE_AND_READY_SENSOR"
    )
    for key, empty in (
        ("collision_messages", 0),
        ("sensor_hold_messages", 0),
        ("armed_sensor_hold_events", []),
        ("unexpected_empty_path_messages", 0),
        ("forbidden_boundary_contact_samples", {}),
        ("physical_c3_contact_samples", {}),
        ("road_containment_unproven_frames", 0),
    ):
        assert goalfix[key] == empty
    assert goalfix["source_age_max_s"] <= 0.6

    authorization = load(AUTHORIZATION)
    assert authorization["used_data_delete_allowed"] is True
    assert authorization["unresolved_unique_data_delete_allowed"] is False
    assert Path(authorization["allowed_data_root"]) == BASE.parents[2]
    assert all(root.is_dir() for root in PROTECTED_UNRESOLVED)

    return {name: proof(path) for name, path in paths.items()} | {
        "authorization": proof(AUTHORIZATION)
    }


def candidate_groups() -> dict[str, list[Path]]:
    groups = {
        "bag_zstd": sorted(TRIAL.glob("bag/bag_*.db3.zstd")),
        "cdr": sorted(TRIAL.glob("ray-source-archive/**/*.cdr")),
        "ray_bin": sorted(TRIAL.glob("ray-source-archive/**/*.bin")),
        "stream": [TRIAL / "samples-stream.jsonl"],
    }
    assert {name: len(paths) for name, paths in groups.items()} == EXPECTED_COUNTS
    rows = [path for paths in groups.values() for path in paths]
    assert len(rows) == len(set(rows))
    allowed_root = Path("/workspace/local_data/s4_d_fixed_sensor_20261120")
    for path in rows:
        assert path.is_file() and not path.is_symlink()
        assert path.resolve() == path and path.is_relative_to(TRIAL)
        assert path.is_relative_to(allowed_root)
        assert all(not path.is_relative_to(root) for root in PROTECTED_UNRESOLVED)

    bag = set(groups["bag_zstd"])
    assert {
        path for path in (TRIAL / "bag").iterdir() if path.is_file()
    } == bag | {TRIAL / "bag/metadata.yaml"}
    ray = set(groups["cdr"]) | set(groups["ray_bin"])
    assert {
        path for path in (TRIAL / "ray-source-archive").rglob("*") if path.is_file()
    } == ray | {
        TRIAL / "ray-source-archive/manifest.json",
        TRIAL / "ray-source-archive/authoritative-raw-live.json",
    }
    return groups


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
    groups = candidate_groups()
    paths = [path for rows in groups.values() for path in rows]
    files = [proof(path) for path in paths]
    verify_not_open(files)
    retained = [proof(path) for path in retained_files(set(paths))]
    before = shutil.disk_usage("/workspace")._asdict()
    value = {
        "scope": SCOPE,
        "target": str(TRIAL),
        "protected_unresolved_roots": [str(path) for path in PROTECTED_UNRESOLVED],
        "protected_unresolved_untouched": True,
        "analysis_complete_reason": (
            "Case3 실제 전 FSM·단일 ID·차체/복귀 여유·목적지 정지와 "
            "mission/ray/raw-CDR/IMU 독립 감사를 보존함"
        ),
        "evidence": evidence,
        "files": files,
        "retained": retained,
        "selected_counts": {name: len(rows) for name, rows in groups.items()}
        | {"total": len(files)},
        "logical_bytes": sum(row["bytes"] for row in files),
        "allocated_bytes": sum(row["allocated_bytes"] for row in files),
        "before_disk": before,
        "open_fd_and_mmap_clear": True,
        "canonical_samples_results_metadata_manifests_sources_retained": True,
        "created_ns": time.time_ns(),
    }
    write_new(output, value)
    return value


def validate_plan(plan_path: Path) -> dict:
    plan = load(plan_path)
    assert plan["scope"] == SCOPE and plan["target"] == str(TRIAL)
    assert plan["protected_unresolved_roots"] == [
        str(path) for path in PROTECTED_UNRESOLVED
    ]
    validate_closed_and_analyzed()
    groups = candidate_groups()
    live = [path for rows in groups.values() for path in rows]
    assert [str(path) for path in live] == [row["path"] for row in plan["files"]]
    assert {name: len(rows) for name, rows in groups.items()} == {
        name: plan["selected_counts"][name] for name in EXPECTED_COUNTS
    }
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
    assert all(root.is_dir() for root in PROTECTED_UNRESOLVED)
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

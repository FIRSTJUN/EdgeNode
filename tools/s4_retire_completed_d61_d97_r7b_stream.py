#!/usr/bin/env python3
"""Exact retirement for two audited successful D trials and one duplicate stream.

Only the fixed D61/D97 bag and ray payloads plus the closed R7b streaming
scratch file can be selected.  Current unresolved D100 roots, canonical
samples, metadata, manifests, reports, source snapshots, code, maps and
configuration are never candidates.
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


ALLOWED_ROOT = Path("/workspace/local_data/s4_d_fixed_sensor_20261120")
D97 = ALLOWED_ROOT / "d97_ground_neighbors_r2/d97_native_fixed_start5_npc25_k5_pass20_r2"
D61 = ALLOWED_ROOT / "d61_fixed_start1p5_npc25_pass20"
D100_BASE = (
    ALLOWED_ROOT / "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124"
)
R7B_WRAPPER = (
    D100_BASE / "control_recovery_actor_truth_retry_r7b_20261124/"
    "case2_actor_truth_retry_trial_r7b"
)
R7B = R7B_WRAPPER / "random_route_2026112206_02"
AUTHORIZATION = Path(
    "/workspace/local_data/experiment_retirement_20261123/user-authorization.json"
)
PROTECTED_UNRESOLVED = (
    D100_BASE / "control_recovery_actual_r2_20261124",
    D100_BASE / "control_recovery_tracefree_r3b_20261124",
    D100_BASE / "control_recovery_authoritative_raw_r4_20261124",
    ALLOWED_ROOT / "d100_source_ready_wakeup_20261122_r8/random_route_2026112206_01_r3",
)
SCOPE = "COMPLETED_D61_D97_RAW_AND_R7B_DUPLICATE_STREAM_ONLY_20261124"
EXPECTED_COUNTS = {
    "d97_bag": 1,
    "d97_cdr": 1182,
    "d97_ray_bin": 786,
    "d97_stream": 1,
    "d61_bag": 1,
    "d61_cdr": 977,
    "d61_ray_bin": 747,
    "r7b_stream": 1,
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


def one(root: Path, pattern: str) -> Path:
    rows = sorted(root.glob(pattern))
    assert len(rows) == 1, (root, pattern, rows)
    return rows[0]


def validate_successful_trial(root: Path, tag: str, *, strict: bool) -> dict:
    summary_path = root / "summary.json"
    summary = load(summary_path)
    assert summary["success"] is True and not summary.get("error")
    assert summary["phases"] == [
        "NORMAL", "AVOID_ENTRY", "AVOID_HOLD", "RETURN", "NORMAL"
    ]
    assert summary["dynamic_completed"] == 1
    assert summary["normal_resumed_s"] >= 3.0
    assert summary["stop_confirmed"] is True
    assert summary["final_stop_confirmed"] is True
    assert summary["restored"] is True
    assert summary["rosbag_exit_code"] == 0
    assert summary["ray_source_archive_exit_code"] == 0
    assert (root / "bag/metadata.yaml").is_file()
    assert (root / "ray-source-archive/manifest.json").is_file()

    exits_path = root / f"closed-independent-audit-exits-{tag}.json"
    exits = json.loads(exits_path.read_text())
    assert len(exits) == 6 and all(row["exit_code"] == 0 for row in exits)

    dynamic_path = root / f"dynamic-overtake-audit-{tag}.json"
    dynamic = load(dynamic_path)
    assert dynamic["success"] is True
    assert dynamic["dynamic_completed"] == 1
    assert dynamic["ordered_dynamic_phases"] is True
    assert dynamic["actual_pass_during_hold"] is True
    assert dynamic["minimum_actual_return_front_gap_m"] >= 8.0
    assert dynamic["minimum_timestamped_actor_clearance_m"] >= 0.4
    assert dynamic["actual_actor_overlap_frames"] == []
    assert dynamic["static_lateral_frames"] == []
    assert dynamic["maximum_truth_rpc_clock_error_s"] < 0.15

    mission_path = root / f"final-mission-audit-{tag}.json"
    mission = load(mission_path)
    assert mission["collision_messages"] == 0
    assert mission["sensor_hold_messages"] == 0
    assert mission["armed_sensor_hold_events"] == []
    assert mission["unexpected_empty_path_messages"] == 0
    assert mission["forbidden_boundary_contact_samples"] == {}
    assert mission["physical_c3_contact_samples"] == {}
    assert mission["road_containment_unproven_frames"] == 0
    assert mission["source_age_max_s"] <= 0.6

    tracking_path = root / f"tracking-analysis-{tag}.json"
    tracking = load(tracking_path)
    assert tracking["success"] is True
    assert tracking["source_ready_fraction"] == 1.0

    transport_paths = [
        root / f"rear-ray-transport-audit-{tag}.json",
        root / f"raw-cdr-source-audit-{tag}.json",
        root / f"original-imu-transport-audit-{tag}.json",
    ]
    assert all(load(path)["success"] is True for path in transport_paths)
    strict_path = root / f"strict-safety-{tag}.json"
    if strict:
        assert load(strict_path)["all_six_zero"] is True

    result = {
        "summary": proof(summary_path),
        "metadata": proof(root / "bag/metadata.yaml"),
        "canonical_samples": proof(root / "samples-finalized.jsonl"),
        "closed_audit_exits": proof(exits_path),
        "dynamic_audit": proof(dynamic_path),
        "mission_audit": proof(mission_path),
        "tracking_audit": proof(tracking_path),
        "ray_audit": proof(transport_paths[0]),
        "raw_cdr_audit": proof(transport_paths[1]),
        "imu_audit": proof(transport_paths[2]),
    }
    if strict:
        result["strict_safety"] = proof(strict_path)
    return result


def validate_r7b_stream() -> dict:
    summary_path = R7B / "summary.json"
    summary = load(summary_path)
    assert summary["success"] is True and not summary.get("error")
    assert summary["phases"] == [
        "NORMAL", "AVOID_ENTRY", "AVOID_HOLD", "RETURN", "NORMAL"
    ]
    assert summary["dynamic_completed"] == 1
    assert summary["final_stop_confirmed"] is True and summary["restored"] is True
    canonical = R7B / "samples-finalized.jsonl"
    alias = R7B / "samples.jsonl"
    stream = R7B / "samples-stream.jsonl"
    assert sha256(canonical) == summary["sample_seal"]["sha256"]
    canonical_info = canonical.stat()
    alias_info = alias.stat()
    stream_info = stream.stat()
    assert (canonical_info.st_dev, canonical_info.st_ino) == (
        alias_info.st_dev, alias_info.st_ino
    )
    assert canonical_info.st_nlink >= 2
    assert (stream_info.st_dev, stream_info.st_ino) != (
        canonical_info.st_dev, canonical_info.st_ino
    )
    assert 0 < stream_info.st_size <= canonical_info.st_size

    tag = "d100-r7b-case2-root-r1"
    assert load(R7B / f"dynamic-overtake-audit-{tag}.json")["success"] is True
    mission = load(R7B / f"final-mission-audit-{tag}.json")
    assert mission["collision_messages"] == 0
    assert mission["sensor_hold_messages"] == 0
    assert mission["unexpected_empty_path_messages"] == 0
    assert mission["forbidden_boundary_contact_samples"] == {}
    assert mission["physical_c3_contact_samples"] == {}
    assert mission["road_containment_unproven_frames"] == 0
    retirement = load(
        R7B_WRAPPER / "completed-r7b-case2-raw-retirement-receipt.json"
    )
    assert retirement["deleted_files"] == 3552
    assert retirement["all_retained_reverified"] is True
    return {
        "summary": proof(summary_path),
        "canonical_samples": proof(canonical),
        "canonical_alias": proof(alias),
        "dynamic_audit": proof(R7B / f"dynamic-overtake-audit-{tag}.json"),
        "mission_audit": proof(R7B / f"final-mission-audit-{tag}.json"),
        "prior_raw_retirement": proof(
            R7B_WRAPPER / "completed-r7b-case2-raw-retirement-receipt.json"
        ),
    }


def candidate_groups() -> dict[str, list[Path]]:
    groups = {
        "d97_bag": sorted(D97.glob("bag/bag_*.db3")),
        "d97_cdr": sorted(D97.glob("ray-source-archive/**/*.cdr")),
        "d97_ray_bin": sorted(D97.glob("ray-source-archive/**/*.bin")),
        "d97_stream": [D97 / "samples-stream.jsonl"],
        "d61_bag": sorted(D61.glob("bag/bag_*.db3.zst")),
        "d61_cdr": sorted(D61.glob("ray-source-archive/**/*.cdr")),
        "d61_ray_bin": sorted(D61.glob("ray-source-archive/**/*.bin")),
        "r7b_stream": [R7B / "samples-stream.jsonl"],
    }
    assert {name: len(paths) for name, paths in groups.items()} == EXPECTED_COUNTS
    rows = [path for paths in groups.values() for path in paths]
    assert len(rows) == len(set(rows))
    for path in rows:
        assert path.is_file() and not path.is_symlink()
        assert path.resolve() == path and path.is_relative_to(ALLOWED_ROOT)
        assert all(not path.is_relative_to(root) for root in PROTECTED_UNRESOLVED)

    assert {
        path for path in (D97 / "bag").iterdir() if path.is_file()
    } == set(groups["d97_bag"]) | {D97 / "bag/metadata.yaml"}
    assert {
        path for path in (D61 / "bag").iterdir() if path.is_file()
    } == set(groups["d61_bag"]) | {D61 / "bag/metadata.yaml"}
    assert {
        path for path in (D97 / "ray-source-archive").rglob("*") if path.is_file()
    } == set(groups["d97_cdr"]) | set(groups["d97_ray_bin"]) | {
        D97 / "ray-source-archive/manifest.json"
    }
    assert {
        path for path in (D61 / "ray-source-archive").rglob("*") if path.is_file()
    } == set(groups["d61_cdr"]) | set(groups["d61_ray_bin"]) | {
        D61 / "ray-source-archive/manifest.json"
    }
    return groups


def verify_not_open(rows: list[dict]) -> None:
    identities = {(row["device"], row["inode"]) for row in rows}
    for process in Path("/proc").glob("[0-9]*"):
        try:
            for descriptor in (process / "fd").iterdir():
                try:
                    target = os.readlink(descriptor)
                    info = descriptor.stat()
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
                assert (info.st_dev, info.st_ino) not in identities, (
                    f"open selected inode: {process.name}:{target}"
                )
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue


def retained_files(selected: set[Path]) -> list[Path]:
    rows = []
    for root in (D97, D61, R7B):
        rows.extend(
            path for path in root.rglob("*")
            if path.is_file() and not path.is_symlink() and path not in selected
        )
    rows.extend(
        path for path in R7B_WRAPPER.iterdir()
        if path.is_file() and not path.is_symlink()
    )
    rows.append(AUTHORIZATION)
    return sorted(set(rows))


def validate_completion() -> dict:
    authorization = load(AUTHORIZATION)
    assert authorization["used_data_delete_allowed"] is True
    assert authorization["unresolved_unique_data_delete_allowed"] is False
    assert Path(authorization["allowed_data_root"]) == ALLOWED_ROOT
    for root in PROTECTED_UNRESOLVED:
        assert root.is_dir()
    return {
        "d97": validate_successful_trial(D97, "d97-first-actual-r2", strict=True),
        "d61": validate_successful_trial(D61, "d61-first-qualified-r1", strict=False),
        "r7b_stream": validate_r7b_stream(),
        "authorization": proof(AUTHORIZATION),
    }


def create_plan(output: Path) -> dict:
    assert not output.exists()
    evidence = validate_completion()
    groups = candidate_groups()
    paths = [path for rows in groups.values() for path in rows]
    files = [proof(path) for path in paths]
    verify_not_open(files)
    retained = [proof(path) for path in retained_files(set(paths))]
    before = shutil.disk_usage("/workspace")._asdict()
    value = {
        "scope": SCOPE,
        "targets": [str(D97), str(D61), str(R7B / "samples-stream.jsonl")],
        "protected_unresolved_roots": [str(path) for path in PROTECTED_UNRESOLVED],
        "protected_unresolved_untouched": True,
        "analysis_complete_reason": (
            "D61/D97는 실제 전 FSM·독립6도구·정지·복원이 통과한 완료 성공 시험이며, "
            "R7b stream은 sealed canonical samples와 최종 감사가 보존된 중복 임시 표현임"
        ),
        "evidence": evidence,
        "files": files,
        "retained": retained,
        "selected_counts": {name: len(rows) for name, rows in groups.items()}
        | {"total": len(files)},
        "logical_bytes": sum(row["bytes"] for row in files),
        "allocated_bytes": sum(row["allocated_bytes"] for row in files),
        "before_disk": before,
        "open_fd_clear": True,
        "canonical_samples_results_metadata_manifests_sources_retained": True,
        "created_ns": time.time_ns(),
    }
    write_new(output, value)
    return value


def validate_plan(plan_path: Path) -> dict:
    plan = load(plan_path)
    assert plan["scope"] == SCOPE
    assert plan["protected_unresolved_roots"] == [
        str(path) for path in PROTECTED_UNRESOLVED
    ]
    validate_completion()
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
        "open_fd_clear": True,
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
    for root in PROTECTED_UNRESOLVED:
        assert root.is_dir()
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

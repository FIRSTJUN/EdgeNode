#!/usr/bin/env python3
"""Retire only the analyzed raw bag/ray payload of the closed D100 gate trial.

The target is intentionally hard-coded.  The current R2 failure and every
JSON/report/sample/source snapshot are outside the deletion allow-list.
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
ROOT = BASE / "actual_negative_gate"
TRIAL = ROOT / "random_route_2026112206_02"
PROTECTED_R2 = BASE / "control_recovery_actual_r2_20261124"
REPORT = Path("/workspace/docs/s4_d_timing_trace_d100.md")
SCOPE = "COMPLETED_D100_NEGATIVE_GATE_RAW_BAG_RAY_ONLY_20261124"
EXPECTED_COUNTS = {"bag": 33, "ray": 1765}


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
        "mtime_ns": info.st_mtime_ns,
    }


def write_new(path: Path, value: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2)
        stream.flush()
        os.fsync(stream.fileno())


def load(path: Path) -> dict:
    value = json.loads(path.read_text())
    assert isinstance(value, dict), path
    return value


def candidates() -> list[Path]:
    assert TRIAL.is_dir() and TRIAL.resolve() == TRIAL
    assert PROTECTED_R2.is_dir() and PROTECTED_R2.resolve() == PROTECTED_R2
    bag = sorted((TRIAL / "bag").glob("bag_*.db3.zstd"))
    ray = sorted((TRIAL / "ray-source-archive/blobs").glob("*.zst"))
    assert len(bag) == EXPECTED_COUNTS["bag"]
    assert len(ray) == EXPECTED_COUNTS["ray"]
    rows = bag + ray
    for path in rows:
        assert path.is_file() and not path.is_symlink()
        assert path.resolve() == path
        assert path.is_relative_to(TRIAL)
        assert not path.is_relative_to(PROTECTED_R2)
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
    return rows


def validate_closed_and_analyzed() -> dict:
    summary_path = TRIAL / "summary.json"
    summary = load(summary_path)
    assert summary["success"] is False
    assert summary["error"] == "D trial reached an emergency stop"
    assert summary["stop_confirmed"] is True
    assert summary["rosbag_exit_code"] == 0
    assert summary["rosbag_metadata_present"] is True
    assert summary["ray_source_archive_exit_code"] == 0
    assert summary["native_bag_full_byte_verification"]["success"] is True
    assert summary["restore_error"] == ""

    restoration_path = ROOT / "separate-actual-stop-and-scene-restoration.json"
    restoration = load(restoration_path)
    assert restoration["success"] is True and restoration["actual_stopped"] is True
    assert restoration["original_summary_sha256"] == sha256(summary_path)

    owned_stop_path = ROOT / "owned-stack-safe-stop-after-brake-recovery.json"
    owned_stop = load(owned_stop_path)
    assert owned_stop["control_publishers_after_stop"] == 0
    assert owned_stop["parameters_before_stop"]["enable_drive"] is False
    actual = owned_stop["actual_stopped_before_signal"]
    assert actual["vehicle_state"]["brake"] >= 0.6
    assert actual["vehicle_state"]["gear_mode"] == "GEAR_MODE_P"

    recovery_path = ROOT / "postfailure-actual-brake-recovery.json"
    recovery = load(recovery_path)
    assert recovery["success"] is True

    byte_path = TRIAL / "native-bag-byte-verification.json"
    byte_proof = load(byte_path)
    assert byte_proof["success"] is True
    assert byte_proof["total_messages"] == summary["native_bag_full_byte_verification"]["total_messages"]
    assert (TRIAL / "bag/metadata.yaml").is_file()
    assert (TRIAL / "ray-source-archive/manifest.json").is_file()

    required_audits = {
        "raw-cdr-source-audit-d100-return-pp-failure-20261124.json": True,
        "rear-ray-transport-audit-d100-return-pp-failure-20261124.json": True,
        "original-imu-transport-audit-d100-return-pp-failure-20261124.json": True,
        "dynamic-overtake-audit-d100-return-pp-failure-20261124.json": False,
    }
    for name, expected in required_audits.items():
        value = load(TRIAL / name)
        assert value["success"] is expected
    assert (TRIAL / "final-mission-audit-d100-return-pp-failure-20261124.json").is_file()
    assert (TRIAL / "samples-finalized.jsonl").is_file()
    assert (TRIAL / "source-snapshot.tar.gz").is_file()
    assert REPORT.is_file()

    # The later R2 trial is the current unresolved original and is protected.
    assert (PROTECTED_R2 / "random_route_2026112206_02/bag/metadata.yaml").is_file()
    assert (PROTECTED_R2 / "random_route_2026112206_02/summary.json").is_file()
    return {
        "summary": proof(summary_path),
        "restoration": proof(restoration_path),
        "owned_stack_stop": proof(owned_stop_path),
        "actual_brake_recovery": proof(recovery_path),
        "native_bag_verification": proof(byte_path),
        "report": proof(REPORT),
    }


def verify_not_open(rows: list[dict]) -> None:
    identities = {(row["device"], row["inode"]) for row in rows}
    prefix = str(TRIAL) + "/"
    for process in Path("/proc").glob("[0-9]*"):
        try:
            for descriptor in (process / "fd").iterdir():
                try:
                    target = os.readlink(descriptor)
                    info = descriptor.stat()
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
                assert not target.startswith(prefix), f"open trial file: {process.name}:{target}"
                assert (info.st_dev, info.st_ino) not in identities, f"open selected inode: {process.name}:{target}"
            try:
                mappings = (process / "maps").read_text().splitlines()
            except (FileNotFoundError, PermissionError, ProcessLookupError, UnicodeDecodeError):
                mappings = []
            assert not any(prefix in line for line in mappings), f"mapped trial file: {process.name}"
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue


def retained_files(selected: set[Path]) -> list[Path]:
    # Preserve every non-selected trial file, including all JSON, metadata,
    # reports, samples, manifests, source/runtime snapshots and logs.
    rows = [path for path in TRIAL.rglob("*") if path.is_file() and not path.is_symlink() and path not in selected]
    rows.extend([
        ROOT / "separate-actual-stop-and-scene-restoration.json",
        ROOT / "owned-stack-safe-stop-after-brake-recovery.json",
        ROOT / "postfailure-actual-brake-recovery.json",
        REPORT,
    ])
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
            "제어 예외와 운동시각 실패 분석, 안전정지 수정 및 후속 R2 실제 ACK/주행 재검증이 완료되어 "
            "이전 실패의 raw bag/ray payload는 더 이상 현재 원인 분석의 유일 원본이 아님"
        ),
        "current_r2_protected": str(PROTECTED_R2),
        "current_r2_untouched": True,
        "evidence": evidence,
        "files": selected_rows,
        "retained": retained_rows,
        "selected_counts": {"bag": EXPECTED_COUNTS["bag"], "ray": EXPECTED_COUNTS["ray"], "total": len(selected_rows)},
        "logical_bytes": sum(row["bytes"] for row in selected_rows),
        "allocated_bytes": sum(row["allocated_bytes"] for row in selected_rows),
        "before_disk": before,
        "open_fd_and_mmap_clear": True,
        "all_json_reports_metadata_samples_and_snapshots_retained": True,
        "created_ns": time.time_ns(),
    }
    write_new(output, value)
    return value


def validate_plan(plan_path: Path) -> dict:
    plan = load(plan_path)
    assert plan["scope"] == SCOPE and plan["target"] == str(TRIAL)
    assert plan["current_r2_protected"] == str(PROTECTED_R2)
    validate_closed_and_analyzed()
    live = candidates()
    assert [str(path) for path in live] == [row["path"] for row in plan["files"]]
    for row in plan["files"]:
        path = Path(row["path"])
        info = path.stat()
        assert stat.S_ISREG(info.st_mode) and not path.is_symlink()
        assert (info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns) == (
            row["device"], row["inode"], row["bytes"], row["mtime_ns"]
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
        "current_r2_untouched": True,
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
    with journal.open("x") as stream:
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
        "logical_bytes_removed": plan["logical_bytes"],
        "allocated_bytes_listed": plan["allocated_bytes"],
        "before_disk": before,
        "after_disk": after,
        "observed_free_bytes_increase": after["free"] - before["free"],
        "journal": str(journal),
        "all_retained_reverified": True,
        "current_r2_untouched": True,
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
    print(json.dumps({key: value for key, value in result.items() if key not in {"files", "retained"}}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()

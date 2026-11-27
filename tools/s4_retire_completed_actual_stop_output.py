#!/usr/bin/env python3
"""Retire one fully analyzed D100 failure's raw payload, never its results.

The scope is intentionally non-generic.  ``plan`` records every permitted
path, inode and digest.  ``verify`` replays every guard without changing data.
Only an explicit later ``apply`` invocation can unlink exactly those paths.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import stat
import subprocess
import time
import xml.etree.ElementTree as ET


WORKSPACE = Path("/workspace")
BASE = WORKSPACE / (
    "local_data/s4_d_fixed_sensor_20261120/"
    "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124"
)
TRIAL = BASE / "actual_stop_output/random_route_2026112206_02"
FOLLOWUP_ROOT = BASE / "control_recovery_actual_20261124"
FOLLOWUP_TRIAL = FOLLOWUP_ROOT / "random_route_2026112206_02"
FIXTURE = WORKSPACE / (
    "ros2_ws/src/edgenode_dynamic_overtake/test/data/"
    "d100-hold-negative-time-budget-20261124.json"
)
AUTHORIZATION = WORKSPACE / (
    "local_data/experiment_retirement_20261123/user-authorization.json"
)
RETIREMENT_ROOT = WORKSPACE / "local_data/experiment_retirement_20261124"
PLAN = RETIREMENT_ROOT / "completed-actual-stop-output-plan-r1.json"
RECEIPT = RETIREMENT_ROOT / "completed-actual-stop-output-delete-receipt-r1.json"
JOURNAL = RECEIPT.with_suffix(".deleted.jsonl")
PENDING_MARKER = TRIAL / "RAW_DATA_RETIREMENT_PENDING.json"
FINAL_MARKERS = (
    TRIAL / "RAW_DATA_RETIRED.json",
    TRIAL / "bag/RAW_DATA_RETIRED.json",
    TRIAL / "ray-source-archive/RAW_DATA_RETIRED.json",
)
SCOPE = "D100_COMPLETED_ACTUAL_STOP_OUTPUT_EXACT_RAW_DELETE_RESULTS_RETAINED"
EXPECTED_ERROR = "live topic freshness failed after latest DDS admission"
EXPECTED_BAG_FILES = 26
EXPECTED_RAY_BLOBS = 1382


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(8 * 1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def load_json(path):
    with path.open("r", encoding="utf-8") as stream:
        return json.load(stream)


def exclusive_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())


def fsync_directory(path):
    descriptor = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def canonical_regular(path):
    if path.is_symlink() or not path.is_file():
        raise RuntimeError("regular non-symlink required: " + str(path))
    if path.resolve(strict=True) != path:
        raise RuntimeError("noncanonical path: " + str(path))


def deletion_category(path):
    canonical_regular(path)
    if path.parent == TRIAL / "bag" and re.fullmatch(
        r"bag_[0-9]+\.db3\.zstd", path.name
    ):
        return "CLOSED_NATIVE_ROSBAG_ZSTD"
    if path.parent == TRIAL / "ray-source-archive/blobs" and re.fullmatch(
        r"[0-9a-f]{64}\.zst", path.name
    ):
        return "CLOSED_RAY_CDR_CAS_BLOB"
    raise RuntimeError("path is outside the exact deletion allowlist: " + str(path))


def selected_paths():
    if TRIAL.resolve(strict=True) != TRIAL or not TRIAL.is_dir():
        raise RuntimeError("exact trial root unavailable")
    bag = sorted((TRIAL / "bag").glob("bag_*.db3.zstd"))
    rays = sorted((TRIAL / "ray-source-archive/blobs").glob("*.zst"))
    if len(bag) != EXPECTED_BAG_FILES or len(rays) != EXPECTED_RAY_BLOBS:
        raise RuntimeError(
            f"raw inventory changed: bag={len(bag)} ray={len(rays)}"
        )
    # The sealed samples remain as compact diagnostic evidence.  Only the
    # independently byte-verified bag archives and ray/CDR CAS blobs retire.
    paths = bag + rays
    for path in paths:
        deletion_category(path)
    # Nothing else in either raw container may be an unlisted binary payload.
    bag_files = {path for path in (TRIAL / "bag").iterdir() if path.is_file()}
    expected_bag = set(bag) | {TRIAL / "bag/metadata.yaml"}
    if bag_files != expected_bag:
        raise RuntimeError("unexpected bag container member")
    ray_root_files = {
        path for path in (TRIAL / "ray-source-archive").iterdir() if path.is_file()
    }
    if ray_root_files != {TRIAL / "ray-source-archive/manifest.json"}:
        raise RuntimeError("unexpected ray archive root member")
    blob_files = {
        path
        for path in (TRIAL / "ray-source-archive/blobs").iterdir()
        if path.is_file()
    }
    if blob_files != set(rays):
        raise RuntimeError("unlisted ray blob")
    return paths


def proof(path):
    canonical_regular(path)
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


def validate_terminal_and_analysis_evidence():
    summary_path = TRIAL / "summary.json"
    summary = load_json(summary_path)
    if not (
        summary.get("error") == EXPECTED_ERROR
        and summary.get("stop_confirmed") is True
        and summary.get("restored") is True
        and summary.get("final_stop_confirmed") is True
        and summary.get("rosbag_exit_code") == 0
        and summary.get("rosbag_metadata_present") is True
        and summary.get("ray_source_archive_exit_code") == 0
        and summary.get("saved_route_unchanged") is True
        and summary.get("native_bag_full_byte_verification", {}).get("success")
        is True
    ):
        raise RuntimeError("original trial is not closed/restored/byte-verified")
    if summary.get("sample_seal", {}).get("terminal_error_rows_preserved") is not True:
        raise RuntimeError("terminal sample rows were not sealed")

    audit_names = (
        "raw-cdr-source-audit-d100-random-campaign-r29b.json",
        "rear-ray-transport-audit-d100-random-campaign-r29b.json",
        "original-imu-transport-audit-d100-random-campaign-r29b.json",
    )
    for name in audit_names:
        if load_json(TRIAL / name).get("success") is not True:
            raise RuntimeError("raw analysis incomplete: " + name)
    strict = load_json(TRIAL / "strict-safety-d100-random-campaign-r29b.json")
    if strict.get("all_six_zero") is not True:
        raise RuntimeError("original strict safety result not preserved")
    native = load_json(TRIAL / "native-bag-byte-verification.json")
    if not (
        native.get("success") is True
        and native.get("total_messages") == 28135
        and len(native.get("files", [])) == EXPECTED_BAG_FILES
        and all(row.get("success") for row in native.get("files", []))
    ):
        raise RuntimeError("native bag byte verification incomplete")

    fixture = load_json(FIXTURE)
    if not (
        fixture.get("original_trial") == str(TRIAL)
        and fixture.get("original_error") == EXPECTED_ERROR
        and fixture.get("original_limits_unchanged") is True
        and fixture.get("original_rejection")
        == "LONG_CURRENT_RATE_PRECISION_ABOVE_UNCHANGED_0_15"
        and fixture.get("recorded_time_model_rejection", {}).get(
            "source_timestamps_unchanged"
        )
        is True
        and fixture.get("recorded_time_model_rejection", {}).get(
            "original_increment_sources_preserved"
        )
        is True
    ):
        raise RuntimeError("self-contained original failure fixture incomplete")

    regression_path = FOLLOWUP_ROOT / "selected-regressions-after-truth-r2-completion.json"
    regression = load_json(regression_path)
    if not (
        regression.get("exit_code") == 0
        and regression.get("source_selected_tests") == 1408
        and regression.get("new_truth_tests") == 4
        and regression.get("new_restore_settle_tests") == 1
        and regression.get("expected_tests") == 1413
    ):
        raise RuntimeError("final selected regression receipt incomplete")
    suite = ET.parse(
        FOLLOWUP_ROOT / "selected-regressions-after-truth-r2.xml"
    ).getroot().find("testsuite")
    if suite is None or not (
        suite.attrib.get("tests") == "1413"
        and suite.attrib.get("failures") == "0"
        and suite.attrib.get("errors") == "0"
    ):
        raise RuntimeError("final regression XML is not 1413/0/0")

    followup = load_json(FOLLOWUP_TRIAL / "summary.json")
    expected_phases = ["NORMAL", "AVOID_ENTRY", "AVOID_HOLD", "RETURN", "NORMAL"]
    if not (
        followup.get("success") is True
        and followup.get("dynamic_completed") == 1
        and followup.get("phases") == expected_phases
        and followup.get("normal_resumed_s", 0.0) >= 3.0
        and followup.get("autonomous_goal", {}).get("reached") is True
        and followup.get("stop_confirmed") is True
        and followup.get("rosbag_exit_code") == 0
        and followup.get("rosbag_metadata_present") is True
        and followup.get("native_bag_full_byte_verification", {}).get("success")
        is True
    ):
        raise RuntimeError("follow-up actual case2 did not supersede the failure")
    restoration = load_json(FOLLOWUP_ROOT / "separate-scene-restoration-after-case2.json")
    if not (
        restoration.get("success") is True
        and restoration.get("source_trial_success") is True
        and restoration.get("trial_originals_modified") is False
        and restoration.get("actual_stopped") is True
        and restoration.get("actual_parked") is True
        and restoration.get("driving_enabled") is False
    ):
        raise RuntimeError("follow-up scene restoration is incomplete")
    progress = load_json(FOLLOWUP_ROOT / "case2-control-recovery-progress.json")
    if not (
        progress.get("safe_after_trial") is True
        and progress.get("profiles_unchanged") is True
        and progress.get("summary", {}).get("success") is True
        and progress.get("summary", {}).get("dynamic_completed") == 1
    ):
        raise RuntimeError("follow-up actual safe-stop proof is incomplete")

    authorization = load_json(AUTHORIZATION)
    if not (
        authorization.get("used_data_delete_allowed") is True
        and authorization.get("unresolved_unique_data_delete_allowed") is False
        and Path(authorization.get("allowed_data_root", ""))
        == WORKSPACE / "local_data/s4_d_fixed_sensor_20261120"
    ):
        raise RuntimeError("experiment retirement authorization mismatch")

    evidence_paths = [
        summary_path,
        TRIAL / "bag/metadata.yaml",
        TRIAL / "ray-source-archive/manifest.json",
        TRIAL / "native-bag-byte-verification.json",
        TRIAL / "closed-independent-audit-exits-d100-random-campaign-r29b.json",
        TRIAL / "raw-cdr-source-audit-d100-random-campaign-r29b.json",
        TRIAL / "rear-ray-transport-audit-d100-random-campaign-r29b.json",
        TRIAL / "original-imu-transport-audit-d100-random-campaign-r29b.json",
        TRIAL / "strict-safety-d100-random-campaign-r29b.json",
        FIXTURE,
        regression_path,
        FOLLOWUP_ROOT / "selected-regressions-after-truth-r2.xml",
        FOLLOWUP_TRIAL / "summary.json",
        FOLLOWUP_ROOT / "separate-scene-restoration-after-case2.json",
        FOLLOWUP_ROOT / "case2-control-recovery-progress.json",
        AUTHORIZATION,
    ]
    return evidence_paths


def validate_no_runtime_dependency(selected):
    identities = {(path.stat().st_dev, path.stat().st_ino) for path in selected}
    prefix = str(TRIAL) + "/"
    for process in Path("/proc").glob("[0-9]*"):
        try:
            cmdline = (process / "cmdline").read_bytes().replace(b"\0", b" ")
            if str(TRIAL).encode() in cmdline:
                raise RuntimeError("running command references trial: " + str(process))
            for fd in (process / "fd").iterdir():
                try:
                    target = os.readlink(fd)
                    info = fd.stat()
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
                if target.startswith(prefix) or (info.st_dev, info.st_ino) in identities:
                    raise RuntimeError("trial source is open: " + str(fd))
            try:
                maps = (process / "maps").read_text(errors="replace")
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                maps = ""
            if prefix in maps:
                raise RuntimeError("trial source is memory-mapped: " + str(process))
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue

    roots = [
        WORKSPACE / "ros2_ws/src",
        WORKSPACE / "tools",
        WORKSPACE / "config",
        WORKSPACE / "docs",
    ]
    scan = subprocess.run(
        ["rg", "-l", "-F", str(TRIAL), *map(str, roots)],
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    if scan.returncode not in (0, 1):
        raise RuntimeError("dependency scan failed: " + scan.stderr)
    references = {Path(line) for line in scan.stdout.splitlines() if line}
    if references != {FIXTURE}:
        raise RuntimeError(
            "unexpected source/config/tool/report dependency: "
            + ", ".join(map(str, sorted(references)))
        )
    return sorted(map(str, references))


def validate_row(path, row):
    if str(path) != row.get("path"):
        raise RuntimeError("plan path mismatch")
    deletion_category(path)
    info = path.stat()
    current = (
        info.st_dev,
        info.st_ino,
        info.st_size,
        info.st_blocks * 512,
        stat.S_IMODE(info.st_mode),
        info.st_mtime_ns,
    )
    expected = (
        row.get("device"),
        row.get("inode"),
        row.get("bytes"),
        row.get("allocated_bytes"),
        row.get("mode"),
        row.get("mtime_ns"),
    )
    if current != expected or sha256(path) != row.get("sha256"):
        raise RuntimeError("listed source changed: " + str(path))


def plan():
    if PLAN.exists() or RECEIPT.exists() or JOURNAL.exists():
        raise FileExistsError("retirement output already exists")
    for marker in (*FINAL_MARKERS, PENDING_MARKER):
        if marker.exists():
            raise FileExistsError(marker)
    evidence_paths = validate_terminal_and_analysis_evidence()
    selected = selected_paths()
    references = validate_no_runtime_dependency(selected)
    rows = []
    for path in selected:
        row = proof(path)
        row["category"] = deletion_category(path)
        rows.append(row)
    selected_set = set(selected)
    retained = [
        proof(path)
        for path in sorted(TRIAL.rglob("*"))
        if path.is_file() and not path.is_symlink() and path not in selected_set
    ]
    external_evidence = [proof(path) for path in evidence_paths if not path.is_relative_to(TRIAL)]
    unique = {}
    for row in rows:
        unique.setdefault((row["device"], row["inode"]), row)
    result = {
        "scope": SCOPE,
        "created_ns": time.time_ns(),
        "trial": str(TRIAL),
        "analysis_complete_reason": (
            "원래 freshness/운동시각 거부를 self-contained fixture와 1413/0 회귀로 "
            "보존했고, 후속 동일 case2에서 ENTRY-HOLD-RETURN-NORMAL 및 목표 정지와 "
            "별도 장면 복원·실제 안전 정지를 확인함"
        ),
        "authorization": proof(AUTHORIZATION),
        "runtime_references": references,
        "before_disk": shutil.disk_usage(WORKSPACE)._asdict(),
        "file_paths": len(rows),
        "unique_inodes": len(unique),
        "path_bytes_sum": sum(row["bytes"] for row in rows),
        "unique_inode_bytes": sum(row["bytes"] for row in unique.values()),
        "unique_allocated_bytes": sum(
            row["allocated_bytes"] for row in unique.values()
        ),
        "category_counts": {
            category: sum(row["category"] == category for row in rows)
            for category in sorted({row["category"] for row in rows})
        },
        "files": rows,
        "retained_trial_files": retained,
        "external_evidence": external_evidence,
        "markers": [str(path) for path in FINAL_MARKERS],
        "journal": str(JOURNAL),
        "no_compressed_raw_copy_will_remain": True,
        "current_unresolved_case2_untouched": str(FOLLOWUP_TRIAL),
        "project_external_and_nas_untouched": True,
    }
    exclusive_json(PLAN, result)
    fsync_directory(RETIREMENT_ROOT)
    return result


def verify_plan():
    value = load_json(PLAN)
    if value.get("scope") != SCOPE or value.get("trial") != str(TRIAL):
        raise RuntimeError("wrong retirement scope")
    validate_terminal_and_analysis_evidence()
    current = selected_paths()
    planned = [Path(row["path"]) for row in value.get("files", [])]
    if current != planned:
        raise RuntimeError("current raw inventory differs from plan")
    validate_no_runtime_dependency(current)
    for path, row in zip(planned, value["files"]):
        validate_row(path, row)
    for row in value.get("retained_trial_files", []) + value.get(
        "external_evidence", []
    ):
        path = Path(row["path"])
        canonical_regular(path)
        if sha256(path) != row["sha256"] or path.stat().st_size != row["bytes"]:
            raise RuntimeError("retained evidence changed: " + str(path))
    return value


def apply():
    if RECEIPT.exists() or JOURNAL.exists():
        raise FileExistsError("retirement already applied or interrupted")
    for marker in (*FINAL_MARKERS, PENDING_MARKER):
        if marker.exists():
            raise FileExistsError(marker)
    value = verify_plan()
    before = shutil.disk_usage(WORKSPACE)._asdict()
    pending = {
        "scope": SCOPE,
        "state": "PENDING_EXACT_LIST_DELETION",
        "plan": str(PLAN),
        "plan_sha256": sha256(PLAN),
        "journal": str(JOURNAL),
        "created_ns": time.time_ns(),
    }
    exclusive_json(PENDING_MARKER, pending)
    fsync_directory(TRIAL)
    with JOURNAL.open("x", encoding="utf-8") as journal:
        for row in value["files"]:
            entry = {
                "path": row["path"],
                "sha256": row["sha256"],
                "bytes": row["bytes"],
                "device": row["device"],
                "inode": row["inode"],
                "deletion_started_ns": time.time_ns(),
            }
            journal.write(json.dumps(entry, ensure_ascii=False) + "\n")
            journal.flush()
            os.fsync(journal.fileno())
            Path(row["path"]).unlink()
    fsync_directory(JOURNAL.parent)
    for directory in (
        TRIAL,
        TRIAL / "bag",
        TRIAL / "ray-source-archive/blobs",
    ):
        fsync_directory(directory)
    for row in value["retained_trial_files"] + value["external_evidence"]:
        path = Path(row["path"])
        if sha256(path) != row["sha256"] or path.stat().st_size != row["bytes"]:
            raise RuntimeError("retained evidence changed during deletion: " + str(path))
    absent = all(not Path(row["path"]).exists() for row in value["files"])
    if not absent:
        raise RuntimeError("not all listed raw paths were removed")
    final_marker = {
        "scope": SCOPE,
        "raw_data_available": False,
        "direct_original_replay_available": False,
        "results_json_logs_sources_and_metadata_retained": True,
        "plan": str(PLAN),
        "plan_sha256": sha256(PLAN),
        "receipt": str(RECEIPT),
        "journal": str(JOURNAL),
        "deleted_file_paths": value["file_paths"],
        "unique_inode_bytes": value["unique_inode_bytes"],
        "completed_ns": time.time_ns(),
    }
    for marker in FINAL_MARKERS:
        exclusive_json(marker, final_marker)
    after = shutil.disk_usage(WORKSPACE)._asdict()
    receipt = {
        "scope": SCOPE,
        "plan": str(PLAN),
        "plan_sha256": sha256(PLAN),
        "journal": str(JOURNAL),
        "deleted_file_paths": value["file_paths"],
        "unique_inodes_removed": value["unique_inodes"],
        "path_bytes_sum": value["path_bytes_sum"],
        "unique_inode_bytes_removed": value["unique_inode_bytes"],
        "unique_allocated_bytes_listed": value["unique_allocated_bytes"],
        "before_disk": before,
        "after_disk": after,
        "observed_free_bytes_increase": after["free"] - before["free"],
        "all_listed_files_absent": absent,
        "all_retained_evidence_reverified": True,
        "current_unresolved_case2_untouched": FOLLOWUP_TRIAL.is_dir(),
        "project_external_and_nas_untouched": True,
        "completed_ns": time.time_ns(),
    }
    exclusive_json(RECEIPT, receipt)
    fsync_directory(RECEIPT.parent)
    return receipt


def public_summary(value):
    keys = (
        "scope",
        "trial",
        "file_paths",
        "unique_inodes",
        "path_bytes_sum",
        "unique_inode_bytes",
        "unique_allocated_bytes",
        "category_counts",
        "before_disk",
        "after_disk",
        "observed_free_bytes_increase",
        "all_listed_files_absent",
    )
    return {key: value[key] for key in keys if key in value}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("plan", "verify", "apply"))
    args = parser.parse_args()
    if args.action == "plan":
        result = plan()
    elif args.action == "verify":
        result = verify_plan()
    else:
        result = apply()
    print(json.dumps(public_summary(result), ensure_ascii=False, indent=2))

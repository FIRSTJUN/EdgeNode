#!/usr/bin/env python3
"""Retire only the closed, fully analyzed D93 bag and ray raw payloads.

This deliberately preserves every JSON result, report, sample stream, source
snapshot, runtime archive, route, rosbag metadata, and ray manifest.  ``plan``
creates an immutable file-by-file inventory.  ``apply`` revalidates that exact
inventory and requires the scope string as an explicit confirmation.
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
import time


WORKSPACE = Path("/workspace")
DATA_ROOT = WORKSPACE / "local_data/s4_d_fixed_sensor_20261120"
TRIAL = DATA_ROOT / "d93_retry_fixed_start5_npc25_k5_pass20_r1"
RETIREMENT_ROOT = (
    DATA_ROOT / "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124/"
    "tracking_unready_atomic_r19_20261124"
)
AUTHORIZATION = (
    WORKSPACE / "local_data/experiment_retirement_20261123/user-authorization.json"
)
DOC_D93 = WORKSPACE / "docs/s4_d_source_retry_d93.md"
DOC_D94 = WORKSPACE / "docs/s4_d_native_support_d94.md"
D94_SHADOWS = (
    DATA_ROOT / "d94-original-failed-window-bounds-shadow-r3.json",
    DATA_ROOT / "d94-original-three-view-bounds-shadow-r2.json",
)
SCOPE = "COMPLETED_ANALYZED_D93_BAG_AND_RAY_RAW_ONLY_20261125_R19"
EXPECTED_FILES = 1_984
EXPECTED_LOGICAL_BYTES = 4_366_077_889
EXPECTED_ALLOCATED_BYTES = 4_371_550_208
EXPECTED_BAG_MESSAGES = 28_189
EXPECTED_BAG_TOPICS = 57
EXPECTED_RAY_PATH_LIST_SHA256 = (
    "7d7e3db6b38eff9434e9f2f5a1ef9d2fcf5d48990112df4c45cd70eab9fa2b93"
)

CRITICAL_RETAINED = (
    TRIAL / "summary.json",
    TRIAL / "bag/metadata.yaml",
    TRIAL / "ray-source-archive/manifest.json",
    TRIAL / "samples-finalized.jsonl",
    TRIAL / "global-path.json",
    TRIAL / "runtime-stage-manifest.json",
    TRIAL / "strict-safety-d93-retry-first-r1.json",
    TRIAL / "dynamic-overtake-audit-d93-retry-first-r1.json",
    TRIAL / "tracking-analysis-d93-retry-first-r1.json",
    TRIAL / "final-mission-audit-d93-retry-first-r1.json",
    TRIAL / "closed-independent-audit-exits-d93-retry-first-r1.json",
    DOC_D93,
    DOC_D94,
    *D94_SHADOWS,
)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while block := stream.read(8 * 1024 * 1024):
            digest.update(block)
    return digest.hexdigest()


def load(path: Path):
    return json.loads(path.read_text(encoding="utf-8"))


def fsync_directory(path: Path) -> None:
    descriptor = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def write_new(path: Path, value) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, sort_keys=True)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    fsync_directory(path.parent)


def regular(path: Path) -> os.stat_result:
    assert path.is_absolute() and path.resolve() == path, path
    assert path.is_file() and not path.is_symlink(), path
    info = path.stat()
    assert stat.S_ISREG(info.st_mode), path
    return info


def proof(path: Path, *, include_sha: bool = True) -> dict:
    info = regular(path)
    row = {
        "path": str(path),
        "bytes": info.st_size,
        "allocated_bytes": info.st_blocks * 512,
        "device": info.st_dev,
        "inode": info.st_ino,
        "mtime_ns": info.st_mtime_ns,
        "mode": stat.S_IMODE(info.st_mode),
        "hardlink_count": info.st_nlink,
    }
    if include_sha:
        row["sha256"] = sha256(path)
    return row


def target_files() -> list[Path]:
    bag = TRIAL / "bag/bag_0.db3"
    ray_root = TRIAL / "ray-source-archive"
    rays = sorted(
        path for path in ray_root.rglob("*")
        if path.is_file() and not path.is_symlink()
        and path.suffix in {".cdr", ".bin"}
    )
    targets = [bag, *rays]
    assert len(targets) == EXPECTED_FILES
    assert len([path for path in rays if path.suffix == ".cdr"]) == 1_189
    assert len([path for path in rays if path.suffix == ".bin"]) == 794
    manifest = load(ray_root / "manifest.json")
    listed = []
    for key, count in (
        ("files", 794),
        ("raw_cloud_cdr_files", 796),
        ("main_raw_cloud_cdr_files", 393),
    ):
        entries = manifest[key]
        assert len(entries) == count
        for row in entries:
            path = (ray_root / row["path"]).resolve()
            assert path.is_relative_to(ray_root)
            assert path == ray_root / row["path"]
            info = regular(path)
            assert info.st_size == row["bytes"]
            assert sha256(path) == row["sha256"]
            listed.append(path)
    assert len(listed) == len(set(listed)) == 1_983
    assert sorted(listed) == rays
    path_list = "".join(f"{path.relative_to(ray_root)}\n" for path in rays)
    assert hashlib.sha256(path_list.encode()).hexdigest() == EXPECTED_RAY_PATH_LIST_SHA256
    return targets


def allowed_target(path: Path) -> bool:
    if path == TRIAL / "bag/bag_0.db3":
        return True
    return (
        path.is_relative_to(TRIAL / "ray-source-archive")
        and path.suffix in {".cdr", ".bin"}
    )


def validate_scope_and_authorization() -> dict:
    assert WORKSPACE.resolve() == WORKSPACE
    assert DATA_ROOT.resolve() == DATA_ROOT and DATA_ROOT.is_dir()
    assert TRIAL.resolve() == TRIAL and TRIAL.is_dir() and not TRIAL.is_symlink()
    authorization = load(AUTHORIZATION)
    assert authorization["used_data_delete_allowed"] is True
    assert authorization["unresolved_unique_data_delete_allowed"] is False
    assert authorization["morai_termination_or_restart_authorized"] is False
    assert Path(authorization["project_root"]) == WORKSPACE
    assert Path(authorization["allowed_data_root"]) == DATA_ROOT
    return proof(AUTHORIZATION)


def validate_closed_and_analyzed() -> dict:
    summary = load(TRIAL / "summary.json")
    assert summary.get("error")
    assert summary["stop_confirmed"] is True
    assert summary["final_stop_confirmed"] is True
    assert summary["restored"] is True
    assert summary["rosbag_exit_code"] == 0
    assert summary["rosbag_metadata_present"] is True
    assert summary["ray_source_archive_exit_code"] == 0
    assert (TRIAL / "bag/metadata.yaml").is_file()

    tracking = load(TRIAL / "tracking-analysis-d93-retry-first-r1.json")
    mission = load(TRIAL / "final-mission-audit-d93-retry-first-r1.json")
    assert tracking["success"] is True
    assert mission["collision_messages"] == 0
    assert mission["unexpected_empty_path_messages"] == 0
    assert mission["road_containment_unproven_frames"] == 0
    exits = load(TRIAL / "closed-independent-audit-exits-d93-retry-first-r1.json")
    assert isinstance(exits, list) and len(exits) == 6
    assert all("exit_code" in row and Path(row["log"]).is_file() for row in exits)

    assert "후속 [D94 계산 병목 수정]" in DOC_D93.read_text(encoding="utf-8")
    assert "D93" in DOC_D94.read_text(encoding="utf-8")
    for shadow in D94_SHADOWS:
        value = load(shadow)
        assert value["passed"] is True
        assert value["trial"].endswith(TRIAL.name)

    connection = sqlite3.connect(
        f"file:{TRIAL / 'bag/bag_0.db3'}?mode=ro&immutable=1", uri=True
    )
    try:
        assert connection.execute("pragma quick_check").fetchone() == ("ok",)
        assert connection.execute("select count(*) from messages").fetchone()[0] == EXPECTED_BAG_MESSAGES
        assert connection.execute("select count(*) from topics").fetchone()[0] == EXPECTED_BAG_TOPICS
    finally:
        connection.close()

    trial_retained = sorted(
        path for path in TRIAL.rglob("*")
        if path.is_file() and not path.is_symlink() and not allowed_target(path)
    )
    retained_paths = sorted(set([*trial_retained, *CRITICAL_RETAINED]))
    retained = {str(path): proof(path) for path in retained_paths}
    return {
        "summary_error": summary["error"],
        "stop_confirmed": True,
        "final_stop_confirmed": True,
        "scene_restored": True,
        "rosbag_exit_code": 0,
        "ray_source_archive_exit_code": 0,
        "sqlite_quick_check": "ok",
        "sqlite_messages": EXPECTED_BAG_MESSAGES,
        "sqlite_topics": EXPECTED_BAG_TOPICS,
        "d94_shadow_analyses_passed": len(D94_SHADOWS),
        "retained_trial_files": len(trial_retained),
        "retained_total_files": len(retained),
        "retained": retained,
    }


def assert_unused(rows: list[dict]) -> None:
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
                assert not target.startswith(prefix), f"D93 file still open: {target}"
                assert (info.st_dev, info.st_ino) not in identities
            for line in (process / "maps").read_text(errors="replace").splitlines():
                assert prefix not in line, f"D93 file still mapped: {line}"
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue


def validate_row(row: dict) -> Path:
    path = Path(row["path"])
    assert path.is_relative_to(TRIAL) and allowed_target(path)
    info = regular(path)
    assert info.st_nlink == 1 and row["hardlink_count"] == 1
    assert (
        info.st_dev,
        info.st_ino,
        info.st_size,
        info.st_blocks * 512,
        info.st_mtime_ns,
        stat.S_IMODE(info.st_mode),
        info.st_nlink,
    ) == (
        row["device"],
        row["inode"],
        row["bytes"],
        row["allocated_bytes"],
        row["mtime_ns"],
        row["mode"],
        row["hardlink_count"],
    )
    assert sha256(path) == row["sha256"]
    return path


def make_plan(plan_path: Path) -> dict:
    assert not plan_path.exists()
    authorization = validate_scope_and_authorization()
    completion = validate_closed_and_analyzed()
    rows = [proof(path) for path in target_files()]
    assert all(allowed_target(Path(row["path"])) for row in rows)
    assert all(row["hardlink_count"] == 1 for row in rows)
    assert sum(row["bytes"] for row in rows) == EXPECTED_LOGICAL_BYTES
    assert sum(row["allocated_bytes"] for row in rows) == EXPECTED_ALLOCATED_BYTES
    assert_unused(rows)
    value = {
        "scope": SCOPE,
        "authorization": authorization,
        "trial": str(TRIAL),
        "completion": completion,
        "targets": rows,
        "target_files": len(rows),
        "logical_bytes": EXPECTED_LOGICAL_BYTES,
        "allocated_bytes": EXPECTED_ALLOCATED_BYTES,
        "ray_path_list_sha256": EXPECTED_RAY_PATH_LIST_SHA256,
        "before_disk": shutil.disk_usage(WORKSPACE)._asdict(),
        "preservation": {
            "all_json_reports_samples_sources_metadata_manifest_retained": True,
            "code_config_maps_models_routes_git_selected": False,
            "nas_or_external_paths_selected": False,
            "current_d100_or_r19_data_selected": False,
        },
        "runner": str(Path(__file__).resolve()),
        "runner_sha256": sha256(Path(__file__).resolve()),
        "created_ns": time.time_ns(),
    }
    write_new(plan_path, value)
    return value


def apply_plan(plan_path: Path, receipt_path: Path, confirmation: str) -> dict:
    assert confirmation == SCOPE
    assert not receipt_path.exists()
    assert plan_path.is_file() and not plan_path.is_symlink()
    plan = load(plan_path)
    assert plan["scope"] == SCOPE
    assert plan["runner"] == str(Path(__file__).resolve())
    assert plan["runner_sha256"] == sha256(Path(__file__).resolve())
    assert sha256(AUTHORIZATION) == plan["authorization"]["sha256"]
    validate_scope_and_authorization()
    completion = validate_closed_and_analyzed()
    assert completion == plan["completion"]
    rows = plan["targets"]
    assert len(rows) == EXPECTED_FILES
    assert sum(row["bytes"] for row in rows) == EXPECTED_LOGICAL_BYTES
    assert sum(row["allocated_bytes"] for row in rows) == EXPECTED_ALLOCATED_BYTES
    paths = [validate_row(row) for row in rows]
    assert paths == target_files()
    assert_unused(rows)

    before = shutil.disk_usage(WORKSPACE)._asdict()
    marker = {
        "scope": SCOPE,
        "raw_data_available": False,
        "direct_original_replay_available": False,
        "results_reports_samples_sources_metadata_manifest_retained": True,
        "plan": str(plan_path),
        "plan_sha256": sha256(plan_path),
        "receipt": str(receipt_path),
        "target_files": EXPECTED_FILES,
        "logical_bytes": EXPECTED_LOGICAL_BYTES,
        "created_ns": time.time_ns(),
    }
    marker_paths = (
        TRIAL / "RAW_DATA_RETIRED.json",
        TRIAL / "bag/RAW_DATA_RETIRED.json",
        TRIAL / "ray-source-archive/RAW_DATA_RETIRED.json",
    )
    assert all(not path.exists() for path in marker_paths)
    journal = receipt_path.with_suffix(".deleted.jsonl")
    with journal.open("x", encoding="utf-8") as stream:
        for row in rows:
            stream.write(json.dumps(row, ensure_ascii=False, sort_keys=True) + "\n")
        stream.flush()
        os.fsync(stream.fileno())
    fsync_directory(journal.parent)
    for path in paths:
        path.unlink()
    for directory in sorted({path.parent for path in paths}):
        fsync_directory(directory)

    assert all(not path.exists() for path in paths)
    planned_trial_retained = sorted(
        name for name in completion["retained"]
        if Path(name).is_relative_to(TRIAL)
    )
    actual_trial_retained = sorted(
        str(path) for path in TRIAL.rglob("*")
        if path.is_file() and not path.is_symlink() and not allowed_target(path)
    )
    assert actual_trial_retained == planned_trial_retained
    for name, retained in completion["retained"].items():
        assert sha256(Path(name)) == retained["sha256"]
    for marker_path in marker_paths:
        write_new(marker_path, marker)
    after = shutil.disk_usage(WORKSPACE)._asdict()
    result = {
        "scope": SCOPE,
        "trial": str(TRIAL),
        "plan": str(plan_path),
        "plan_sha256": sha256(plan_path),
        "journal": str(journal),
        "journal_sha256": sha256(journal),
        "deleted_files": EXPECTED_FILES,
        "logical_bytes_removed": EXPECTED_LOGICAL_BYTES,
        "allocated_bytes_listed": EXPECTED_ALLOCATED_BYTES,
        "before_disk": before,
        "after_disk": after,
        "observed_free_bytes_increase": after["free"] - before["free"],
        "all_listed_files_absent": True,
        "critical_results_reverified": True,
        "all_markers_written": all(path.is_file() for path in marker_paths),
        "MORAI_process_signalled": False,
        "host_terminal_signalled": False,
        "D_stack_process_signalled": False,
        "completed_ns": time.time_ns(),
    }
    write_new(receipt_path, result)
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("plan", "apply"))
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument("--receipt", type=Path)
    parser.add_argument("--confirm")
    args = parser.parse_args()
    plan_path = args.plan.resolve()
    assert plan_path.parent == RETIREMENT_ROOT and plan_path.name.endswith(".json")
    if args.action == "plan":
        assert args.receipt is None and args.confirm is None
        result = make_plan(plan_path)
    else:
        assert args.receipt is not None
        receipt_path = args.receipt.resolve()
        assert receipt_path.parent == RETIREMENT_ROOT
        assert receipt_path.name.endswith(".json")
        result = apply_plan(
            plan_path, receipt_path, args.confirm or ""
        )
    print(json.dumps({
        key: result[key] for key in result
        if key not in {"targets", "completion"}
    }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()

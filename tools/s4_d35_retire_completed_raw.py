#!/usr/bin/env python3
"""Retire only the completed D35 raw archives approved by the user.

This is deliberately a one-shot, fail-closed tool.  It validates the closed
trial evidence and every archive member before unlinking the exact paths.  It
never removes directories, metadata, reports, samples, source snapshots, or
runtime resources.
"""

from __future__ import annotations

import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import time
from typing import Any


WORKSPACE = Path("/workspace").resolve()
DATA_ROOT = (WORKSPACE / "local_data/s4_d_fixed_sensor_20261120").resolve()
TRIAL = (DATA_ROOT / "d35_fixed_start5_npc30_pass20").resolve()
RAY_DIR = (TRIAL / "ray-source-chunks").resolve()
BAG = (TRIAL / "bag/bag_0.db3.zst").resolve()

SUMMARY = TRIAL / "summary.json"
RESTORE_RECEIPT = DATA_ROOT / "d35-failed-trial-restoration-receipt-r1.json"
STOP_RECEIPT = DATA_ROOT / "d35-failed-trial-stop-confirmed-r1.json"
BAG_RECEIPT = TRIAL / "lossless-bag-preservation.json"
RAY_RECEIPT = TRIAL / "lossless-ray-source-chunks.json"
METADATA = TRIAL / "bag/metadata.yaml"
RAY_MANIFEST = TRIAL / "ray-source-archive/manifest.json"
ROSBAG_LOG = TRIAL / "rosbag-console.log"
RAY_LOG = TRIAL / "ray-archive-console.log"

PREFLIGHT = DATA_ROOT / "d35-completed-raw-retirement-preflight-r1.json"
JOURNAL = DATA_ROOT / "d35-completed-raw-retirement-journal-r1.jsonl"
RECEIPT = DATA_ROOT / "d35-completed-raw-retirement-receipt-r1.json"
PIN = DATA_ROOT / "d35-completed-raw-retirement-pin-r1.json"

EXPECTED = {
    "summary_sha256": "db7561fe116c1de1686fddd15376c25f4068478f5cfb76c263e22ac8befa1c1e",
    "restore_receipt_sha256": "f5be36da8d5360d45013ad30cd37e096656adf8c948329b3da4e59148210dd85",
    "stop_receipt_sha256": "e8b8effd0a2624e1f21e744b6357f14d27e10b13817f7711b060d09f1be968d8",
    "bag_receipt_sha256": "f29fa8a81db712c82a3354640668fbcc89fb20baf4d244426470243216a2a7f8",
    "ray_receipt_sha256": "940abd49b63d5d35b1450e6a3f27b5dc4eea64a714c13df5c8b87ceeb3f24d6e",
    "metadata_sha256": "7a8730016e729efeec0c6a3db8c42e0e73dbef0b3432410632e2fd9ca3491754",
    "ray_manifest_sha256": "621b5ef7506439e4a29c76f7246ddefbcb484a71e9f66f5890c775b3049a5d6e",
    "rosbag_log_sha256": "f4fd23922d44842fecfaeb6c9b7bdc81efb58a4572db68b53d860ea5eac9441f",
    "ray_log_sha256": "126d69a97b6d07f77647b78233978acbf7bb2945a588951f7a63f957cad68940",
    "bag_archive_sha256": "6f8bb75c08d6d5a53f0ff51ec04d97db2cf4c5c686d83979860025612670a9ec",
    "bag_original_sha256": "a371b1cb38414ce2d3bca4d62a6ed9426a1c8d6b2ec206f622d63fd68ad6e2b6",
    "bag_archive_bytes": 1_539_114_455,
    "bag_original_bytes": 3_099_635_712,
    "ray_count": 1_944,
    "ray_archive_bytes": 1_223_289_220,
    "total_count": 1_945,
    "total_archive_bytes": 2_762_403_675,
    "total_allocated_bytes": 2_767_163_392,
}


def fail(message: str) -> None:
    raise RuntimeError(message)


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(8 * 1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def load_json(path: Path) -> dict[str, Any]:
    value = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        fail(f"JSON object required: {path}")
    return value


def atomic_json(path: Path, value: dict[str, Any]) -> None:
    temporary = path.with_name(f".{path.name}.tmp-{os.getpid()}")
    payload = json.dumps(value, ensure_ascii=False, indent=2, sort_keys=True) + "\n"
    with temporary.open("x", encoding="utf-8") as stream:
        stream.write(payload)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)
    directory_fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(directory_fd)
    finally:
        os.close(directory_fd)


def relative(path: Path) -> str:
    return str(path.relative_to(WORKSPACE))


def disk_free() -> int:
    return shutil.disk_usage(WORKSPACE).free


def stat_record(path: Path, expected_sha256: str) -> dict[str, Any]:
    if path.is_symlink() or not path.is_file():
        fail(f"regular non-symlink file required: {path}")
    stat = path.stat(follow_symlinks=False)
    if stat.st_nlink != 1:
        fail(f"unexpected hard-link count {stat.st_nlink}: {path}")
    actual_sha256 = sha256_file(path)
    if actual_sha256 != expected_sha256:
        fail(f"SHA256 mismatch: {path}: {actual_sha256} != {expected_sha256}")
    return {
        "path": relative(path),
        "sha256": actual_sha256,
        "bytes": stat.st_size,
        "allocated_bytes": stat.st_blocks * 512,
        "device": stat.st_dev,
        "inode": stat.st_ino,
        "mode": stat.st_mode,
        "nlink": stat.st_nlink,
        "mtime_ns": stat.st_mtime_ns,
        "ctime_ns": stat.st_ctime_ns,
    }


def proc_identity(proc: Path) -> dict[str, Any]:
    identity: dict[str, Any] = {"uid": None, "state": None, "name": None}
    try:
        for line in (proc / "status").read_text(encoding="utf-8", errors="replace").splitlines():
            if line.startswith("Name:"):
                identity["name"] = line.split(":", 1)[1].strip()
            if line.startswith("State:"):
                identity["state"] = line.split(":", 1)[1].strip().split()[0]
            if line.startswith("Uid:"):
                identity["uid"] = int(line.split()[1])
    except (FileNotFoundError, PermissionError, ProcessLookupError, ValueError, IndexError):
        return identity
    return identity


def proc_references(targets: list[dict[str, Any]]) -> dict[str, Any]:
    exact_paths = {str(WORKSPACE / item["path"]) for item in targets}
    inode_keys = {(int(item["device"]), int(item["inode"])) for item in targets}
    found: dict[str, list[dict[str, Any]]] = {
        "open_fds": [],
        "memory_maps": [],
        "argv_references": [],
        "kernel_locks": [],
        "same_uid_or_unknown_inspection_denials": [],
        "other_uid_inspection_denials": [],
        "relevant_inspection_denials": [],
        "zombies_without_file_descriptors": [],
    }
    own_pid = os.getpid()
    own_uid = os.getuid()
    inspected_pids: set[int] = set()
    observed_pids: set[int] = set()
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit():
            continue
        pid = int(proc.name)
        if pid == own_pid:
            continue
        observed_pids.add(pid)
        identity = proc_identity(proc)
        uid = identity["uid"]
        if identity["state"] == "Z":
            found["zombies_without_file_descriptors"].append(
                {"pid": pid, "uid": uid, "name": identity["name"], "state": "Z"}
            )
            inspected_pids.add(pid)
            continue
        denied_components: list[str] = []
        try:
            cmdline_raw = (proc / "cmdline").read_bytes()
            argv = [part.decode("utf-8", "replace") for part in cmdline_raw.split(b"\0") if part]
        except PermissionError:
            denied_components.append("cmdline")
            argv = []
        except (FileNotFoundError, ProcessLookupError):
            argv = []
        matching_argv = [arg for arg in argv if arg in exact_paths or str(TRIAL) in arg]
        if matching_argv:
            found["argv_references"].append({"pid": pid, "argv": argv, "matches": matching_argv})
        fd_dir = proc / "fd"
        try:
            fds = list(fd_dir.iterdir())
        except PermissionError:
            denied_components.append("fd_directory")
            fds = []
        except (FileNotFoundError, ProcessLookupError):
            fds = []
        for fd in fds:
            try:
                target = os.readlink(fd)
                stat = fd.stat()
            except PermissionError:
                denied_components.append(f"fd:{fd.name}")
                continue
            except (FileNotFoundError, ProcessLookupError):
                continue
            if target.removesuffix(" (deleted)") in exact_paths or (stat.st_dev, stat.st_ino) in inode_keys:
                found["open_fds"].append({"pid": pid, "fd": fd.name, "target": target})
        maps = proc / "maps"
        try:
            map_lines = maps.read_text(encoding="utf-8", errors="replace").splitlines()
        except PermissionError:
            denied_components.append("maps")
            map_lines = []
        except (FileNotFoundError, ProcessLookupError):
            map_lines = []
        for line in map_lines:
            if any(path in line for path in exact_paths):
                found["memory_maps"].append({"pid": pid, "line": line})
        if denied_components:
            lowered_argv = " ".join(argv).lower()
            recorder_or_analyzer_markers = (
                "ros2 bag",
                "rosbag2",
                "s4_d_morai_overtake_trial",
                "s4_closed_bag_preservation",
                "s4_d_failed_ray_chunks",
                "ray-source-chunks",
                "d35_fixed_start5_npc30_pass20",
                ".db3",
                ".mcap",
            )
            relevant = (
                not argv
                or bool(matching_argv)
                or any(marker in lowered_argv for marker in recorder_or_analyzer_markers)
            )
            denial = {
                "pid": pid,
                "uid": uid,
                "components": sorted(set(denied_components)),
                "argv": argv,
                "relevant_recorder_analyzer_or_unknown": relevant,
            }
            if uid is None or uid == own_uid:
                found["same_uid_or_unknown_inspection_denials"].append(denial)
            else:
                found["other_uid_inspection_denials"].append(denial)
            if relevant:
                found["relevant_inspection_denials"].append(denial)
        else:
            inspected_pids.add(pid)

    try:
        lock_lines = Path("/proc/locks").read_text(encoding="utf-8").splitlines()
    except (FileNotFoundError, PermissionError):
        lock_lines = []
    for line in lock_lines:
        fields = line.split()
        if len(fields) < 6:
            continue
        parts = fields[5].split(":")
        if len(parts) != 3:
            continue
        try:
            major, minor, inode = (int(parts[0], 16), int(parts[1], 16), int(parts[2]))
        except ValueError:
            continue
        for device, target_inode in inode_keys:
            if os.major(device) == major and os.minor(device) == minor and target_inode == inode:
                found["kernel_locks"].append({"line": line})
                break
    return {
        "references": found,
        "coverage": {
            "current_uid": own_uid,
            "observed_pid_count": len(observed_pids),
            "fully_inspected_pid_count": len(inspected_pids),
            "same_uid_or_unknown_denied_pid_count": len(found["same_uid_or_unknown_inspection_denials"]),
            "other_uid_denied_pid_count": len(found["other_uid_inspection_denials"]),
            "relevant_denied_pid_count": len(found["relevant_inspection_denials"]),
            "zombie_pid_count": len(found["zombies_without_file_descriptors"]),
            "claim_scope": "all visible non-zombie process argv/maps, all accessible FDs, and global kernel locks; zombies are recorded separately because they have no live file descriptor table; inaccessible FD directories are explicitly reported and are not represented as inspected; any denied recorder/analyzer, exact-trial reference, or unknown non-zombie argv is fail-closed",
        },
    }


def assert_no_references(targets: list[dict[str, Any]], phase: str) -> dict[str, Any]:
    inspection = proc_references(targets)
    references = inspection["references"]
    blocking_keys = (
        "open_fds",
        "memory_maps",
        "argv_references",
        "kernel_locks",
        "relevant_inspection_denials",
    )
    blocking = {key: references[key] for key in blocking_keys if references[key]}
    if blocking:
        fail(f"{phase}: active reference or incomplete same-UID inspection found: {blocking}")
    return {
        "phase": phase,
        "checked_utc_ns": time.time_ns(),
        "observed_open_fd_count_in_accessible_fd_directories": 0,
        "memory_map_count": 0,
        "argv_reference_count": 0,
        "kernel_lock_count": 0,
        "coverage": inspection["coverage"],
        "same_uid_or_unknown_inspection_denials": references["same_uid_or_unknown_inspection_denials"],
        "other_uid_inspection_denials": references["other_uid_inspection_denials"],
        "zombies_without_file_descriptors": references["zombies_without_file_descriptors"],
    }


def validate_preserved_evidence() -> dict[str, Any]:
    preserved = {
        SUMMARY: EXPECTED["summary_sha256"],
        RESTORE_RECEIPT: EXPECTED["restore_receipt_sha256"],
        STOP_RECEIPT: EXPECTED["stop_receipt_sha256"],
        BAG_RECEIPT: EXPECTED["bag_receipt_sha256"],
        RAY_RECEIPT: EXPECTED["ray_receipt_sha256"],
        METADATA: EXPECTED["metadata_sha256"],
        RAY_MANIFEST: EXPECTED["ray_manifest_sha256"],
        ROSBAG_LOG: EXPECTED["rosbag_log_sha256"],
        RAY_LOG: EXPECTED["ray_log_sha256"],
    }
    actual = {}
    for path, expected_sha256 in preserved.items():
        if not path.is_file():
            fail(f"required preserved evidence missing: {path}")
        digest = sha256_file(path)
        if digest != expected_sha256:
            fail(f"preserved evidence changed: {path}: {digest} != {expected_sha256}")
        actual[relative(path)] = digest

    summary = load_json(SUMMARY)
    if summary.get("rosbag_exit_code") != 0 or summary.get("ray_source_archive_exit_code") != 0:
        fail("D35 record/archive process did not close successfully")
    if summary.get("rosbag_metadata_present") is not True:
        fail("D35 rosbag metadata was not recorded")
    restore = load_json(RESTORE_RECEIPT)
    if restore.get("restored") is not True or restore.get("success") is not True:
        fail("D35 restoration is not independently confirmed")
    stop = load_json(STOP_RECEIPT)
    if stop.get("stop_confirmed") is not True:
        fail("D35 safe stop is not confirmed")
    if "Recording stopped" not in ROSBAG_LOG.read_text(encoding="utf-8", errors="replace"):
        fail("D35 rosbag log lacks the closed-recording marker")
    if RAY_LOG.read_text(encoding="utf-8", errors="replace").strip() != "Archived immutable ray sources: 1340":
        fail("D35 ray archive log is not the expected successful close marker")
    return {
        "preserved_sha256": actual,
        "summary_rosbag_exit_code": summary["rosbag_exit_code"],
        "summary_ray_source_archive_exit_code": summary["ray_source_archive_exit_code"],
        "summary_rosbag_metadata_present": summary["rosbag_metadata_present"],
        "restored": restore["restored"],
        "restoration_success": restore["success"],
        "stop_confirmed": stop["stop_confirmed"],
        "rosbag_closed_marker": True,
        "ray_archive_closed_marker": True,
    }


def validate_targets() -> list[dict[str, Any]]:
    bag_receipt = load_json(BAG_RECEIPT)
    if bag_receipt.get("complete") is not True or len(bag_receipt.get("files", [])) != 1:
        fail("bag preservation receipt is incomplete")
    bag_item = bag_receipt["files"][0]
    expected_bag_fields = {
        "original": "bag/bag_0.db3",
        "original_sha256": EXPECTED["bag_original_sha256"],
        "original_bytes": EXPECTED["bag_original_bytes"],
        "archive": "bag/bag_0.db3.zst",
        "archive_sha256": EXPECTED["bag_archive_sha256"],
        "archive_bytes": EXPECTED["bag_archive_bytes"],
        "codec": "zstd",
        "full_round_trip_verified": True,
    }
    for key, expected in expected_bag_fields.items():
        if bag_item.get(key) != expected:
            fail(f"bag receipt {key} mismatch: {bag_item.get(key)!r} != {expected!r}")
    if (TRIAL / bag_item["original"]).exists():
        fail("uncompressed D35 bag unexpectedly exists; scope changed")
    bag_record = stat_record(BAG, EXPECTED["bag_archive_sha256"])
    if bag_record["bytes"] != EXPECTED["bag_archive_bytes"]:
        fail("bag archive byte count changed")

    ray_receipt = load_json(RAY_RECEIPT)
    if ray_receipt.get("complete") is not True:
        fail("ray preservation receipt is incomplete")
    if ray_receipt.get("summary_sha256") != EXPECTED["summary_sha256"]:
        fail("ray receipt summary binding changed")
    if ray_receipt.get("manifest_sha256") != EXPECTED["ray_manifest_sha256"]:
        fail("ray receipt manifest binding changed")
    expected_files = ray_receipt.get("expected_files")
    archived_files = ray_receipt.get("files")
    if not isinstance(expected_files, dict) or not isinstance(archived_files, dict):
        fail("ray receipt file maps are absent")
    if set(expected_files) != set(archived_files) or len(archived_files) != EXPECTED["ray_count"]:
        fail("ray receipt member set/count mismatch")

    actual_glob = sorted(RAY_DIR.glob("*.zst"))
    receipt_paths: dict[Path, dict[str, Any]] = {}
    for original_name, archive in archived_files.items():
        expected_original = expected_files[original_name]
        if archive.get("original_sha256") != expected_original.get("sha256"):
            fail(f"ray original SHA binding mismatch: {original_name}")
        if archive.get("original_bytes") != expected_original.get("bytes"):
            fail(f"ray original size binding mismatch: {original_name}")
        if archive.get("full_round_trip_verified") is not True:
            fail(f"ray member lacks round-trip verification: {original_name}")
        archive_relative = archive.get("archive")
        if not isinstance(archive_relative, str):
            fail(f"ray archive path absent: {original_name}")
        archive_path = (TRIAL / archive_relative).resolve()
        if archive_path.parent != RAY_DIR or archive_path.suffix != ".zst":
            fail(f"ray archive escapes exact approved directory: {archive_path}")
        if archive_path in receipt_paths:
            fail(f"duplicate ray archive path: {archive_path}")
        receipt_paths[archive_path] = archive
    if set(actual_glob) != set(receipt_paths):
        fail("actual ray archives differ from the exact receipt set")

    records = [bag_record]
    for path in actual_glob:
        archive = receipt_paths[path]
        record = stat_record(path, str(archive.get("archive_sha256")))
        if record["bytes"] != archive.get("archive_bytes"):
            fail(f"ray archive byte count mismatch: {path}")
        records.append(record)
    if len(records) != EXPECTED["total_count"]:
        fail("exact target count changed")
    if sum(item["bytes"] for item in records) != EXPECTED["total_archive_bytes"]:
        fail("exact target logical bytes changed")
    if sum(item["allocated_bytes"] for item in records) != EXPECTED["total_allocated_bytes"]:
        fail("exact target allocated bytes changed")
    return records


def same_stat(path: Path, record: dict[str, Any]) -> bool:
    try:
        stat = path.stat(follow_symlinks=False)
    except FileNotFoundError:
        return False
    return all(
        (
            stat.st_dev == record["device"],
            stat.st_ino == record["inode"],
            stat.st_size == record["bytes"],
            stat.st_blocks * 512 == record["allocated_bytes"],
            stat.st_mode == record["mode"],
            stat.st_nlink == record["nlink"] == 1,
            stat.st_mtime_ns == record["mtime_ns"],
            stat.st_ctime_ns == record["ctime_ns"],
        )
    )


def append_journal(stream: Any, value: dict[str, Any], *, sync: bool = False) -> None:
    stream.write(json.dumps(value, ensure_ascii=False, sort_keys=True) + "\n")
    stream.flush()
    if sync:
        os.fsync(stream.fileno())


def main() -> int:
    arguments = sys.argv[1:]
    if arguments not in ([], ["--validate-only"]):
        fail("usage: s4_d35_retire_completed_raw.py [--validate-only]")
    validate_only = arguments == ["--validate-only"]
    if WORKSPACE != Path("/workspace") or DATA_ROOT.parent != WORKSPACE / "local_data":
        fail("workspace/data root invariant failed")
    if TRIAL.parent != DATA_ROOT or RAY_DIR.parent != TRIAL or BAG.parent.parent != TRIAL:
        fail("exact D35 scope invariant failed")
    for output in (PREFLIGHT, JOURNAL, RECEIPT, PIN):
        if output.exists():
            fail(f"one-shot output already exists; refusing to overwrite: {output}")

    started_ns = time.time_ns()
    free_before = disk_free()
    evidence = validate_preserved_evidence()
    targets = validate_targets()
    first_reference_check = assert_no_references(targets, "after_full_hash_validation")
    if validate_only:
        print(
            json.dumps(
                {
                    "status": "VALIDATED_NO_UNLINK_PERFORMED",
                    "target_count": len(targets),
                    "target_logical_bytes": sum(item["bytes"] for item in targets),
                    "target_allocated_bytes": sum(item["allocated_bytes"] for item in targets),
                    "filesystem_free_bytes": free_before,
                    "active_reference_check": first_reference_check,
                    "preserved_evidence_sha256": evidence["preserved_sha256"],
                },
                ensure_ascii=False,
                indent=2,
                sort_keys=True,
            )
        )
        return 0
    preflight = {
        "schema": "s4-d35-completed-raw-retirement-preflight-v1",
        "status": "VALIDATED_BEFORE_UNLINK",
        "started_utc_ns": started_ns,
        "validated_utc_ns": time.time_ns(),
        "workspace": str(WORKSPACE),
        "approved_scope": str(TRIAL),
        "policy": "completed D35 bag/ray compressed raw only; preserve all reports, metadata, manifests, samples, source, maps, code, config, and Git history",
        "evidence": evidence,
        "active_reference_check": first_reference_check,
        "target_count": len(targets),
        "target_logical_bytes": sum(item["bytes"] for item in targets),
        "target_allocated_bytes": sum(item["allocated_bytes"] for item in targets),
        "filesystem_free_bytes_before": free_before,
        "targets": targets,
    }
    atomic_json(PREFLIGHT, preflight)

    second_reference_check = assert_no_references(targets, "immediately_before_unlink")
    with JOURNAL.open("x", encoding="utf-8") as journal:
        append_journal(
            journal,
            {
                "event": "BEGIN_EXACT_UNLINK",
                "utc_ns": time.time_ns(),
                "preflight": relative(PREFLIGHT),
                "preflight_sha256": sha256_file(PREFLIGHT),
                "active_reference_check": second_reference_check,
            },
            sync=True,
        )
        for index, record in enumerate(targets, start=1):
            path = WORKSPACE / record["path"]
            if not same_stat(path, record):
                fail(f"target changed after validation: {path}")
            fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                opened = os.fstat(fd)
                if opened.st_dev != record["device"] or opened.st_ino != record["inode"]:
                    fail(f"target identity changed while opening: {path}")
                os.unlink(path)
            finally:
                os.close(fd)
            append_journal(
                journal,
                {
                    "event": "UNLINKED",
                    "utc_ns": time.time_ns(),
                    "index": index,
                    "path": record["path"],
                    "sha256": record["sha256"],
                    "bytes": record["bytes"],
                    "allocated_bytes": record["allocated_bytes"],
                    "device": record["device"],
                    "inode": record["inode"],
                },
                sync=(index % 64 == 0 or index == len(targets)),
            )
        append_journal(
            journal,
            {"event": "END_EXACT_UNLINK", "utc_ns": time.time_ns(), "unlinked_count": len(targets)},
            sync=True,
        )

    for directory in (BAG.parent, RAY_DIR):
        directory_fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
    if BAG.exists() or list(RAY_DIR.glob("*.zst")):
        fail("one or more exact targets remain after unlink")

    for path, expected_sha256 in (
        (SUMMARY, EXPECTED["summary_sha256"]),
        (RESTORE_RECEIPT, EXPECTED["restore_receipt_sha256"]),
        (STOP_RECEIPT, EXPECTED["stop_receipt_sha256"]),
        (BAG_RECEIPT, EXPECTED["bag_receipt_sha256"]),
        (RAY_RECEIPT, EXPECTED["ray_receipt_sha256"]),
        (METADATA, EXPECTED["metadata_sha256"]),
        (RAY_MANIFEST, EXPECTED["ray_manifest_sha256"]),
        (ROSBAG_LOG, EXPECTED["rosbag_log_sha256"]),
        (RAY_LOG, EXPECTED["ray_log_sha256"]),
    ):
        if sha256_file(path) != expected_sha256:
            fail(f"preserved evidence changed after unlink: {path}")

    free_after_unlink = disk_free()
    completed_ns = time.time_ns()
    receipt = {
        "schema": "s4-d35-completed-raw-retirement-receipt-v1",
        "status": "RAW_DATA_RETIRED",
        "started_utc_ns": started_ns,
        "completed_utc_ns": completed_ns,
        "preflight": relative(PREFLIGHT),
        "preflight_sha256": sha256_file(PREFLIGHT),
        "journal": relative(JOURNAL),
        "journal_sha256": sha256_file(JOURNAL),
        "approved_scope": str(TRIAL),
        "deleted_count": len(targets),
        "deleted_logical_bytes": sum(item["bytes"] for item in targets),
        "deleted_allocated_bytes": sum(item["allocated_bytes"] for item in targets),
        "filesystem_free_bytes_before": free_before,
        "filesystem_free_bytes_after_unlink_before_receipt": free_after_unlink,
        "filesystem_observed_free_delta_bytes": free_after_unlink - free_before,
        "bag_archive_absent": not BAG.exists(),
        "ray_archive_count_after": len(list(RAY_DIR.glob("*.zst"))),
        "preserved_evidence_sha256": evidence["preserved_sha256"],
        "deleted_targets": [item["path"] for item in targets],
        "notes": [
            "Only the user-approved completed D35 compressed bag and ray/CDR archive representations were unlinked.",
            "The original analysis results, samples, metadata, manifests, restoration/stop evidence, source snapshots, maps, code, configs, and Git history remain.",
            "Observed filesystem free delta may differ from target allocated bytes if another live process writes concurrently; per-file allocated bytes are the exact retirement accounting.",
        ],
    }
    atomic_json(RECEIPT, receipt)
    pin = {
        "schema": "s4-d35-completed-raw-retirement-pin-v1",
        "receipt": relative(RECEIPT),
        "receipt_sha256": sha256_file(RECEIPT),
        "preflight_sha256": sha256_file(PREFLIGHT),
        "journal_sha256": sha256_file(JOURNAL),
        "status": "RAW_DATA_RETIRED",
        "completed_utc_ns": completed_ns,
    }
    atomic_json(PIN, pin)
    print(json.dumps(pin, ensure_ascii=False, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as exc:
        print(f"FAIL_CLOSED: {type(exc).__name__}: {exc}", file=sys.stderr)
        raise

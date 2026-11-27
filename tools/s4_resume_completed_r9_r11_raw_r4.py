#!/usr/bin/env python3
"""Fail-closed recovery for the interrupted, approved R4 raw-data retirement.

The original retirement process wrote each journal row before checking and
unlinking the path.  It stopped after deleting the first name of a planned
two-name hardlink: the remaining name correctly changed from nlink=2 to
nlink=1, but the original per-row check expected the immutable plan value.

``prepare`` is read-only except for writing a new recovery plan.  ``apply``
requires that plan and resumes only the exact paths that remain.  It accounts
for link-count changes caused by already removed names while continuing to
pin content, size, allocation, device, inode, mode, and mtime.  No process
signals are sent by either action.
"""
from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import shutil
import stat
import time


WORKSPACE = Path("/workspace")
RETIREMENT_ROOT = WORKSPACE / "local_data/experiment_retirement_20261123"
ORIGINAL_TOOL = WORKSPACE / "tools/s4_retire_completed_r9_r11_raw.py"
ORIGINAL_TOOL_SHA256 = (
    "fad5fe0d785ed504567a8310b33ffb744bc8607e8520b6c87520cf950f686d1a"
)
ORIGINAL_PLAN = (
    RETIREMENT_ROOT / "completed-r9-r11-case1-150-raw-delete-plan-r4.json"
)
ORIGINAL_PLAN_SHA256 = (
    "fa0761ecf96656b3c4fd8132b4ce0cedf3783732183702ef27a2cbfb32697c5b"
)
INCOMPLETE_JOURNAL = (
    RETIREMENT_ROOT
    / "completed-r9-r11-case1-150-raw-delete-receipt-r4.deleted.jsonl"
)
INCOMPLETE_JOURNAL_SHA256 = (
    "4ba9eb32972bee4c3e1f755bd59b5535d77365b2de071854a16101b9fe903ec2"
)
FINAL_RECEIPT = (
    RETIREMENT_ROOT / "completed-r9-r11-case1-150-raw-delete-receipt-r4.json"
)
RECOVERY_JOURNAL = (
    RETIREMENT_ROOT
    / "completed-r9-r11-case1-150-raw-delete-recovery-r4.deleted.jsonl"
)
EXPECTED_PLAN_FILES = 25_037
EXPECTED_INCOMPLETE_JOURNAL_ROWS = 17_779
EXPECTED_CONFIRMED_DELETED = 17_778
EXPECTED_REMAINING = 7_259
EXPECTED_UNIQUE_ALLOCATED_BYTES = 33_503_522_816
EXPECTED_LOGICAL_BYTES = 34_177_936_942
EXPECTED_SCOPE = "COMPLETED_D100_R9_R11_AND_R7B_CASE1_150_RAW_ONLY_20261124"
EXPECTED_FAILURE_SUFFIX = (
    "/d100_exact_wire_20261122_r11/random_route_2026112206_02/samples.jsonl"
)
EXPECTED_PARTNER_SUFFIX = (
    "/d100_exact_wire_20261122_r11/random_route_2026112206_02/"
    "samples-finalized.jsonl"
)
FULL_TRIAL_SEGMENT = "case1_actor_truth_full_duration_trial_r7b"
MARKER_NAME = "COMPLETED_RAW_DATA_RETIRED_R9_R11_CASE1_150_20261124.json"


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


def load_jsonl(path: Path) -> list[dict]:
    rows = []
    with path.open(encoding="utf-8") as stream:
        for line_number, line in enumerate(stream, 1):
            value = json.loads(line)
            assert isinstance(value, dict), (path, line_number)
            rows.append(value)
    return rows


def fsync_directory(path: Path) -> None:
    descriptor = os.open(path, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def write_new(path: Path, value: object) -> None:
    assert path.parent.resolve() == RETIREMENT_ROOT
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    fsync_directory(path.parent)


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


def identity(row: dict) -> tuple[int, int]:
    return row["device"], row["inode"]


def verify_row(row: dict, expected_nlink: int) -> dict:
    current = proof(Path(row["path"]))
    for key in (
        "sha256", "bytes", "allocated_bytes", "device", "inode", "mode",
        "mtime_ns",
    ):
        assert current[key] == row[key], (row["path"], key)
    assert current["nlink"] == expected_nlink, (
        row["path"], "nlink", expected_nlink, current["nlink"]
    )
    return current


def verify_not_open(rows: list[dict], trial_paths: list[str]) -> None:
    identities = {identity(row) for row in rows}
    prefixes = tuple(path + "/" for path in trial_paths)
    encoded = tuple(path.encode() for path in trial_paths)
    current_pid = str(os.getpid())
    for process in Path("/proc").glob("[0-9]*"):
        try:
            if process.name != current_pid:
                cmdline = (process / "cmdline").read_bytes().replace(b"\0", b" ")
                assert not any(value in cmdline for value in encoded), (
                    f"running command references selected trial: {process.name}"
                )
                try:
                    environ = (process / "environ").read_bytes().replace(b"\0", b" ")
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    environ = b""
                assert not any(value in environ for value in encoded), (
                    f"running environment references selected trial: {process.name}"
                )
            for descriptor in (process / "fd").iterdir():
                try:
                    target = os.readlink(descriptor)
                    info = descriptor.stat()
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
                assert not target.startswith(prefixes), (
                    f"open selected trial file: {process.name}:{target}"
                )
                assert (info.st_dev, info.st_ino) not in identities, (
                    f"open selected inode: {process.name}:{target}"
                )
            try:
                mappings = (process / "maps").read_text(errors="replace").splitlines()
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                mappings = []
            assert not any(any(prefix in line for prefix in prefixes) for line in mappings), (
                f"mapped selected trial file: {process.name}"
            )
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue


def unique_allocated(rows: list[dict]) -> int:
    seen: set[tuple[int, int]] = set()
    total = 0
    for row in rows:
        key = identity(row)
        if key not in seen:
            seen.add(key)
            total += row["allocated_bytes"]
    return total


def audit_state() -> tuple[dict, list[dict]]:
    assert sha256(ORIGINAL_TOOL) == ORIGINAL_TOOL_SHA256
    assert sha256(ORIGINAL_PLAN) == ORIGINAL_PLAN_SHA256
    assert sha256(INCOMPLETE_JOURNAL) == INCOMPLETE_JOURNAL_SHA256
    assert not FINAL_RECEIPT.exists() and not RECOVERY_JOURNAL.exists()

    plan = load_dict(ORIGINAL_PLAN)
    files = plan["files"]
    retained = plan["retained"]
    trials = plan["targets"]
    assert plan["scope"] == EXPECTED_SCOPE
    assert len(files) == EXPECTED_PLAN_FILES
    assert plan["logical_bytes"] == EXPECTED_LOGICAL_BYTES
    assert plan["allocated_bytes_unique_inodes"] == EXPECTED_UNIQUE_ALLOCATED_BYTES
    assert plan["unresolved_current_case1_full_untouched"] is True
    assert all(FULL_TRIAL_SEGMENT not in row["path"] for row in files)
    assert all(not (Path(path) / MARKER_NAME).exists() for path in trials)

    journal = load_jsonl(INCOMPLETE_JOURNAL)
    assert len(journal) == EXPECTED_INCOMPLETE_JOURNAL_ROWS
    assert journal == files[:EXPECTED_INCOMPLETE_JOURNAL_ROWS]
    assert journal[-1]["path"].endswith(EXPECTED_FAILURE_SUFFIX)

    deleted_rows = journal[:-1]
    for row in deleted_rows:
        assert not Path(row["path"]).exists(), row["path"]

    failure_row = journal[-1]
    partner_rows = [
        row for row in deleted_rows
        if identity(row) == identity(failure_row)
    ]
    assert len(partner_rows) == 1
    partner = partner_rows[0]
    assert partner["path"].endswith(EXPECTED_PARTNER_SUFFIX)
    assert partner["nlink"] == failure_row["nlink"] == 2
    assert not Path(partner["path"]).exists()

    deleted_by_inode = Counter(identity(row) for row in deleted_rows)
    remaining = files[len(deleted_rows):]
    assert len(deleted_rows) == EXPECTED_CONFIRMED_DELETED
    assert len(remaining) == EXPECTED_REMAINING
    remaining_rows = []
    planned_recovery_deletions_by_inode: Counter[tuple[int, int]] = Counter()
    for index, row in enumerate(remaining, len(deleted_rows)):
        key = identity(row)
        expected_current_nlink = row["nlink"] - deleted_by_inode[key]
        expected_nlink_at_unlink = (
            expected_current_nlink - planned_recovery_deletions_by_inode[key]
        )
        assert expected_current_nlink >= 1 and expected_nlink_at_unlink >= 1
        verify_row(row, expected_current_nlink)
        remaining_rows.append({
            "original_plan_index": index,
            "expected_current_nlink": expected_current_nlink,
            "expected_nlink_at_unlink": expected_nlink_at_unlink,
            "prior_recovery_names_for_inode": (
                planned_recovery_deletions_by_inode[key]
            ),
            "row": row,
        })
        planned_recovery_deletions_by_inode[key] += 1
    assert remaining_rows[0]["row"] == failure_row
    assert remaining_rows[0]["expected_current_nlink"] == 1
    assert remaining_rows[0]["expected_nlink_at_unlink"] == 1

    for row in retained:
        expected_nlink = row["nlink"] - deleted_by_inode[identity(row)]
        assert expected_nlink >= 1
        verify_row(row, expected_nlink)

    verify_not_open(remaining, trials)
    remaining_unique_allocated = unique_allocated(remaining)
    deleted_unique_allocated = EXPECTED_UNIQUE_ALLOCATED_BYTES - remaining_unique_allocated
    assert deleted_unique_allocated >= 0

    full_sentinels = [row for row in retained if FULL_TRIAL_SEGMENT in row["path"]]
    assert len(full_sentinels) >= 3
    assert any(row["path"].endswith("/summary.json") for row in full_sentinels)
    assert any(row["path"].endswith("/bag/metadata.yaml") for row in full_sentinels)
    assert any(
        row["path"].endswith("/ray-source-archive/manifest.json")
        for row in full_sentinels
    )

    summary = {
        "scope": "R4_INTERRUPTED_HARDLINK_RECOVERY_PLAN",
        "original_scope": EXPECTED_SCOPE,
        "original_tool": str(ORIGINAL_TOOL),
        "original_tool_sha256": ORIGINAL_TOOL_SHA256,
        "original_plan": str(ORIGINAL_PLAN),
        "original_plan_sha256": ORIGINAL_PLAN_SHA256,
        "incomplete_journal": str(INCOMPLETE_JOURNAL),
        "incomplete_journal_sha256": INCOMPLETE_JOURNAL_SHA256,
        "failure_reason": "planned hardlink nlink changed from 2 to 1 after its first name was removed",
        "recovery_schedule_version": 2,
        "journal_rows": len(journal),
        "confirmed_deleted_files": len(deleted_rows),
        "journal_last_row_not_deleted": True,
        "remaining_files": len(remaining),
        "failure_path": failure_row["path"],
        "failure_inode": failure_row["inode"],
        "failure_planned_nlink": failure_row["nlink"],
        "failure_current_nlink": 1,
        "hardlink_partner_path": partner["path"],
        "hardlink_partner_confirmed_deleted": True,
        "remaining_logical_bytes": sum(row["bytes"] for row in remaining),
        "remaining_unique_allocated_bytes": remaining_unique_allocated,
        "confirmed_deleted_unique_allocated_bytes": deleted_unique_allocated,
        "retained_files_reverified": len(retained),
        "unresolved_full_selected_hits": 0,
        "unresolved_full_sentinels_reverified": len(full_sentinels),
        "open_fd_mmap_argv_environment_clear": True,
        "process_signals_sent": False,
        "recovery_journal": str(RECOVERY_JOURNAL),
        "final_receipt": str(FINAL_RECEIPT),
        "prepared_ns": time.time_ns(),
    }
    return summary, remaining_rows


def prepare(output: Path) -> dict:
    assert output.parent.resolve() == RETIREMENT_ROOT and not output.exists()
    summary, remaining_rows = audit_state()
    value = {**summary, "remaining": remaining_rows}
    write_new(output, value)
    return {
        **summary,
        "recovery_plan": str(output),
        "recovery_plan_sha256": sha256(output),
    }


def apply(recovery_plan_path: Path) -> dict:
    assert recovery_plan_path.parent.resolve() == RETIREMENT_ROOT
    recovery = load_dict(recovery_plan_path)
    assert recovery["scope"] == "R4_INTERRUPTED_HARDLINK_RECOVERY_PLAN"
    assert recovery["original_plan_sha256"] == ORIGINAL_PLAN_SHA256
    assert recovery["incomplete_journal_sha256"] == INCOMPLETE_JOURNAL_SHA256
    assert recovery["confirmed_deleted_files"] == EXPECTED_CONFIRMED_DELETED
    assert recovery["remaining_files"] == EXPECTED_REMAINING
    assert recovery["recovery_schedule_version"] == 2
    summary, current_remaining = audit_state()
    assert recovery["remaining"] == current_remaining
    for key in (
        "recovery_schedule_version", "journal_rows", "confirmed_deleted_files",
        "journal_last_row_not_deleted",
        "remaining_files", "failure_path", "failure_inode",
        "failure_planned_nlink", "failure_current_nlink",
        "hardlink_partner_path", "hardlink_partner_confirmed_deleted",
        "remaining_logical_bytes", "remaining_unique_allocated_bytes",
        "confirmed_deleted_unique_allocated_bytes", "retained_files_reverified",
        "unresolved_full_selected_hits", "unresolved_full_sentinels_reverified",
        "open_fd_mmap_argv_environment_clear", "process_signals_sent",
    ):
        assert recovery[key] == summary[key], key

    plan = load_dict(ORIGINAL_PLAN)
    before = shutil.disk_usage(WORKSPACE)._asdict()
    recovery_deleted_by_inode: Counter[tuple[int, int]] = Counter()
    with RECOVERY_JOURNAL.open("x", encoding="utf-8") as stream:
        for item in current_remaining:
            row = item["row"]
            key = identity(row)
            expected_nlink_at_unlink = (
                item["expected_current_nlink"] - recovery_deleted_by_inode[key]
            )
            assert expected_nlink_at_unlink >= 1
            assert expected_nlink_at_unlink == item["expected_nlink_at_unlink"]
            assert (
                recovery_deleted_by_inode[key]
                == item["prior_recovery_names_for_inode"]
            )
            journal_item = {
                **item,
                "expected_nlink_at_unlink": expected_nlink_at_unlink,
                "prior_recovery_names_unlinked_for_inode": (
                    recovery_deleted_by_inode[key]
                ),
            }
            stream.write(json.dumps(journal_item, ensure_ascii=False) + "\n")
            stream.flush()
            os.fsync(stream.fileno())
            verify_not_open([row], plan["targets"])
            verify_row(row, expected_nlink_at_unlink)
            Path(row["path"]).unlink()
            recovery_deleted_by_inode[key] += 1
        stream.flush()
        os.fsync(stream.fileno())
    fsync_directory(RECOVERY_JOURNAL.parent)

    assert all(not Path(row["path"]).exists() for row in plan["files"])
    all_selected_by_inode = Counter(identity(row) for row in plan["files"])
    for row in plan["retained"]:
        expected_nlink = row["nlink"] - all_selected_by_inode[identity(row)]
        assert expected_nlink >= 1
        verify_row(row, expected_nlink)

    marker_rows = []
    for trial in plan["targets"]:
        marker_path = Path(trial) / MARKER_NAME
        value = {
            "scope": EXPECTED_SCOPE,
            "trial": trial,
            "original_plan": str(ORIGINAL_PLAN),
            "original_plan_sha256": ORIGINAL_PLAN_SHA256,
            "incomplete_journal": str(INCOMPLETE_JOURNAL),
            "recovery_plan": str(recovery_plan_path),
            "recovery_plan_sha256": sha256(recovery_plan_path),
            "recovery_journal": str(RECOVERY_JOURNAL),
            "raw_data_available": False,
            "raw_data_recoverable_from_project": False,
            "metadata_manifests_and_audit_json_retained": True,
            "completed_via_hardlink_safe_recovery": True,
            "completed_ns": time.time_ns(),
        }
        with marker_path.open("x", encoding="utf-8") as stream:
            json.dump(value, stream, ensure_ascii=False, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        fsync_directory(marker_path.parent)
        marker_rows.append(proof(marker_path))

    after = shutil.disk_usage(WORKSPACE)._asdict()
    result = {
        "scope": EXPECTED_SCOPE,
        "receipt_scope": "R4_COMPLETED_VIA_FAIL_CLOSED_HARDLINK_RECOVERY",
        "original_tool_sha256": ORIGINAL_TOOL_SHA256,
        "original_plan": str(ORIGINAL_PLAN),
        "original_plan_sha256": ORIGINAL_PLAN_SHA256,
        "incomplete_journal": str(INCOMPLETE_JOURNAL),
        "incomplete_journal_sha256": INCOMPLETE_JOURNAL_SHA256,
        "recovery_plan": str(recovery_plan_path),
        "recovery_plan_sha256": sha256(recovery_plan_path),
        "recovery_journal": str(RECOVERY_JOURNAL),
        "recovery_journal_sha256": sha256(RECOVERY_JOURNAL),
        "confirmed_pre_recovery_deleted_files": EXPECTED_CONFIRMED_DELETED,
        "recovery_deleted_files": EXPECTED_REMAINING,
        "deleted_files": EXPECTED_PLAN_FILES,
        "deleted_counts": plan["selected_counts"],
        "logical_bytes_removed": EXPECTED_LOGICAL_BYTES,
        "allocated_bytes_unique_inodes": EXPECTED_UNIQUE_ALLOCATED_BYTES,
        "recovery_expected_unique_allocated_bytes": recovery[
            "remaining_unique_allocated_bytes"
        ],
        "recovery_before_disk": before,
        "recovery_after_disk": after,
        "observed_recovery_free_bytes_increase": after["free"] - before["free"],
        "raw_data_retired_markers": marker_rows,
        "all_retained_reverified": True,
        "unresolved_current_case1_full_untouched": True,
        "unresolved_full_selected_hits": 0,
        "prior_case1_150_only_exact_approved_raw_selected": True,
        "prior_case1_150_samples_stream_retained": True,
        "completed_via_hardlink_safe_recovery": True,
        "morai_or_process_signals_sent": False,
        "completed_ns": time.time_ns(),
    }
    write_new(FINAL_RECEIPT, result)
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("prepare", "apply"))
    parser.add_argument("--recovery-plan", required=True, type=Path)
    args = parser.parse_args()
    if args.action == "prepare":
        result = prepare(args.recovery_plan)
    else:
        result = apply(args.recovery_plan)
    print(json.dumps({
        key: value for key, value in result.items()
        if key != "remaining"
    }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()

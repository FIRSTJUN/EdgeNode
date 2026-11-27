#!/usr/bin/env python3
"""Retire only completed D65 scratch archives and the closed D94 bag.

The deletion set is deliberately immutable:

* 104 directly contained ``*.tar.gz`` files in the D65 closed-scratch root;
* exactly one D94 ``bag_0.db3`` file.

Every JSON manifest, result, report, source/configuration asset, map, model,
current D100 raw source and directory is retained.  ``--dry-run`` performs the
same full-byte and open-file checks as ``--apply`` without writing or deleting.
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
import subprocess
import sys
import time


WORKSPACE = Path("/workspace")
DATA_ROOT = WORKSPACE / "local_data/s4_d_fixed_sensor_20261120"
D65_ROOT = DATA_ROOT / "d65-closed-scratch-archives-r1"
D94_ROOT = DATA_ROOT / "d94_native_fixed_start5_npc25_k5_pass20_r1"
D94_BAG = D94_ROOT / "bag/bag_0.db3"
RECEIPT = (
    WORKSPACE
    / "local_data/experiment_retirement_20261124/"
    "d65-d94-completed-data-retirement-r1.json"
)
PREPARED = RECEIPT.with_name("d65-d94-completed-data-retirement-r1.prepared.json")
DELETION_JOURNAL = RECEIPT.with_name(
    "d65-d94-completed-data-retirement-r1.deleted.jsonl"
)
AUTHORIZATION = (
    WORKSPACE
    / "local_data/experiment_retirement_20261123/user-authorization.json"
)
CURRENT_D100 = (
    DATA_ROOT
    / "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124"
)
PROTECTED_UNRESOLVED = (
    CURRENT_D100 / "control_recovery_actual_r2_20261124",
    CURRENT_D100 / "control_recovery_tracefree_r3b_20261124",
    CURRENT_D100 / "control_recovery_authoritative_raw_r4_20261124",
)

SCOPE = "COMPLETED_D65_SCRATCH_AND_D94_CLOSED_BAG_ONLY_20261124"
CONFIRMATION = SCOPE
MANIFEST_SCOPE = (
    "CLOSED_D_TRANSPORT_SCRATCH_FULL_BYTE_ROUND_TRIP_NO_TRIAL_EVIDENCE_CHANGED"
)
EXPECTED_D65_COUNT = 104
EXPECTED_D65_LOGICAL_BYTES = 4_359_045_444
EXPECTED_D65_ALLOCATED_BYTES = 4_359_364_608
EXPECTED_D65_SORTED_PATH_LIST_SHA256 = (
    "004054ae568f02c60125611fe92fac4e5a86c639e869f4576637698bf122163d"
)
EXPECTED_AUTHORIZATION_SHA256 = (
    "58f6f7d0c198a551c3c5206bbcb0b004811f1e99c7d58e995e17d2cc4d973d29"
)
EXPECTED_D94 = {
    "device": 66308,
    "inode": 27531463,
    "bytes": 3_149_201_408,
    "allocated_bytes": 3_149_201_408,
    "mtime_ns": 1_795_301_224_239_603_255,
    "mode": 0o644,
    "sha256": "aa48d2b9e8c6509640e60c58eb86fcd9e0e4c61a3f67d84792e8f4ba313a6b15",
    "messages": 44_306,
    "topics": 57,
}

# These retained hashes make a stale or modified failure analysis fail closed.
# The ray/CDR payload remains under D94; only the SQLite bag is selected.
EXPECTED_RETAINED_SHA256 = {
    D94_ROOT / "bag/metadata.yaml":
        "590b0549666c63ace6db11355ff6418f11ea17c19afca1f6f76ea255631a43f5",
    D94_ROOT / "summary.json":
        "b4a8e37518300f9c37d2dda2f3c0a689fdde19d2caefa1072791157a27c53dfd",
    D94_ROOT / "samples-finalized.jsonl":
        "8844e466b94785d83aa2aafd95f6ceeb462ccea828c4fd80fc4e3bf19b98935a",
    D94_ROOT / "final-mission-audit-d94-actual-failure-r1.json":
        "216158ed4af9b791c213e3c225f14ed491a1172bd8b2e0c26cccccf09dcf10a8",
    D94_ROOT / "dynamic-overtake-audit-d94-actual-failure-r1.json":
        "37712680c6593f2671021ab14465b36a86c0fb22e0f25069c9fed7718145104f",
    D94_ROOT / "raw-cdr-source-audit-d94-actual-failure-r1.json":
        "af5a4909a277db623eef3ece359d85f9dfd7bbd09a936650fd2cfc6e89660b6d",
    D94_ROOT / "original-imu-transport-audit-d94-actual-failure-r1.json":
        "d214a85ee1374b7f80f368df8f5e5ed57b0468a80e6cba5b0d23000cf1052436",
    D94_ROOT / "rear-ray-transport-audit-d94-actual-failure-r1.json":
        "b0fda632a9b4af9d493540163a4f6bcdcbc33d4685f1c69e79c2fca06be989ec",
    WORKSPACE / "docs/s4_d_transport_recovery_d94.md":
        "2e0df7f1baecd63de5523ca57d74d155a2a04310fa0a273d65c0362459ae7595",
    WORKSPACE / "docs/s4_d_new_account_d95.md":
        "0a3ca3fc9e70ee30672fa683bc52ab55b4a557e969b0c6f745605164743a158d",
    WORKSPACE / "docs/s4_d_ground_neighbors_d97.md":
        "e2f5b3a08508f50e2eaf980e7004c1f34003a06478692f1c6b9a83def917f38f",
    WORKSPACE / "docs/validation/s4_d_d94_checkpoint_evidence.json":
        "975695d025527a8a1765292e0094f2587a964f54648c5c23c2c0409f02b6a586",
}


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while block := stream.read(8 * 1024 * 1024):
            digest.update(block)
    return digest.hexdigest()


def load_object(path: Path) -> dict:
    value = json.loads(path.read_text(encoding="utf-8"))
    assert isinstance(value, dict), path
    return value


def immutable_file(path: Path) -> os.stat_result:
    assert path.is_absolute(), path
    assert path.is_file() and not path.is_symlink(), path
    assert path.resolve() == path, path
    info = path.stat()
    assert stat.S_ISREG(info.st_mode), path
    return info


def proof(path: Path, *, digest: str | None = None) -> dict:
    info = immutable_file(path)
    return {
        "path": str(path),
        "bytes": info.st_size,
        "allocated_bytes": info.st_blocks * 512,
        "sha256": digest if digest is not None else sha256(path),
        "device": info.st_dev,
        "inode": info.st_ino,
        "mtime_ns": info.st_mtime_ns,
        "mode": stat.S_IMODE(info.st_mode),
    }


def validate_authorization() -> dict:
    assert sha256(AUTHORIZATION) == EXPECTED_AUTHORIZATION_SHA256
    value = load_object(AUTHORIZATION)
    assert value["used_data_delete_allowed"] is True
    assert value["unresolved_unique_data_delete_allowed"] is False
    assert value["morai_termination_or_restart_authorized"] is False
    assert Path(value["project_root"]) == WORKSPACE
    assert Path(value["allowed_data_root"]) == DATA_ROOT
    return proof(AUTHORIZATION, digest=EXPECTED_AUTHORIZATION_SHA256)


def d65_archives() -> list[Path]:
    assert D65_ROOT.is_dir() and not D65_ROOT.is_symlink()
    assert D65_ROOT.resolve() == D65_ROOT
    archives = sorted(D65_ROOT.glob("*.tar.gz"), key=lambda path: str(path))
    manifests = sorted(D65_ROOT.glob("*.json"), key=lambda path: str(path))
    assert len(archives) == len(manifests) == EXPECTED_D65_COUNT
    assert all(path.parent == D65_ROOT for path in archives + manifests)
    assert all(immutable_file(path) for path in archives + manifests)
    assert {
        path.name[:-7] for path in archives
    } == {
        path.stem for path in manifests
    }
    listing = "".join(f"{path}\n" for path in archives).encode("utf-8")
    assert hashlib.sha256(listing).hexdigest() == EXPECTED_D65_SORTED_PATH_LIST_SHA256
    assert sum(path.stat().st_size for path in archives) == EXPECTED_D65_LOGICAL_BYTES
    assert sum(path.stat().st_blocks * 512 for path in archives) == EXPECTED_D65_ALLOCATED_BYTES
    return archives


def validate_d65() -> tuple[list[dict], list[dict]]:
    archives = d65_archives()
    selected = []
    retained = []
    for archive in archives:
        manifest = D65_ROOT / f"{archive.name[:-7]}.json"
        value = load_object(manifest)
        assert value["scope"] == MANIFEST_SCOPE
        assert value["full_round_trip_verified"] is True
        assert value["scratch_released"] is True
        assert Path(value["archive"]) == archive
        assert value["archive_bytes"] == archive.stat().st_size
        assert isinstance(value.get("files"), dict) and value["files"]
        original = Path(value["original_directory"])
        assert original.is_absolute() and original.is_relative_to(Path("/tmp"))
        assert not original.exists(), original
        digest = sha256(archive)
        assert digest == value["archive_sha256"]
        selected.append(proof(archive, digest=digest))
        retained.append(proof(manifest))
    return selected, retained


def validate_d94_sqlite() -> dict:
    row = proof(D94_BAG)
    for key in ("device", "inode", "bytes", "allocated_bytes", "mtime_ns", "mode"):
        assert row[key] == EXPECTED_D94[key], (key, row[key], EXPECTED_D94[key])
    assert row["sha256"] == EXPECTED_D94["sha256"]
    uri = f"file:{D94_BAG}?mode=ro&immutable=1"
    connection = sqlite3.connect(uri, uri=True)
    try:
        assert connection.execute("pragma quick_check").fetchone() == ("ok",)
        assert connection.execute("select count(*) from messages").fetchone()[0] == EXPECTED_D94["messages"]
        assert connection.execute("select count(*) from topics").fetchone()[0] == EXPECTED_D94["topics"]
    finally:
        connection.close()
    return row


def validate_d94_closed_and_retained() -> list[dict]:
    summary = load_object(D94_ROOT / "summary.json")
    assert summary["error"] == "D trial reached an emergency stop"
    assert summary["phases"] == ["NORMAL"]
    assert summary["stop_confirmed"] is True
    assert summary["restore_error"] == ""
    assert summary["rosbag_exit_code"] == 0
    assert summary["rosbag_metadata_present"] is True
    assert summary["ray_source_archive_exit_code"] == 0
    assert summary["saved_route_unchanged"] is True

    final = load_object(D94_ROOT / "final-mission-audit-d94-actual-failure-r1.json")
    assert final["collision_messages"] == 0
    assert final["sensor_hold_messages"] == 4
    assert final["unexpected_empty_path_messages"] == 0
    assert final["road_containment_unproven_frames"] == 0
    assert final["forbidden_boundary_contact_samples"] == {}
    assert final["physical_c3_contact_samples"] == {}

    dynamic = load_object(D94_ROOT / "dynamic-overtake-audit-d94-actual-failure-r1.json")
    assert dynamic["success"] is False and dynamic["dynamic_completed"] == 0
    assert load_object(D94_ROOT / "raw-cdr-source-audit-d94-actual-failure-r1.json")["success"] is True
    assert load_object(D94_ROOT / "original-imu-transport-audit-d94-actual-failure-r1.json")["success"] is True
    # This failure is part of the preserved original D94 verdict, not a missing audit.
    assert load_object(D94_ROOT / "rear-ray-transport-audit-d94-actual-failure-r1.json")["success"] is False

    exits = json.loads(
        (D94_ROOT / "closed-independent-audit-exits-d94-actual-failure-r1.json").read_text()
    )
    assert isinstance(exits, list) and [row["exit_code"] for row in exits] == [0, 1, 1, 1, 0, 0]

    retained = []
    for path, expected in EXPECTED_RETAINED_SHA256.items():
        digest = sha256(path)
        assert digest == expected, path
        retained.append(proof(path, digest=digest))

    ray_files = [path for path in (D94_ROOT / "ray-source-archive").rglob("*") if path.is_file()]
    assert len(ray_files) == 3_065
    assert sum(path.stat().st_size for path in ray_files) == 3_664_821_685
    assert (D94_ROOT / "ray-source-archive/manifest.json").is_file()
    return retained


def validate_protected_roots() -> list[dict]:
    rows = []
    for root in PROTECTED_UNRESOLVED:
        assert root.is_dir() and root.resolve() == root
        summary = root / "random_route_2026112206_02/summary.json"
        assert summary.is_file() and not summary.is_symlink()
        rows.append({"root": str(root), "summary": str(summary), "summary_sha256": sha256(summary)})
    return rows


def validate_no_current_code_reference() -> dict:
    search_roots = (
        WORKSPACE / "ros2_ws",
        WORKSPACE / "config",
        WORKSPACE / "tools",
        CURRENT_D100,
    )
    assert all(root.exists() for root in search_roots)
    needles = (str(D65_ROOT), str(D94_BAG))
    references = {}
    for needle in needles:
        command = [
            "rg", "--files-with-matches", "--fixed-strings", "--hidden",
            "--glob", "!s4_retire_completed_d65_d94_data.py",
            needle, *map(str, search_roots),
        ]
        result = subprocess.run(command, text=True, capture_output=True, check=False)
        assert result.returncode in (0, 1), result.stderr
        hits = [line for line in result.stdout.splitlines() if line]
        assert not hits, {needle: hits}
        references[needle] = hits
    return {"search_roots": list(map(str, search_roots)), "references": references}


def validate_not_open(rows: list[dict]) -> None:
    identities = {(row["device"], row["inode"]) for row in rows}
    selected_paths = {row["path"] for row in rows}
    for process in Path("/proc").glob("[0-9]*"):
        try:
            for descriptor in (process / "fd").iterdir():
                try:
                    info = descriptor.stat()
                    target = os.readlink(descriptor)
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
                assert (info.st_dev, info.st_ino) not in identities, (
                    f"selected inode is open by pid {process.name}: {target}"
                )
                assert target not in selected_paths, (
                    f"selected path is open by pid {process.name}: {target}"
                )
            try:
                mappings = (process / "maps").read_text(errors="replace").splitlines()
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                mappings = []
            for line in mappings:
                assert not any(path in line for path in selected_paths), (
                    f"selected path is mapped by pid {process.name}: {line}"
                )
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue


def validate_exact_selection(rows: list[dict]) -> None:
    paths = [Path(row["path"]) for row in rows]
    assert len(paths) == EXPECTED_D65_COUNT + 1
    assert len(paths) == len(set(paths))
    assert paths[-1] == D94_BAG
    for path in paths[:-1]:
        assert path.parent == D65_ROOT and path.name.endswith(".tar.gz")
    assert all(path != manifest for path in paths for manifest in D65_ROOT.glob("*.json"))
    assert all(path.suffix != ".json" for path in paths)
    assert all(path.is_file() and not path.is_symlink() for path in paths)
    assert all(path.is_relative_to(DATA_ROOT) for path in paths)
    assert all(not path.is_relative_to(root) for path in paths for root in PROTECTED_UNRESOLVED)


def validate() -> dict:
    authorization = validate_authorization()
    d65_selected, d65_manifests = validate_d65()
    d94_selected = validate_d94_sqlite()
    d94_retained = validate_d94_closed_and_retained()
    selected = d65_selected + [d94_selected]
    validate_exact_selection(selected)
    protected = validate_protected_roots()
    references = validate_no_current_code_reference()
    validate_not_open(selected)
    disk = shutil.disk_usage(WORKSPACE)._asdict()
    return {
        "scope": SCOPE,
        "authorized_scope": {
            "used_completed_experiment_data_delete_allowed": True,
            "unresolved_unique_data_delete_allowed": False,
            "allowed_data_root": str(DATA_ROOT),
            "authorization": authorization,
        },
        "selection": {
            "allowed_roots": [str(D65_ROOT), str(D94_BAG)],
            "d65_sorted_path_list_sha256": EXPECTED_D65_SORTED_PATH_LIST_SHA256,
            "files": selected,
            "count": len(selected),
            "logical_bytes": sum(row["bytes"] for row in selected),
            "allocated_bytes": sum(row["allocated_bytes"] for row in selected),
        },
        "preserved": {
            "d65_manifest_receipts": d65_manifests,
            "d94_results_and_reports": d94_retained,
            "d94_ray_payload_retained": True,
            "all_json_yaml_logs_sources_configs_maps_models_and_directories_retained": True,
        },
        "protected_unresolved": protected,
        "current_code_and_d100_references": references,
        "open_fd_and_mmap_clear": True,
        "before_disk": disk,
        "validated_ns": time.time_ns(),
    }


def reverify_preserved(value: dict) -> None:
    rows = (
        value["preserved"]["d65_manifest_receipts"]
        + value["preserved"]["d94_results_and_reports"]
    )
    for row in rows:
        path = Path(row["path"])
        assert path.is_file() and not path.is_symlink()
        assert sha256(path) == row["sha256"], path
    for row in value["protected_unresolved"]:
        assert sha256(Path(row["summary"])) == row["summary_sha256"]


def fsync_directory(path: Path) -> None:
    descriptor = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def atomic_write_new(path: Path, value: dict) -> None:
    """Create one durable JSON atomically; never replace an existing record."""
    assert not path.exists(), path
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.tmp-{os.getpid()}")
    assert not temporary.exists()
    try:
        with temporary.open("x", encoding="utf-8") as stream:
            json.dump(value, stream, ensure_ascii=False, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
        fsync_directory(path.parent)
    finally:
        if temporary.exists():
            temporary.unlink()


def apply(value: dict) -> dict:
    assert not RECEIPT.exists(), RECEIPT
    assert not PREPARED.exists(), PREPARED
    assert not DELETION_JOURNAL.exists(), DELETION_JOURNAL
    selected = value["selection"]["files"]
    # Last possible guard before the first exact-file unlink.
    validate_exact_selection(selected)
    validate_not_open(selected)
    for row in selected:
        path = Path(row["path"])
        current = proof(path)
        for key in (
            "bytes", "allocated_bytes", "sha256", "device", "inode", "mtime_ns", "mode"
        ):
            assert current[key] == row[key], (path, key)
    prepared = {
        **value,
        "status": "PREPARED_BEFORE_ANY_UNLINK",
        "final_receipt_after_success": str(RECEIPT),
        "per_file_deletion_journal": str(DELETION_JOURNAL),
        "no_file_has_been_unlinked_at_this_record": True,
        "prepared_ns": time.time_ns(),
    }
    atomic_write_new(PREPARED, prepared)
    prepared_proof = proof(PREPARED)

    with DELETION_JOURNAL.open("x", encoding="utf-8") as journal:
        journal.write(json.dumps({
            "status": "PREPARED_JOURNAL_OPENED",
            "scope": SCOPE,
            "prepared": prepared_proof,
            "candidate_count": len(selected),
            "created_ns": time.time_ns(),
        }, ensure_ascii=False) + "\n")
        journal.flush()
        os.fsync(journal.fileno())
        fsync_directory(DELETION_JOURNAL.parent)
        for index, row in enumerate(selected, start=1):
            Path(row["path"]).unlink()
            journal.write(json.dumps({
                "status": "EXACT_FILE_UNLINKED",
                "index": index,
                "total": len(selected),
                "path": row["path"],
                "bytes": row["bytes"],
                "allocated_bytes": row["allocated_bytes"],
                "sha256": row["sha256"],
                "unlinked_ns": time.time_ns(),
            }, ensure_ascii=False) + "\n")
            journal.flush()
            os.fsync(journal.fileno())
        journal.write(json.dumps({
            "status": "ALL_EXACT_FILES_UNLINKED",
            "count": len(selected),
            "completed_ns": time.time_ns(),
        }, ensure_ascii=False) + "\n")
        journal.flush()
        os.fsync(journal.fileno())
    fsync_directory(D65_ROOT)
    fsync_directory(D94_BAG.parent)
    fsync_directory(DELETION_JOURNAL.parent)
    journal_proof = proof(DELETION_JOURNAL)
    assert all(not Path(row["path"]).exists() for row in selected)
    assert D65_ROOT.is_dir() and D94_ROOT.is_dir() and (D94_ROOT / "bag").is_dir()
    reverify_preserved(value)
    after = shutil.disk_usage(WORKSPACE)._asdict()
    receipt = {
        **value,
        "result": "SUCCESS_EXACT_FILES_UNLINKED",
        "deleted_files": selected,
        "deleted_count": len(selected),
        "logical_bytes_removed": value["selection"]["logical_bytes"],
        "allocated_bytes_listed": value["selection"]["allocated_bytes"],
        "after_disk": after,
        "observed_free_bytes_increase": after["free"] - value["before_disk"]["free"],
        "receipt_path": str(RECEIPT),
        "prepared_record": prepared_proof,
        "per_file_deletion_journal": journal_proof,
        "directories_removed": 0,
        "json_yaml_or_manifest_files_removed": 0,
        "preserved_reverified_after_unlink": True,
        "completed_ns": time.time_ns(),
    }
    atomic_write_new(RECEIPT, receipt)
    return receipt


def summary(value: dict, *, dry_run: bool) -> dict:
    result = {
        "scope": value["scope"],
        "dry_run": dry_run,
        "candidate_count": value["selection"]["count"],
        "logical_bytes": value["selection"]["logical_bytes"],
        "allocated_bytes": value["selection"]["allocated_bytes"],
        "before_free_bytes": value["before_disk"]["free"],
        "projected_free_bytes": (
            value["before_disk"]["free"] + value["selection"]["allocated_bytes"]
        ),
        "open_fd_and_mmap_clear": value["open_fd_and_mmap_clear"],
        "current_code_and_d100_references_zero": all(
            not hits
            for hits in value["current_code_and_d100_references"]["references"].values()
        ),
        "receipt": str(RECEIPT),
        "prepared_record_on_apply": str(PREPARED),
        "per_file_journal_on_apply": str(DELETION_JOURNAL),
    }
    if not dry_run:
        result.update(
            result=value["result"],
            after_free_bytes=value["after_disk"]["free"],
            observed_free_bytes_increase=value["observed_free_bytes_increase"],
        )
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dry-run", action="store_true")
    mode.add_argument("--apply", action="store_true")
    parser.add_argument(
        "--confirm",
        help=f"required with --apply; exact value: {CONFIRMATION}",
    )
    args = parser.parse_args()
    if args.apply and args.confirm != CONFIRMATION:
        parser.error(f"--apply requires --confirm {CONFIRMATION}")
    if args.dry_run and args.confirm is not None:
        parser.error("--confirm is not accepted with --dry-run")

    value = validate()
    if args.dry_run:
        print(json.dumps(summary(value, dry_run=True), ensure_ascii=False, indent=2))
        return
    result = apply(value)
    print(json.dumps(summary(result, dry_run=False), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(f"RETIREMENT_ABORTED_WITHOUT_SUCCESS_RECEIPT: {error!r}", file=sys.stderr)
        raise

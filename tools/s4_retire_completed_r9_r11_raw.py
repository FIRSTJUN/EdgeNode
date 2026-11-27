#!/usr/bin/env python3
"""Retire only the fully analyzed R9 and R11 raw experiment payloads.

Planning writes an immutable SHA/stat/inode inventory.  Applying a plan
revalidates every selected and retained file, checks open descriptors/maps,
and unlinks only the exact paths in that inventory.  The unresolved current
Case 1 trial, metadata, manifests, authoritative raw receipts, reports,
source/runtime snapshots, routes, code, configuration, maps, models, and
sensor settings are never candidates.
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


WORKSPACE = Path("/workspace")
ALLOWED_ROOT = WORKSPACE / "local_data/s4_d_fixed_sensor_20261120"
RETIREMENT_ROOT = WORKSPACE / "local_data/experiment_retirement_20261123"
AUTHORIZATION = RETIREMENT_ROOT / "user-authorization.json"
AUTHORIZATION_SHA256 = (
    "58f6f7d0c198a551c3c5206bbcb0b004811f1e99c7d58e995e17d2cc4d973d29"
)

R9_TRIAL = (
    ALLOWED_ROOT
    / "d100_first_native_section_20261122_r9/random_route_2026112206_01"
)
R11_TRIAL = (
    ALLOWED_ROOT / "d100_exact_wire_20261122_r11/random_route_2026112206_02"
)
BASE_TRIALS = (R9_TRIAL, R11_TRIAL)
SCOPE = "COMPLETED_D100_R9_R11_AND_R7B_CASE1_150_RAW_ONLY_20261124"

CURRENT_BASE = (
    ALLOWED_ROOT
    / "d100_shared_endpoint_motion_20261123_r31/verification_20261124"
    / "failure_cause_continuation_20261124"
)
CASE1_150 = (
    CURRENT_BASE
    / "control_recovery_actor_truth_retry_r7b_20261124"
    / "case1_actor_truth_retry_trial_r7b/random_route_2026112206_01"
)
CASE1_FULL = (
    CURRENT_BASE
    / "control_recovery_actor_truth_retry_r7b_20261124"
    / "case1_actor_truth_full_duration_trial_r7b/random_route_2026112206_01"
)
TRIALS = BASE_TRIALS + (CASE1_150,)
PROTECTED_ROOTS = (CASE1_FULL,)
CASE1_COMPACT_FIXTURE = (
    WORKSPACE
    / "ros2_ws/src/edgenode_dynamic_overtake/test/data"
    / "d100-case1-same-source-owner-id-split-20261124.json"
)
CASE1_ROOT_CAUSE_EVIDENCE = (
    CASE1_FULL / "case1-full-duration-id-split-root-cause-evidence-20261124-r1.json"
)
CASE1_ROOT_CAUSE_REPORT = (
    CASE1_FULL / "case1-full-duration-id-split-root-cause-report-20261124-r1.md"
)
CASE1_PINS = {
    CASE1_COMPACT_FIXTURE: (
        "6dfccc8ec65753a67f03aefb929071cba383511c4d12f99135c825bb28df3b36"
    ),
    CASE1_ROOT_CAUSE_EVIDENCE: (
        "1d0fbddc478e4f5485185c50cfc11c9cdffca3682bfd354926eb273aaff2b245"
    ),
    CASE1_ROOT_CAUSE_REPORT: (
        "a303faafed63c2280db2d8b7aa1d8d2cbc2774346215a7f64f4fa94b43412186"
    ),
}
CASE1_RETAINED_RAW_INDEX_PINS = {
    CASE1_150 / "bag/metadata.yaml": (
        "156aadc0d3a5535cf5bd6cc266ddfb8a5c5c82e894a105e6c106add12a6f7859"
    ),
    CASE1_150 / "ray-source-archive/manifest.json": (
        "a03c9ce895f5ab4e290a6b78ff901ab9ec9aeb2ceaf4df2d51e4755a4b34be80"
    ),
    CASE1_150 / "ray-source-archive/authoritative-raw-live.json": (
        "8238c1b19075af79f2f9d3f2e6565404f1873fcf1b156abe2f2a7cc44653be35"
    ),
}
PROTECTED_SENTINELS = (
    CASE1_150 / "summary.json",
    CASE1_150 / "samples-stream.jsonl",
    *CASE1_RETAINED_RAW_INDEX_PINS,
    CASE1_COMPACT_FIXTURE,
    CASE1_ROOT_CAUSE_EVIDENCE,
    CASE1_ROOT_CAUSE_REPORT,
    CASE1_FULL / "summary.json",
    CASE1_FULL / "bag/metadata.yaml",
    CASE1_FULL / "ray-source-archive/manifest.json",
)

EXPECTED_COUNTS = {
    "r9_bag_db3_or_compressed": 261,
    "r9_ray_blob": 12575,
    "r9_samples_compressed": 1,
    "r11_bag_db3_or_compressed": 93,
    "r11_ray_blob": 4846,
    "r11_samples_jsonl": 3,
    "r7b_case1_150_ray_payload_files": 7199,
    "r7b_case1_150_bag_db3_or_compressed": 57,
    "r7b_case1_150_samples_jsonl": 2,
}
EXPECTED_TOTAL = 25037
EXPECTED_LOGICAL_BYTES = 34_177_936_942
EXPECTED_ALLOCATED_UNIQUE_INODES = 33_503_522_816

SUMMARY_SHA256 = {
    R9_TRIAL: "8b2cccf883ba8fa6c60c88ded30d8f7490a4d4441df2cd8db98c05d307c5b7a9",
    R11_TRIAL: "76fa7262dc981c6d5330139f2c9edc76306daa553d00d75ebf71a0f022ff22e9",
}
METADATA_SHA256 = {
    R9_TRIAL: "22e43ee01f3670b05f48e645689b054ec27b2cde130f7866d8543b694c75d396",
    R11_TRIAL: "5eba47b7cea4fccbb1cb50948fae54df165577725eb992f431bfe76861c5b567",
}
MANIFEST_SHA256 = {
    R9_TRIAL: "ab3ac1a744891dcf663a828296835ff3091acc74f495a96a55ee0b4b6f4a179e",
    R11_TRIAL: "711f76c32152312079a4a074023e8a73004cf73fb053776156e6f69d97e4b382",
}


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


def fsync_directory(path: Path) -> None:
    descriptor = os.open(path, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def write_new(path: Path, value: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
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


def marker(trial: Path) -> Path:
    return trial / "COMPLETED_RAW_DATA_RETIRED_R9_R11_CASE1_150_20261124.json"


def audit_path(trial: Path, stem: str, tag: str) -> Path:
    return trial / f"{stem}-{tag}.json"


def validate_summary_and_audits(trial: Path) -> dict:
    assert trial in BASE_TRIALS and trial.is_dir() and trial.resolve() == trial
    assert trial.is_relative_to(ALLOWED_ROOT) and not marker(trial).exists()
    assert all(not trial.is_relative_to(root) for root in PROTECTED_ROOTS)

    summary_path = trial / "summary.json"
    metadata_path = trial / "bag/metadata.yaml"
    manifest_path = trial / "ray-source-archive/manifest.json"
    assert sha256(summary_path) == SUMMARY_SHA256[trial]
    assert sha256(metadata_path) == METADATA_SHA256[trial]
    assert sha256(manifest_path) == MANIFEST_SHA256[trial]
    summary = load_dict(summary_path)
    assert summary["stop_confirmed"] is True
    assert summary["final_stop_confirmed"] is True
    assert summary["restored"] is True
    assert summary["saved_route_unchanged"] is True
    assert summary["rosbag_exit_code"] == 0
    assert summary["rosbag_metadata_present"] is True
    assert summary["ray_source_archive_exit_code"] == 0
    assert summary["final_parameters"]["enable_drive"] is False

    if trial == R9_TRIAL:
        tag = "d100-r9-preserved-original-r2"
        assert summary["error"] == (
            "D dynamic overtake and NORMAL return not completed within supervision duration"
        )
        assert summary["phases"] == ["NORMAL"]
        expected_exits = [0, 1, 0, 1, 0, 0]
    else:
        tag = "d100-random-campaign-r11"
        assert summary["error"] == "D trial reached an emergency stop"
        assert summary["dynamic_completed"] == 1
        assert summary["overtake_return_verified_before_goal"] is True
        assert summary["normal_resumed_s"] > 0
        assert summary["phases"] == [
            "NORMAL", "AVOID_ENTRY", "AVOID_HOLD", "RETURN", "NORMAL", "BLOCKED"
        ]
        expected_exits = [0, 1, 1, 0, 0, 0]

    exits_path = audit_path(trial, "closed-independent-audit-exits", tag)
    exits = json.loads(exits_path.read_text())
    assert isinstance(exits, list) and len(exits) == 6
    assert [row["exit_code"] for row in exits] == expected_exits
    assert [Path(row["argv"][1]).name for row in exits] == [
        "s4_final_mission_audit.py",
        "s4_d_dynamic_audit.py",
        "s4_d_tracking_analysis.py",
        "s4_d_ray_transport_audit.py",
        "s4_d_raw_cloud_audit.py",
        "s4_d_imu_transport_audit.py",
    ]
    strict_path = audit_path(trial, "strict-safety", tag)
    strict = load_dict(strict_path)
    assert strict["all_six_zero"] is True
    assert strict["counts"] == {
        "collision_messages": 0,
        "unexpected_empty_path_messages": 0,
        "forbidden_boundary_contact_samples": {},
        "physical_c3_contact_samples": {},
        "road_containment_unproven_frames": 0,
        "armed_sensor_hold_events": [],
    }

    required = {
        summary_path,
        metadata_path,
        manifest_path,
        exits_path,
        strict_path,
        audit_path(trial, "dynamic-overtake-audit", tag),
        audit_path(trial, "final-mission-audit", tag),
        audit_path(trial, "tracking-analysis", tag),
        audit_path(trial, "rear-ray-transport-audit", tag),
        audit_path(trial, "raw-cdr-source-audit", tag),
        audit_path(trial, "original-imu-transport-audit", tag),
        trial / (
            "whole-view-identity-audit-d100-random-campaign-r9.json"
            if trial == R9_TRIAL
            else "whole-view-identity-audit-d100-random-campaign-r11.json"
        ),
        trial / "global-path.json",
        trial / "random-route-obstacle-manifest.json",
        trial / "runtime-stage-manifest.json",
        trial / "runtime-d-source.tar.gz",
        trial / "runtime-perception-source.tar.gz",
        trial / "runtime-planning-source.tar.gz",
        trial / "source-snapshot.tar.gz",
    }
    assert all(path.is_file() and not path.is_symlink() for path in required)
    return {
        "summary": proof(summary_path),
        "metadata": proof(metadata_path),
        "ray_manifest": proof(manifest_path),
        "closed_audit_exits": proof(exits_path),
        "strict_safety": proof(strict_path),
        "required_preserved_paths": sorted(map(str, required)),
    }


def validate_case1_150_analyzed() -> dict:
    trial = CASE1_150
    assert trial.is_dir() and trial.resolve() == trial
    assert trial.is_relative_to(ALLOWED_ROOT) and not marker(trial).exists()
    assert not trial.is_relative_to(CASE1_FULL)
    summary_path = trial / "summary.json"
    assert sha256(summary_path) == (
        "55d7c53e090c857449dfb2e369abf104f9727efa81540578a7ef0feca518fe8f"
    )
    summary = load_dict(summary_path)
    # This older supervisor schema seals failure with an exact terminal error
    # and intentionally has no top-level success field.
    assert "success" not in summary
    assert summary["error"] == (
        "D dynamic overtake and NORMAL return not completed within supervision duration"
    )
    assert summary["phases"] == ["NORMAL"]
    assert summary["stop_confirmed"] is True
    assert summary["final_stop_confirmed"] is True
    assert summary["restored"] is True
    assert summary["saved_route_unchanged"] is True
    assert summary["rosbag_exit_code"] == 0
    assert summary["rosbag_metadata_present"] is True
    assert summary["ray_source_archive_exit_code"] == 0
    assert summary["final_parameters"]["enable_drive"] is False
    pinned = {}
    for path, expected in CASE1_PINS.items():
        assert path.is_file() and not path.is_symlink()
        assert sha256(path) == expected
        pinned[str(path)] = proof(path)
    retained_indexes = {}
    for path, expected in CASE1_RETAINED_RAW_INDEX_PINS.items():
        assert path.is_file() and not path.is_symlink()
        assert sha256(path) == expected
        retained_indexes[str(path)] = proof(path)
    assert (trial / "samples-stream.jsonl").is_file()
    return {
        "summary": proof(summary_path),
        "compact_fixture_and_full_root_cause_pins": pinned,
        "retained_bag_metadata_ray_manifest_and_authoritative_receipt": retained_indexes,
        "full_duration_unresolved_root_untouched": True,
        "samples_stream_explicitly_retained": proof(trial / "samples-stream.jsonl"),
    }


def authorization_proof() -> dict:
    authorization = load_dict(AUTHORIZATION)
    assert sha256(AUTHORIZATION) == AUTHORIZATION_SHA256
    assert authorization["used_data_delete_allowed"] is True
    assert authorization["unresolved_unique_data_delete_allowed"] is False
    assert Path(authorization["allowed_data_root"]) == ALLOWED_ROOT
    assert authorization["morai_termination_or_restart_authorized"] is False
    return proof(AUTHORIZATION)


def fixed_candidates() -> tuple[list[Path], dict[str, int]]:
    r9_bag = sorted((R9_TRIAL / "bag").glob("*.db3*"))
    r9_blobs = sorted((R9_TRIAL / "ray-source-archive/blobs").rglob("*"))
    r9_blobs = [path for path in r9_blobs if path.is_file()]
    r9_samples = [R9_TRIAL / "samples-original-bytes-b146a12eb8ba410f9397.jsonl.gz"]

    r11_bag = sorted((R11_TRIAL / "bag").glob("*.db3*"))
    r11_blobs = sorted((R11_TRIAL / "ray-source-archive/blobs").rglob("*"))
    r11_blobs = [path for path in r11_blobs if path.is_file()]
    r11_samples = [
        R11_TRIAL / "samples-finalized.jsonl",
        R11_TRIAL / "samples-stream.jsonl",
        R11_TRIAL / "samples.jsonl",
    ]
    case1_ray_roots = (
        CASE1_150 / "ray-source-archive/406fc19b18ed413685b6bb803d070bb4",
        CASE1_150 / "ray-source-archive/main-raw-cloud-cdr",
        CASE1_150 / "ray-source-archive/raw-cloud-cdr",
    )
    case1_ray = sorted(path for root in case1_ray_roots for path in root.rglob("*")
                       if path.is_file())
    case1_bag = sorted((CASE1_150 / "bag").glob("*.db3*"))
    case1_samples = [
        CASE1_150 / "samples-finalized.jsonl",
        CASE1_150 / "samples.jsonl",
    ]
    groups = {
        "r9_bag_db3_or_compressed": r9_bag,
        "r9_ray_blob": r9_blobs,
        "r9_samples_compressed": r9_samples,
        "r11_bag_db3_or_compressed": r11_bag,
        "r11_ray_blob": r11_blobs,
        "r11_samples_jsonl": r11_samples,
        "r7b_case1_150_ray_payload_files": case1_ray,
        "r7b_case1_150_bag_db3_or_compressed": case1_bag,
        "r7b_case1_150_samples_jsonl": case1_samples,
    }
    counts = {name: len(paths) for name, paths in groups.items()}
    assert counts == EXPECTED_COUNTS, counts
    rows = [path for paths in groups.values() for path in paths]
    assert len(rows) == EXPECTED_TOTAL and len(rows) == len(set(rows))

    for path in rows:
        assert path.is_file() and not path.is_symlink()
        assert path.resolve() == path
        assert any(path.is_relative_to(trial) for trial in TRIALS)
        assert all(not path.is_relative_to(root) for root in PROTECTED_ROOTS)
    for trial, bag in ((R9_TRIAL, r9_bag), (R11_TRIAL, r11_bag)):
        assert {path for path in (trial / "bag").iterdir() if path.is_file()} == (
            set(bag) | {trial / "bag/metadata.yaml"}
        )
    for trial, blobs in ((R9_TRIAL, r9_blobs), (R11_TRIAL, r11_blobs)):
        blob_root = trial / "ray-source-archive/blobs"
        assert {path for path in blob_root.rglob("*") if path.is_file()} == set(blobs)
        assert {path.name for path in (trial / "ray-source-archive").iterdir()} == {
            "blobs", "manifest.json"
        }
    assert all(path.name.endswith((".db3", ".db3.zstd")) for path in r9_bag + r11_bag)
    assert all(path.suffix == ".zst" for path in r9_blobs + r11_blobs)
    assert {path for root in case1_ray_roots for path in root.rglob("*")
            if path.is_file()} == set(case1_ray)
    assert {path for path in (CASE1_150 / "ray-source-archive").rglob("*")
            if path.is_file()} == (
                set(case1_ray) | set(CASE1_RETAINED_RAW_INDEX_PINS) - {
                    CASE1_150 / "bag/metadata.yaml"
                }
            )
    assert {path for path in (CASE1_150 / "bag").iterdir() if path.is_file()} == (
        set(case1_bag) | {CASE1_150 / "bag/metadata.yaml"}
    )
    assert [path.name for path in case1_samples] == [
        "samples-finalized.jsonl", "samples.jsonl"
    ]
    assert case1_samples[0].stat().st_ino == case1_samples[1].stat().st_ino
    assert case1_samples[0].stat().st_nlink == case1_samples[1].stat().st_nlink == 2
    assert (CASE1_150 / "samples-stream.jsonl").is_file()
    return rows, counts


def unique_allocated_bytes(rows: list[dict]) -> int:
    seen = set()
    total = 0
    for row in rows:
        identity = (row["device"], row["inode"])
        if identity not in seen:
            seen.add(identity)
            total += row["allocated_bytes"]
    return total


def verify_not_open(rows: list[dict]) -> None:
    identities = {(row["device"], row["inode"]) for row in rows}
    prefixes = tuple(str(trial) + "/" for trial in TRIALS)
    encoded = tuple(str(trial).encode() for trial in TRIALS)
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


def verify_no_runtime_source_dependency() -> None:
    roots = (WORKSPACE / "ros2_ws/src", WORKSPACE / "config", WORKSPACE / "tools")
    needles = tuple(str(trial).encode() for trial in BASE_TRIALS)
    this_file = Path(__file__).resolve()
    for root in roots:
        for path in root.rglob("*"):
            if not path.is_file() or path.is_symlink() or path.resolve() == this_file:
                continue
            if path.suffix not in {".py", ".cpp", ".hpp", ".h", ".c", ".yaml", ".yml", ".xml"}:
                continue
            data = path.read_bytes()
            assert not any(needle in data for needle in needles), (
                f"runtime source depends on retired trial: {path}"
            )


def retained_files(selected: set[Path]) -> list[Path]:
    rows = []
    for trial in TRIALS:
        rows.extend(
            path for path in trial.rglob("*")
            if path.is_file() and not path.is_symlink() and path not in selected
        )
    rows.append(AUTHORIZATION)
    rows.extend(PROTECTED_SENTINELS)
    assert all(path.is_file() and not path.is_symlink() for path in rows)
    return sorted(set(rows))


def create_plan(output: Path) -> dict:
    assert output.parent.resolve() == RETIREMENT_ROOT
    assert not output.exists() and all(not marker(trial).exists() for trial in TRIALS)
    evidence = {str(trial): validate_summary_and_audits(trial)
                for trial in BASE_TRIALS}
    evidence[str(CASE1_150)] = validate_case1_150_analyzed()
    evidence["authorization"] = authorization_proof()
    verify_no_runtime_source_dependency()
    paths, counts = fixed_candidates()
    selected_rows = [proof(path) for path in paths]
    logical = sum(row["bytes"] for row in selected_rows)
    allocated = unique_allocated_bytes(selected_rows)
    assert logical == EXPECTED_LOGICAL_BYTES, logical
    assert allocated == EXPECTED_ALLOCATED_UNIQUE_INODES, allocated
    verify_not_open(selected_rows)
    retained_rows = [proof(path) for path in retained_files(set(paths))]
    before = shutil.disk_usage(WORKSPACE)._asdict()
    value = {
        "scope": SCOPE,
        "targets": list(map(str, TRIALS)),
        "analysis_complete_reason": {
            str(R9_TRIAL): (
                "종료·정지·복원·strict-six-zero와 추적/원본 감사가 완료되고, "
                "NORMAL-only 원인이 후속 R10 이상 결과와 보고서로 대체됐다."
            ),
            str(R11_TRIAL): (
                "ENTRY-HOLD-RETURN-NORMAL과 목적지 관측까지 완료했고, 이후 BLOCKED가 "
                "목표 관측기 결함으로 분석되어 후속 수정·재시험과 보고서로 대체됐다."
            ),
            str(CASE1_150): (
                "150초 NORMAL-only 비교는 full-duration 원본의 정확한 동일-source ID2 "
                "재현, compact fixture, 근본원인 evidence와 보고서로 대체되어 원본 "
                "bag DB3·ray payload와 두 finalized hardlink 표현에 더 이상 의존하지 "
                "않으며 metadata·manifest·authoritative receipt는 보존한다."
            ),
        },
        "authorization_sha256_pin": AUTHORIZATION_SHA256,
        "unresolved_current_case1_full_untouched": True,
        "prior_case1_150_only_exact_approved_raw_selected": True,
        "prior_case1_150_samples_stream_retained": True,
        "morai_or_process_signals_sent": False,
        "evidence": evidence,
        "files": selected_rows,
        "retained": retained_rows,
        "selected_counts": counts | {"total": len(selected_rows)},
        "logical_bytes": logical,
        "allocated_bytes_unique_inodes": allocated,
        "hardlink_paths": len(selected_rows) - len({
            (row["device"], row["inode"]) for row in selected_rows
        }),
        "before_disk": before,
        "projected_after_free_bytes": before["free"] + allocated,
        "open_fd_mmap_argv_environment_clear": True,
        "runtime_source_dependency_hits": 0,
        "all_trials_metadata_manifests_and_audit_json_retained": True,
        "case1_150_authoritative_raw_receipt_retained": True,
        "all_reports_sources_global_path_and_unselected_json_retained": True,
        "raw_data_recovery_after_apply": False,
        "markers_on_apply": [str(marker(trial)) for trial in TRIALS],
        "created_ns": time.time_ns(),
    }
    write_new(output, value)
    return value


def validate_plan(plan_path: Path) -> dict:
    plan = load_dict(plan_path)
    assert plan_path.parent.resolve() == RETIREMENT_ROOT
    assert plan["scope"] == SCOPE and plan["targets"] == list(map(str, TRIALS))
    assert plan["authorization_sha256_pin"] == AUTHORIZATION_SHA256
    assert plan["unresolved_current_case1_full_untouched"] is True
    assert plan["prior_case1_150_only_exact_approved_raw_selected"] is True
    assert plan["prior_case1_150_samples_stream_retained"] is True
    assert all(not marker(trial).exists() for trial in TRIALS)
    for trial in BASE_TRIALS:
        validate_summary_and_audits(trial)
    validate_case1_150_analyzed()
    authorization_proof()
    verify_no_runtime_source_dependency()
    live, counts = fixed_candidates()
    assert counts == {key: plan["selected_counts"][key] for key in EXPECTED_COUNTS}
    assert [str(path) for path in live] == [row["path"] for row in plan["files"]]
    assert len(plan["files"]) == EXPECTED_TOTAL
    for row in plan["files"] + plan["retained"]:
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
    assert sum(row["bytes"] for row in plan["files"]) == EXPECTED_LOGICAL_BYTES
    assert unique_allocated_bytes(plan["files"]) == EXPECTED_ALLOCATED_UNIQUE_INODES
    verify_not_open(plan["files"])
    return {
        "scope": SCOPE,
        "plan": str(plan_path),
        "plan_sha256": sha256(plan_path),
        "verified_files": len(plan["files"]),
        "logical_bytes": plan["logical_bytes"],
        "allocated_bytes_unique_inodes": plan["allocated_bytes_unique_inodes"],
        "projected_after_free_bytes": plan["projected_after_free_bytes"],
        "open_fd_mmap_argv_environment_clear": True,
        "runtime_source_dependency_hits": 0,
        "verified_ns": time.time_ns(),
    }


def apply_plan(plan_path: Path, receipt: Path) -> dict:
    assert receipt.parent.resolve() == RETIREMENT_ROOT
    assert not receipt.exists() and all(not marker(trial).exists() for trial in TRIALS)
    verification = validate_plan(plan_path)
    plan = load_dict(plan_path)
    before = shutil.disk_usage(WORKSPACE)._asdict()
    journal = receipt.with_suffix(".deleted.jsonl")
    assert not journal.exists()
    with journal.open("x", encoding="utf-8") as stream:
        for row in plan["files"]:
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
    after = shutil.disk_usage(WORKSPACE)._asdict()
    marker_rows = []
    for trial in TRIALS:
        value = {
            "scope": SCOPE,
            "trial": str(trial),
            "plan": str(plan_path),
            "plan_sha256": verification["plan_sha256"],
            "raw_data_available": False,
            "raw_data_recoverable_from_project": False,
            "metadata_manifests_and_audit_json_retained": True,
            "case1_150_authoritative_raw_receipt_retained": trial == CASE1_150,
            "all_reports_sources_global_path_and_unselected_json_retained": True,
            "journal": str(journal),
            "completed_ns": time.time_ns(),
        }
        write_new(marker(trial), value)
        marker_rows.append(proof(marker(trial)))
    result = {
        **verification,
        "receipt_scope": SCOPE,
        "deleted_files": len(plan["files"]),
        "deleted_counts": plan["selected_counts"],
        "logical_bytes_removed": plan["logical_bytes"],
        "allocated_bytes_unique_inodes": plan["allocated_bytes_unique_inodes"],
        "before_disk": before,
        "after_disk": after,
        "observed_free_bytes_increase": after["free"] - before["free"],
        "journal": str(journal),
        "raw_data_retired_markers": marker_rows,
        "all_retained_reverified": True,
        "unresolved_current_case1_full_untouched": True,
        "prior_case1_150_only_exact_approved_raw_selected": True,
        "prior_case1_150_samples_stream_retained": True,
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

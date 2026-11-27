#!/usr/bin/env python3
"""Retire only the completed R19 raw capture and superseded D94 ray raw.

This tool is intentionally fail-closed.  It cannot unlink anything until the
R20 pinned selected regression and three-package build both exist and pass,
the sealed R19 comparison is tied to the current bounded-pose module, every
candidate has been hashed, and no selected inode is open or mapped.

JSON reports, audit logs, manifests, canonical samples, runtime sources,
routes, maps, configuration and all source code are outside the deletion set.
No process is signalled by this program.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import stat
import subprocess
import time


WORKSPACE = Path("/workspace")
DATA_ROOT = WORKSPACE / "local_data/s4_d_fixed_sensor_20261120"
R20_ROOT = (
    DATA_ROOT / "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124/bounded_past_pose_r20_20261124"
)
R19_ROOT = (
    DATA_ROOT / "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124/tracking_unready_atomic_r19_20261124/"
    "positive_case2_r19_20261124/random_route_2026112206_02_r19_replay1"
)
D94_ROOT = DATA_ROOT / "d94_native_fixed_start5_npc25_k5_pass20_r1"
RETIREMENT_ROOT = WORKSPACE / "local_data/experiment_retirement_20261124"
RECEIPT = RETIREMENT_ROOT / "r19-d94-completed-raw-retirement-r20.json"
PREPARED = RETIREMENT_ROOT / "r19-d94-completed-raw-retirement-r20.prepared.json"
JOURNAL = RETIREMENT_ROOT / "r19-d94-completed-raw-retirement-r20.deleted.jsonl"
AUTHORIZATION = (
    WORKSPACE / "local_data/experiment_retirement_20261123/user-authorization.json"
)
FIXED_SENSOR = WORKSPACE / "config/s4_d/user_fixed_sensors_20261120.json"
DDS_PROFILE = WORKSPACE / "config/s4_d/dds_udp_only_8m.xml"
BOUNDED_MODULE = (
    WORKSPACE / "ros2_ws/src/edgenode_dynamic_overtake/"
    "edgenode_dynamic_overtake/bounded_past_pose.py"
)

SCOPE = "COMPLETED_R19_RAW_AND_SUPERSEDED_D94_RAY_RAW_ONLY_R20_20261124"
CONFIRMATION = SCOPE
EXPECTED_COUNT = 4_804
EXPECTED_LOGICAL_BYTES = 7_191_639_372
EXPECTED_ALLOCATED_BYTES = 7_204_552_704
EXPECTED_PATH_LIST_SHA256 = (
    "509fab17e53eab78d9958fda215266d42abe8da93e6ef5bd275620cc2f30698d"
)
EXPECTED_R19_RAY_COUNT = 1_712
EXPECTED_R19_RAY_BYTES = 2_058_114_561
EXPECTED_R19_RAY_ALLOCATED = 2_062_954_496
EXPECTED_D94_RAY_COUNT = 3_064
EXPECTED_D94_RAY_BYTES = 3_664_071_443
EXPECTED_D94_RAY_ALLOCATED = 3_672_109_056
EXPECTED_R4_SHA256 = (
    "10a498e04945dc785c5043db90882f2633a6d8290cd4aa1394a16bcfd7e8ead8"
)
EXPECTED_BOUNDED_MODULE_SHA256 = (
    "4ba5de5b30a54d8e266e2035668ed1b704efd3dd369148aabe8300601926c9f4"
)
EXPECTED_AUTHORIZATION_SHA256 = (
    "58f6f7d0c198a551c3c5206bbcb0b004811f1e99c7d58e995e17d2cc4d973d29"
)
EXPECTED_FIXED_SENSOR_SHA256 = (
    "d626c84ab53a4991b5a17317abf2b4815f0e3af81c2f857d2dabaabc537eb4f5"
)
EXPECTED_DDS_SHA256 = (
    "23eed805dd513cd098bf48dd4c5d4942b651af455401720129c2f439d44a5ee1"
)

R19_RAY_ROOTS = (
    R19_ROOT / "ray-source-archive/4886151403304aab808437464e969ede",
    R19_ROOT / "ray-source-archive/main-raw-cloud-cdr",
    R19_ROOT / "ray-source-archive/raw-cloud-cdr/3121d007b82f48c5a04a65a5ced3fe7b",
    R19_ROOT / "ray-source-archive/raw-cloud-cdr/81b45f822d184085941f4b769f700c93",
)
D94_RAY_ROOTS = (
    D94_ROOT / "ray-source-archive/396d06281a61415792d50f91a471b065",
    D94_ROOT / "ray-source-archive/main-raw-cloud-cdr",
    D94_ROOT / "ray-source-archive/raw-cloud-cdr/936f106aa25944c9b5b5fcccc70820dc",
    D94_ROOT / "ray-source-archive/raw-cloud-cdr/93fb6bf1d5664f1d9512e6b0eeec600f",
)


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


def regular_file(path: Path) -> os.stat_result:
    assert path.is_absolute(), path
    assert path.is_file() and not path.is_symlink(), path
    assert path.resolve() == path, path
    info = path.stat()
    assert stat.S_ISREG(info.st_mode), path
    return info


def proof(path: Path, *, digest: str | None = None) -> dict:
    info = regular_file(path)
    return {
        "path": str(path),
        "bytes": info.st_size,
        "allocated_bytes": info.st_blocks * 512,
        "sha256": digest if digest is not None else sha256(path),
        "device": info.st_dev,
        "inode": info.st_ino,
        "nlink": info.st_nlink,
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


def candidate_paths() -> tuple[list[Path], dict]:
    bag = R19_ROOT / "bag"
    db3 = sorted(bag.glob("bag_*.db3"), key=str)
    zstd = sorted(bag.glob("bag_*.db3.zstd"), key=str)
    assert [path.name for path in db3] == sorted(
        f"bag_{index}.db3" for index in range(13)
    )
    assert [path.name for path in zstd] == sorted(
        f"bag_{index}.db3.zstd" for index in range(13)
    )

    def files(roots: tuple[Path, ...]) -> list[Path]:
        assert all(root.is_dir() and not root.is_symlink() for root in roots)
        return sorted(
            (path for root in roots for path in root.rglob("*") if path.is_file()),
            key=str,
        )

    r19_ray = files(R19_RAY_ROOTS)
    d94_ray = files(D94_RAY_ROOTS)
    assert len(r19_ray) == EXPECTED_R19_RAY_COUNT
    assert sum(path.stat().st_size for path in r19_ray) == EXPECTED_R19_RAY_BYTES
    assert sum(path.stat().st_blocks * 512 for path in r19_ray) == EXPECTED_R19_RAY_ALLOCATED
    assert len(d94_ray) == EXPECTED_D94_RAY_COUNT
    assert sum(path.stat().st_size for path in d94_ray) == EXPECTED_D94_RAY_BYTES
    assert sum(path.stat().st_blocks * 512 for path in d94_ray) == EXPECTED_D94_RAY_ALLOCATED

    streams = [R19_ROOT / "samples-stream.jsonl", D94_ROOT / "samples-stream.jsonl"]
    selected = sorted(db3 + zstd + r19_ray + d94_ray + streams, key=str)
    listing = "".join(f"{path}\n" for path in selected).encode("utf-8")
    assert len(selected) == EXPECTED_COUNT
    assert len(selected) == len(set(selected))
    assert hashlib.sha256(listing).hexdigest() == EXPECTED_PATH_LIST_SHA256
    assert sum(path.stat().st_size for path in selected) == EXPECTED_LOGICAL_BYTES
    assert sum(path.stat().st_blocks * 512 for path in selected) == EXPECTED_ALLOCATED_BYTES
    return selected, {
        "r19_restored_db3_count": len(db3),
        "r19_original_zstd_count": len(zstd),
        "r19_ray_count": len(r19_ray),
        "d94_ray_count": len(d94_ray),
        "completed_stream_count": len(streams),
    }


def validate_exact_selection(paths: list[Path]) -> None:
    allowed_roots = (R19_ROOT, D94_ROOT)
    selected = set(paths)
    assert len(paths) == EXPECTED_COUNT and len(selected) == EXPECTED_COUNT
    identities = set()
    for path in paths:
        info = regular_file(path)
        assert path.is_relative_to(DATA_ROOT)
        assert any(path.is_relative_to(root) for root in allowed_roots)
        assert path.suffix not in (".json", ".yaml", ".py", ".log")
        assert path.name not in ("samples-finalized.jsonl", "samples.jsonl")
        assert info.st_nlink == 1, path
        identity = (info.st_dev, info.st_ino)
        assert identity not in identities, path
        identities.add(identity)
    assert R19_ROOT / "bag/metadata.yaml" not in selected
    assert R19_ROOT / "ray-source-archive/manifest.json" not in selected
    assert D94_ROOT / "ray-source-archive/manifest.json" not in selected


def validate_closed_trials() -> dict:
    r19 = load_object(R19_ROOT / "summary.json")
    d94 = load_object(D94_ROOT / "summary.json")
    for summary in (r19, d94):
        assert summary["stop_confirmed"] is True
        assert summary["rosbag_exit_code"] == 0
        assert summary["ray_source_archive_exit_code"] == 0
        assert summary["rosbag_metadata_present"] is True
        assert summary["saved_route_unchanged"] is True
    assert r19["final_stop_confirmed"] is True
    recorder_pids = (
        int(r19["ray_recorder_identity"]["pid"]),
        int(r19["bag_recorder_identity"]["pid"]),
    )
    assert recorder_pids == (855261, 855263)
    assert all(not Path(f"/proc/{pid}").exists() for pid in recorder_pids)
    return {
        "r19_rosbag_exit_code": r19["rosbag_exit_code"],
        "r19_ray_exit_code": r19["ray_source_archive_exit_code"],
        "r19_recorder_pids_absent": list(recorder_pids),
        "d94_rosbag_exit_code": d94["rosbag_exit_code"],
        "d94_ray_exit_code": d94["ray_source_archive_exit_code"],
    }


def validate_r20_completion() -> dict:
    comparison = R20_ROOT / "r19-sealed-offline-compare-r4.json"
    assert sha256(comparison) == EXPECTED_R4_SHA256
    compared = load_object(comparison)
    assert compared["success"] is True
    assert compared["r31_applied"] is False
    assert compared["actor_sdk_used"] is False
    assert compared["actual_morai_success_proven"] is False
    assert compared["original_strict_ready"] == 322
    assert compared["strict_results_byte_value_unchanged"] == 322
    assert compared["bounded_ready"] == 324
    assert compared["newly_allowed_count"] == 2
    assert compared["newly_allowed_driving_count"] == 1
    assert compared["newly_allowed_post_stop_count"] == 1
    assert compared["source_stamps_unchanged"] is True
    assert compared["bounded_pose_module_sha256"] == EXPECTED_BOUNDED_MODULE_SHA256
    assert sha256(BOUNDED_MODULE) == EXPECTED_BOUNDED_MODULE_SHA256
    driving = [row for row in compared["newly_allowed"] if row["context"] == "driving"]
    assert len(driving) == 1
    assert driving[0]["evidence"]["total_error_bound_m"] == 0.0367359738610369
    assert driving[0]["evidence"]["total_error_bound_m"] < 0.05

    regression = R20_ROOT / "selected-regressions-r20-completion.json"
    regression_log = R20_ROOT / "selected-regressions-r20.log"
    regression_xml = R20_ROOT / "selected-regressions-r20.xml"
    regression_runner = R20_ROOT / "run-selected-regressions-r20.py"
    regression_pin_path = R20_ROOT / "selected-regressions-r20-pin.json"
    build = R20_ROOT / "build-r20-completion.json"
    build_log = R20_ROOT / "build-r20.log"
    build_runner = R20_ROOT / "run-build-r20.py"
    build_pin_path = R20_ROOT / "build-r20-pin.json"
    required = (
        regression, regression_log, regression_xml, regression_runner,
        regression_pin_path, build, build_log, build_runner, build_pin_path,
    )
    assert all(path.is_file() and not path.is_symlink() for path in required)

    regression_pin = load_object(regression_pin_path)
    assert regression_pin["scope"] == "R20_SELECTED_REGRESSION_IMMUTABLE_PIN"
    assert Path(regression_pin["receipt"]) == regression
    assert Path(regression_pin["log"]) == regression_log
    assert Path(regression_pin["xml"]) == regression_xml
    assert Path(regression_pin["runner"]) == regression_runner
    assert sha256(regression) == regression_pin["receipt_sha256"]
    assert sha256(regression_log) == regression_pin["log_sha256"]
    assert sha256(regression_xml) == regression_pin["xml_sha256"]
    assert sha256(regression_runner) == regression_pin["runner_sha256"]
    selected = load_object(regression)
    assert selected["tests"] == regression_pin["tests"] and selected["tests"] > 1745
    assert selected["exit_code"] == 0
    assert selected["failures"] == selected["errors"] == selected["skipped"] == 0
    assert selected["test_inputs_unchanged_after_run"] is True
    assert selected["production_inputs_unchanged_after_run"] is True
    contract = selected["contract"]
    assert contract["R31_applied"] is False
    assert contract["safety_thresholds_relaxed"] is False
    assert contract["bounded_support_forces_serialized_main_rear_and_roof_detectors"] is True
    assert contract["bounded_support_serialization_independent_of_scheduling_mode"] is True
    assert contract["bounded_history_use_diagnostic_counts_unique_source_once"] is True
    assert contract["bounded_fallback_requires_observation_padding_m"] == 0.15
    sealed = selected["sealed_offline_comparison"]
    assert Path(sealed["path"]) == comparison
    assert sealed["sha256"] == EXPECTED_R4_SHA256
    assert sealed["bounded_pose_module_sha256"] == EXPECTED_BOUNDED_MODULE_SHA256

    build_pin = load_object(build_pin_path)
    assert build_pin["scope"] == "R20_BUILD_IMMUTABLE_PIN"
    assert Path(build_pin["receipt"]) == build
    assert Path(build_pin["log"]) == build_log
    assert Path(build_pin["runner"]) == build_runner
    assert Path(build_pin["regression_pin"]) == regression_pin_path
    assert sha256(build) == build_pin["receipt_sha256"]
    assert sha256(build_log) == build_pin["log_sha256"]
    assert sha256(build_runner) == build_pin["runner_sha256"]
    assert sha256(regression_pin_path) == build_pin["regression_pin_sha256"]
    built = load_object(build)
    assert built["exit_code"] == 0 and built["packages_finished"] == 3
    assert built["summary_found"] is True
    assert built["source_inputs_unchanged_after_build"] is True
    assert built["regression_inputs_unchanged_after_build"] is True
    assert built["R31_applied"] is False
    assert built["safety_thresholds_relaxed"] is False
    assert built["sensor_configuration_changed"] is False
    assert built["sealed_offline_comparison"]["sha256"] == EXPECTED_R4_SHA256
    return {
        "sealed_comparison": proof(comparison, digest=EXPECTED_R4_SHA256),
        "bounded_module": proof(BOUNDED_MODULE, digest=EXPECTED_BOUNDED_MODULE_SHA256),
        "selected_regression": proof(regression),
        "selected_regression_pin": proof(regression_pin_path),
        "selected_tests": selected["tests"],
        "build": proof(build),
        "build_pin": proof(build_pin_path),
        "packages_finished": built["packages_finished"],
    }


def preserved_hashes() -> dict[Path, str]:
    r19 = {
        "summary.json": "9124dffcaf475271d8407a788f8f0642d3a733c13723ed22a4ab64bcb2d43f20",
        "recovery-journal.json": "fb0b73670aaeb6bf052131c2a3751d92555e42174b62f5427643c18c99847ae6",
        "native-bag-byte-verification.json": "cd78440daedd5258a8c870a48216b3161acc2126f553d0c13b027fa9c22bd610",
        "native-sqlite-byte-verification.jsonl": "66b2c9eeff0c5ba1a9666ba01a3b20f4fde7639b1776c40bb0f7be3d02c12685",
        "ray-source-archive/manifest.json": "df782a26e7fb2867d7e72ed9e451f1510b226f6346d27f2bc78a9eaa93da194a",
        "samples-finalized.jsonl": "f9eae0cd7c691cc3eba9d3625b93d2f9b5e0959786d6c30f4690516103cc2162",
        "runtime-stage-manifest.json": "2653e2bb3b89ba58e3ed3fef09e15840bc747952790180c72cae4c4a0407632c",
        "global-path.json": "870fd3521b9858d99e43fed2aedda42fb977d65ad53bbaed58c4b2a626ebd562",
        "preflight.json": "c2a39e7bbed2107d73f2cfa987f45a7770f270ea7b5a628815fd42d8069b0668",
        "final-mission-audit-d100-r19-case2-replay1.json": "72c4b3d5985b076a2ddd03e50920f7e6e7ba9ddd59e252003e5b0791bb433348",
        "dynamic-overtake-audit-d100-r19-case2-replay1.json": "ca2c2a34a6be949154eca45b074964dd968fbe8608e521d27340a9a318288859",
        "raw-cdr-source-audit-d100-r19-case2-replay1.json": "65c29dac38c7561b340332b486a978870e4a714dfd3a8f57ca380ec5c8e52679",
        "rear-ray-transport-audit-d100-r19-case2-replay1.json": "6d10122cfd5ccbe871baffa0eae75b10f226a7cf1721ee16875472efcd0c5f08",
    }
    d94 = {
        "summary.json": "b4a8e37518300f9c37d2dda2f3c0a689fdde19d2caefa1072791157a27c53dfd",
        "recovery-journal.json": "ace46bfb18278efcddb6dc6d0cf9e1a893da2ac8c7198dfed604c5b74d93c56d",
        "ray-source-archive/manifest.json": "d510e9f7558d98a0419fdfb4a427f6eea68528cd2eb46064743819961897aaad",
        "samples-finalized.jsonl": "8844e466b94785d83aa2aafd95f6ceeb462ccea828c4fd80fc4e3bf19b98935a",
        "runtime-stage-manifest.json": "5b13831f8d6bb764df93144632fd2fa16db62e38819377bfdac09786f7224d50",
        "global-path.json": "38d4b4da6f45d9444cf709259813c1ea2d5ec9a12f031324cf9e4520f764d5f4",
        "preflight.json": "b5a08f61523be80a12865011548b07c3e7d10416657b50045fd7f93f078b3495",
    }
    # Keep the long D94 hash table separate to make review of every audit explicit.
    d94.update({
        "final-mission-audit-d94-actual-failure-r1.json": "216158ed4af9b791c213e3c225f14ed491a1172bd8b2e0c26cccccf09dcf10a8",
        "dynamic-overtake-audit-d94-actual-failure-r1.json": "37712680c6593f2671021ab14465b36a86c0fb22e0f25069c9fed7718145104f",
        "raw-cdr-source-audit-d94-actual-failure-r1.json": "af5a4909a277db623eef3ece359d85f9dfd7bbd09a936650fd2cfc6e89660b6d",
        "rear-ray-transport-audit-d94-actual-failure-r1.json": "b0fda632a9b4af9d493540163a4f6bcdcbc33d4685f1c69e79c2fca06be989ec",
    })
    return ({R19_ROOT / name: digest for name, digest in r19.items()}
            | {D94_ROOT / name: digest for name, digest in d94.items()})


def validate_preserved() -> list[dict]:
    rows = []
    for path, expected in preserved_hashes().items():
        assert sha256(path) == expected, path
        rows.append(proof(path, digest=expected))
    assert sha256(FIXED_SENSOR) == EXPECTED_FIXED_SENSOR_SHA256
    assert sha256(DDS_PROFILE) == EXPECTED_DDS_SHA256
    for path in (
        WORKSPACE / "ros2_ws/src", WORKSPACE / "config", WORKSPACE / "docs",
        WORKSPACE / "local_data/kcity_mgeo",
        WORKSPACE / "local_data/kcity_hdmap",
        WORKSPACE / "local_data/kcity_routes",
        WORKSPACE / "local_data/map_original",
        WORKSPACE / ".git",
    ):
        assert path.exists(), path
    return rows


def validate_no_runtime_dependency(paths: list[Path]) -> dict:
    needles = [str(root) for root in R19_RAY_ROOTS + D94_RAY_ROOTS]
    needles += [str(R19_ROOT / "bag"), str(R19_ROOT / "samples-stream.jsonl"),
                str(D94_ROOT / "samples-stream.jsonl")]
    roots = [WORKSPACE / "ros2_ws/src", WORKSPACE / "config"]
    references = {}
    for needle in needles:
        result = subprocess.run(
            ["rg", "--files-with-matches", "--fixed-strings", needle, *map(str, roots)],
            text=True, capture_output=True, check=False,
        )
        assert result.returncode in (0, 1), result.stderr
        hits = [line for line in result.stdout.splitlines() if line]
        assert not hits, {needle: hits}
        references[needle] = hits
    return {"search_roots": list(map(str, roots)), "references": references,
            "selected_count": len(paths)}


def validate_not_open(rows: list[dict]) -> None:
    identities = {(row["device"], row["inode"]) for row in rows}
    selected_paths = {row["path"] for row in rows}
    root_strings = (str(R19_ROOT), str(D94_ROOT / "ray-source-archive"))
    for process in Path("/proc").glob("[0-9]*"):
        try:
            for descriptor in (process / "fd").iterdir():
                try:
                    info = descriptor.stat()
                    target = os.readlink(descriptor)
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
                assert (info.st_dev, info.st_ino) not in identities, (
                    f"selected inode open by pid {process.name}: {target}"
                )
                assert target not in selected_paths, (
                    f"selected path open by pid {process.name}: {target}"
                )
            try:
                mappings = (process / "maps").read_text(errors="replace").splitlines()
                command = (process / "cmdline").read_bytes().replace(b"\0", b" ").decode(
                    errors="replace"
                )
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                mappings, command = [], ""
            for line in mappings:
                assert not any(path in line for path in selected_paths), (
                    f"selected path mapped by pid {process.name}: {line}"
                )
            # A currently running reader/recorder naming either trial is not safe
            # even if it has not opened the next selected file yet.
            if process.name != str(os.getpid()):
                assert not any(root in command for root in root_strings), (
                    f"selected trial referenced by pid {process.name}: {command}"
                )
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue


def validate() -> dict:
    authorization = validate_authorization()
    closed = validate_closed_trials()
    completion = validate_r20_completion()
    paths, breakdown = candidate_paths()
    validate_exact_selection(paths)
    preserved = validate_preserved()
    references = validate_no_runtime_dependency(paths)
    selected = [proof(path) for path in paths]
    validate_not_open(selected)
    disk = shutil.disk_usage(WORKSPACE)._asdict()
    return {
        "scope": SCOPE,
        "authorization": authorization,
        "closed_trials": closed,
        "r20_completion": completion,
        "selection": {
            "allowed_roots": [str(R19_ROOT), str(D94_ROOT)],
            "path_list_sha256": EXPECTED_PATH_LIST_SHA256,
            "files": selected,
            "count": len(selected),
            "logical_bytes": sum(row["bytes"] for row in selected),
            "allocated_bytes": sum(row["allocated_bytes"] for row in selected),
            "breakdown": breakdown,
        },
        "preserved": preserved,
        "fixed_sensor_sha256": EXPECTED_FIXED_SENSOR_SHA256,
        "dds_profile_sha256": EXPECTED_DDS_SHA256,
        "current_runtime_dependencies": references,
        "open_fd_mmap_and_cmdline_clear": True,
        "morai_or_ros_process_signals_sent": False,
        "before_disk": disk,
        "validated_ns": time.time_ns(),
    }


def reverify_preserved(value: dict) -> None:
    for row in value["preserved"]:
        assert sha256(Path(row["path"])) == row["sha256"], row["path"]
    assert sha256(FIXED_SENSOR) == value["fixed_sensor_sha256"]
    assert sha256(DDS_PROFILE) == value["dds_profile_sha256"]
    assert sha256(Path(value["r20_completion"]["sealed_comparison"]["path"])) == EXPECTED_R4_SHA256


def fsync_directory(path: Path) -> None:
    descriptor = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def atomic_write_new(path: Path, value: dict) -> None:
    assert not path.exists(), path
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.tmp-{os.getpid()}")
    assert not temporary.exists(), temporary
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
    assert not any(path.exists() for path in (RECEIPT, PREPARED, JOURNAL))
    rows = value["selection"]["files"]
    paths = [Path(row["path"]) for row in rows]
    validate_exact_selection(paths)
    validate_not_open(rows)
    for row in rows:
        current = proof(Path(row["path"]))
        for key in (
            "bytes", "allocated_bytes", "sha256", "device", "inode", "nlink",
            "mtime_ns", "mode",
        ):
            assert current[key] == row[key], (row["path"], key)

    prepared = {
        **value,
        "status": "PREPARED_BEFORE_ANY_UNLINK",
        "final_receipt": str(RECEIPT),
        "per_file_journal": str(JOURNAL),
        "no_file_unlinked_at_this_record": True,
        "prepared_ns": time.time_ns(),
    }
    atomic_write_new(PREPARED, prepared)
    prepared_proof = proof(PREPARED)

    with JOURNAL.open("x", encoding="utf-8") as journal:
        journal.write(json.dumps({
            "status": "PREPARED_JOURNAL_OPENED", "scope": SCOPE,
            "prepared": prepared_proof, "candidate_count": len(rows),
            "created_ns": time.time_ns(),
        }, ensure_ascii=False) + "\n")
        journal.flush(); os.fsync(journal.fileno())
        fsync_directory(JOURNAL.parent)
        for index, row in enumerate(rows, start=1):
            Path(row["path"]).unlink()
            journal.write(json.dumps({
                "status": "EXACT_FILE_UNLINKED", "index": index,
                "total": len(rows), "path": row["path"], "bytes": row["bytes"],
                "allocated_bytes": row["allocated_bytes"], "sha256": row["sha256"],
                "unlinked_ns": time.time_ns(),
            }, ensure_ascii=False) + "\n")
            journal.flush(); os.fsync(journal.fileno())
        journal.write(json.dumps({
            "status": "ALL_EXACT_FILES_UNLINKED", "count": len(rows),
            "completed_ns": time.time_ns(),
        }, ensure_ascii=False) + "\n")
        journal.flush(); os.fsync(journal.fileno())

    for parent in sorted({path.parent for path in paths}, key=str):
        fsync_directory(parent)
    fsync_directory(JOURNAL.parent)
    assert all(not path.exists() for path in paths)
    reverify_preserved(value)
    after = shutil.disk_usage(WORKSPACE)._asdict()
    result = {
        **value,
        "result": "SUCCESS_EXACT_FILES_UNLINKED",
        "deleted_count": len(rows),
        "logical_bytes_removed": value["selection"]["logical_bytes"],
        "allocated_bytes_listed": value["selection"]["allocated_bytes"],
        "after_disk": after,
        "observed_free_bytes_increase": after["free"] - value["before_disk"]["free"],
        "prepared_record": prepared_proof,
        "per_file_journal": proof(JOURNAL),
        "directories_removed": 0,
        "json_yaml_log_source_config_map_model_files_removed": 0,
        "preserved_reverified_after_unlink": True,
        "process_signals_sent": False,
        "completed_ns": time.time_ns(),
    }
    atomic_write_new(RECEIPT, result)
    return result


def printable(value: dict, dry_run: bool) -> dict:
    return {
        "scope": value["scope"],
        "dry_run": dry_run,
        "candidate_count": value["selection"]["count"],
        "logical_bytes": value["selection"]["logical_bytes"],
        "allocated_bytes": value["selection"]["allocated_bytes"],
        "before_free_bytes": value["before_disk"]["free"],
        "projected_free_bytes": (
            value["before_disk"]["free"] + value["selection"]["allocated_bytes"]
        ),
        "r20_selected_tests": value["r20_completion"]["selected_tests"],
        "r20_packages_finished": value["r20_completion"]["packages_finished"],
        "open_fd_mmap_and_cmdline_clear": value["open_fd_mmap_and_cmdline_clear"],
        "preserved_files": len(value["preserved"]),
        "receipt": None if dry_run else str(RECEIPT),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dry-run", action="store_true")
    mode.add_argument("--apply", action="store_true")
    parser.add_argument("--confirm", required=True)
    args = parser.parse_args()
    if args.confirm != CONFIRMATION:
        parser.error(f"--confirm must exactly equal {CONFIRMATION!r}")
    value = validate()
    if args.apply:
        value = apply(value)
    print(json.dumps(printable(value, args.dry_run), ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

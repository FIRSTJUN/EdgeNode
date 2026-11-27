"""Fail-closed verification for the immutable D57 sensor transform proof.

The D57 certificate predates two R20 diagnostic publisher additions and a
two-file R20 duplicate-reference transport optimisation.  The sensor
transform certificate itself must remain unchanged.  A newer adapter is
accepted only when its complete file SHA, its certified predecessor SHA, and
an AST with the named reviewed method or class body removed all match the
independently reviewed transition below.
"""

from __future__ import annotations

import ast
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from typing import Any


WORKSPACE = Path("/workspace")
CERTIFICATE = Path("config/s4_d/fixed_sensor_alignment_evidence_d57.json")
CERTIFICATE_SHA256 = (
    "1d1bf658e31fc0e3f4a522a4c6bfc519b83e9f1d40c9227e145d91fd24556b24")
SENSOR_SNAPSHOT_SHA256 = (
    "d626c84ab53a4991b5a17317abf2b4815f0e3af81c2f857d2dabaabc537eb4f5")
CERTIFIED_COMMIT = "ca5e06742c4b348b13fe4361dd4fae3b3dc4e4b3"

DIAGNOSTIC_ONLY_TRANSITIONS = {
    ("ros2_ws/src/edgenode_dynamic_overtake/edgenode_dynamic_overtake/"
     "cloud_redundancy.py"): {
        "certified_sha256": (
            "5242221bc3ef62cd188dd42cf709bf06a899c10bbb3f8bc0e5148440839d62a9"),
        "current_sha256": (
            "479a24f82be5aa71c616a57a3aa4d0f3b3f510c2e445786ac51646b15bdff168"),
        "certified_git_blob": "416027c9619f26b89e1d3966140e1f6643252f69",
        "class_name": "OriginalSourceLedger",
        "reviewed_class_body": True,
        "canonical_non_diagnostic_ast_sha256": (
            "1e22cb8a3f35dadf3463ea619fee9ee567ab64309db472bf2a2b89ff83b23a59"),
        "reason": (
            "R20 exact primary-reference identity cache and bounded eviction "
            "bookkeeping only; original payload verification, sensor "
            "transform, filter, and source clock are unchanged"),
    },
    ("ros2_ws/src/edgenode_dynamic_overtake/edgenode_dynamic_overtake/"
     "raw_cloud_transport.py"): {
        "certified_sha256": (
            "b99d240d706eb0348487f41d3628cfe82794576645016fca0fbbafa8d1fe6fab"),
        "current_sha256": (
            "cd2d7e4c747ee13a32bd8a331430f6e85530fdf4d22748ee1b342c9c1eb54837"),
        "certified_git_blob": "0cbcb97144a80c1279e3a7e62adc93f5bb90f615",
        "class_name": "RearRawTransportNode",
        "diagnostic_method": "fallback",
        "canonical_non_diagnostic_ast_sha256": (
            "11c0274c1347c43cdc34a3e1439d42cd5f257192a5faaf9996da816ed4e2cd3b"),
        "reason": (
            "R20 duplicate fallback reference verification skip only; "
            "sensor transform, filter, source clock, and published original "
            "payload are unchanged"),
    },
    ("ros2_ws/src/edgenode_dynamic_overtake/edgenode_dynamic_overtake/"
     "main_perception.py"): {
        "certified_sha256": (
            "f3b99c314cd026e05dac6bd0237ee2b2ff9faaade0ba055848fbae9b43d128ad"),
        "current_sha256": (
            "a9143aed18d7da994221467aa4c333289ad7b81493cd99cbd2359e230abc76db"),
        "certified_git_blob": "2e8e016213698d9de4f965b682cbb3185dde2010",
        "class_name": "MainPerceptionNode",
        "diagnostic_method": "runtime",
        "canonical_non_diagnostic_ast_sha256": (
            "ed163063d82de56f5d75fb6295a415dd3b64784da3c0d7c1daf97e51f56e4258"),
        "reason": "R20 bounded-past-pose runtime telemetry only",
    },
    ("ros2_ws/src/edgenode_dynamic_overtake/edgenode_dynamic_overtake/"
     "roof_front_perception.py"): {
        "certified_sha256": (
            "0ed85af6385e6de111a8c252717d10272abbf561b1aa07aba6500a0b03c52e52"),
        "current_sha256": (
            "8aa3e5b190d87a26fb115d530e22cfbd694d6cea3c0ee6d1e9e15ab30f6d43d3"),
        "certified_git_blob": "6a5913041dac76dd6d823c4963c70e05399f2457",
        "class_name": "RoofFrontPerceptionNode",
        "diagnostic_method": "publish_detector_runtime",
        "canonical_non_diagnostic_ast_sha256": (
            "2bc434623b4be11b1cce8a28e4013083a103edc18a66294d9c32672f2672d1df"),
        "reason": "R20 bounded-past-pose runtime telemetry only",
    },
}


def _sha256_bytes(value: bytes) -> str:
    return hashlib.sha256(value).hexdigest()


def _sha256_file(path: Path) -> str:
    return _sha256_bytes(path.read_bytes())


def canonical_without_method_sha256(
        source: bytes, class_name: str, method_name: str) -> str:
    tree = ast.parse(source)
    classes = [node for node in tree.body
               if isinstance(node, ast.ClassDef) and node.name == class_name]
    if len(classes) != 1:
        raise RuntimeError(
            f"exactly one {class_name} class required, found {len(classes)}")
    methods = [node for node in classes[0].body
               if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
               and node.name == method_name]
    if len(methods) != 1:
        raise RuntimeError(
            f"exactly one {class_name}.{method_name} required, "
            f"found {len(methods)}")
    methods[0].body = [ast.Pass()]
    canonical = ast.dump(tree, annotate_fields=True, include_attributes=False)
    return _sha256_bytes(canonical.encode("utf-8"))


def canonical_without_class_sha256(source: bytes, class_name: str) -> str:
    tree = ast.parse(source)
    classes = [node for node in tree.body
               if isinstance(node, ast.ClassDef) and node.name == class_name]
    if len(classes) != 1:
        raise RuntimeError(
            f"exactly one {class_name} class required, found {len(classes)}")
    classes[0].body = [ast.Pass()]
    canonical = ast.dump(tree, annotate_fields=True, include_attributes=False)
    return _sha256_bytes(canonical.encode("utf-8"))


def canonical_reviewed_transition_sha256(
        source: bytes, transition: dict[str, Any]) -> str:
    class_name = str(transition.get("class_name"))
    if transition.get("reviewed_class_body") is True:
        return canonical_without_class_sha256(source, class_name)
    return canonical_without_method_sha256(
        source, class_name, str(transition.get("diagnostic_method")))


def _git_certified_source(root: Path, filename: str,
                          transition: dict[str, Any]) -> bytes:
    expected_blob = transition.get("certified_git_blob")
    if not isinstance(expected_blob, str) or len(expected_blob) != 40:
        raise RuntimeError(f"certified Git blob pin is absent: {filename}")
    resolved = subprocess.run(
        ["git", "-C", str(root), "rev-parse",
         f"{CERTIFIED_COMMIT}:{filename}"],
        check=True, capture_output=True, text=True).stdout.strip()
    if resolved != expected_blob:
        raise RuntimeError(f"certified commit/blob binding changed: {filename}")
    return subprocess.run(
        ["git", "-C", str(root), "cat-file", "blob", expected_blob],
        check=True, capture_output=True).stdout


def verify_fixed_sensor_certificate(
        workspace: Path = WORKSPACE,
        certificate_relative: Path = CERTIFICATE,
        expected_certificate_sha256: str = CERTIFICATE_SHA256,
        expected_sensor_snapshot_sha256: str = SENSOR_SNAPSHOT_SHA256,
        diagnostic_transitions: dict[str, dict[str, Any]] | None = None,
        certified_source_loader: Any = None,
        ) -> dict[str, Any]:
    if sys.version_info[:2] != (3, 10):
        raise RuntimeError("D57 canonical AST guard requires Python 3.10")
    root = Path(workspace).resolve()
    certificate_candidate = root / certificate_relative
    certificate = certificate_candidate.resolve()
    if (certificate_candidate.is_symlink()
            or not certificate.is_relative_to(root)):
        raise RuntimeError("D57 certificate must be a regular in-workspace file")
    if not certificate.is_file():
        raise RuntimeError("D57 certificate is missing")
    certificate_sha256 = _sha256_file(certificate)
    if certificate_sha256 != expected_certificate_sha256:
        raise RuntimeError("D57 certificate bytes changed")
    proof = json.loads(certificate.read_text(encoding="utf-8"))
    if proof.get("qualified") is not True:
        raise RuntimeError("D57 certificate is not qualified")
    if proof.get("sensor_snapshot_sha256") != expected_sensor_snapshot_sha256:
        raise RuntimeError("user-fixed sensor snapshot binding changed")
    transform_files = proof.get("transform_files_sha256")
    if not isinstance(transform_files, dict) or not transform_files:
        raise RuntimeError("D57 transform file map is absent")

    transitions = (DIAGNOSTIC_ONLY_TRANSITIONS if diagnostic_transitions is None
                   else diagnostic_transitions)
    if not set(transitions).issubset(transform_files):
        raise RuntimeError("diagnostic transition is not bound by D57")
    files: dict[str, dict[str, Any]] = {}
    diagnostic_only: list[str] = []
    for filename, certified_sha256 in transform_files.items():
        relative = Path(filename)
        candidate = root / relative
        path = candidate.resolve()
        if (relative.is_absolute() or candidate.is_symlink()
                or not path.is_relative_to(root) or not path.is_file()):
            raise RuntimeError(f"invalid D57 transform path: {filename}")
        actual_sha256 = _sha256_file(path)
        record: dict[str, Any] = {
            "certified_sha256": certified_sha256,
            "actual_sha256": actual_sha256,
            "verification": "EXACT_D57_SHA256",
        }
        if actual_sha256 != certified_sha256:
            transition = transitions.get(filename)
            if not isinstance(transition, dict):
                raise RuntimeError(
                    f"unapproved transform dependency change: {filename}")
            if transition.get("certified_sha256") != certified_sha256:
                raise RuntimeError(
                    f"diagnostic transition predecessor mismatch: {filename}")
            if transition.get("current_sha256") != actual_sha256:
                raise RuntimeError(
                    f"diagnostic transition current SHA mismatch: {filename}")
            canonical_sha256 = canonical_reviewed_transition_sha256(
                path.read_bytes(), transition)
            if canonical_sha256 != transition.get(
                    "canonical_non_diagnostic_ast_sha256"):
                raise RuntimeError(
                    f"non-diagnostic AST changed since D57: {filename}")
            loader = (_git_certified_source if certified_source_loader is None
                      else certified_source_loader)
            certified_source = loader(root, filename, transition)
            if _sha256_bytes(certified_source) != certified_sha256:
                raise RuntimeError(
                    f"certified predecessor blob SHA mismatch: {filename}")
            certified_canonical_sha256 = canonical_reviewed_transition_sha256(
                certified_source, transition)
            if certified_canonical_sha256 != canonical_sha256:
                raise RuntimeError(
                    f"current non-diagnostic AST differs from certified blob: {filename}")
            record.update(
                verification="EXACT_REVIEWED_DIAGNOSTIC_ONLY_TRANSITION",
                class_name=transition["class_name"],
                diagnostic_method=transition.get("diagnostic_method"),
                reviewed_class_body=transition.get(
                    "reviewed_class_body", False),
                canonical_non_diagnostic_ast_sha256=canonical_sha256,
                certified_non_diagnostic_ast_sha256=(
                    certified_canonical_sha256),
                certified_commit=CERTIFIED_COMMIT,
                certified_git_blob=transition["certified_git_blob"],
                reason=transition["reason"],
            )
            diagnostic_only.append(filename)
        files[filename] = record

    if set(diagnostic_only) != set(transitions):
        raise RuntimeError(
            "R20 requires every reviewed non-transform transition")

    return {
        "success": True,
        "certificate": str(certificate),
        "certificate_sha256": certificate_sha256,
        "certificate_unchanged": True,
        "sensor_snapshot_sha256": expected_sensor_snapshot_sha256,
        "sensor_configuration_changed": False,
        "exact_d57_files": len(files) - len(diagnostic_only),
        "reviewed_diagnostic_only_files": diagnostic_only,
        "reviewed_diagnostic_only_count": len(diagnostic_only),
        "non_diagnostic_ast_unchanged": True,
        "certified_commit": CERTIFIED_COMMIT,
        "files": files,
    }

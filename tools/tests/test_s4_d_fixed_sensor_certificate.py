import hashlib
import json
from pathlib import Path

import pytest

from s4_d_fixed_sensor_certificate import (
    canonical_without_method_sha256,
    verify_fixed_sensor_certificate,
)


def digest(value: bytes) -> str:
    return hashlib.sha256(value).hexdigest()


def fixture(tmp_path: Path):
    old = b"class Adapter:\n    def diagnostic(self):\n        return 'old'\n    def transform(self, x):\n        return x + 1\n"
    current = b"class Adapter:\n    def diagnostic(self):\n        return {'new': True}\n    def transform(self, x):\n        return x + 1\n"
    source = tmp_path / "adapter.py"
    source.write_bytes(current)
    proof = {
        "qualified": True,
        "sensor_snapshot_sha256": "sensor",
        "transform_files_sha256": {"adapter.py": digest(old)},
    }
    certificate = tmp_path / "certificate.json"
    certificate.write_text(json.dumps(proof, sort_keys=True), encoding="utf-8")
    transition = {
        "adapter.py": {
            "certified_sha256": digest(old),
            "current_sha256": digest(current),
            "certified_git_blob": "1" * 40,
            "class_name": "Adapter",
            "diagnostic_method": "diagnostic",
            "canonical_non_diagnostic_ast_sha256": (
                canonical_without_method_sha256(current, "Adapter", "diagnostic")),
            "reason": "test diagnostic only",
        }
    }
    return source, certificate, transition, old


def test_real_d57_accepts_only_reviewed_non_transform_transitions():
    receipt = verify_fixed_sensor_certificate()
    assert receipt["success"] is True
    assert receipt["certificate_unchanged"] is True
    assert receipt["sensor_configuration_changed"] is False
    assert receipt["reviewed_diagnostic_only_count"] == 4
    assert receipt["non_diagnostic_ast_unchanged"] is True


def test_known_diagnostic_only_transition_is_accepted(tmp_path):
    _, certificate, transition, old = fixture(tmp_path)
    receipt = verify_fixed_sensor_certificate(
        workspace=tmp_path,
        certificate_relative=certificate.relative_to(tmp_path),
        expected_certificate_sha256=digest(certificate.read_bytes()),
        expected_sensor_snapshot_sha256="sensor",
        diagnostic_transitions=transition,
        certified_source_loader=lambda *_: old,
    )
    assert receipt["reviewed_diagnostic_only_files"] == ["adapter.py"]


def test_non_diagnostic_change_is_rejected(tmp_path):
    source, certificate, transition, old = fixture(tmp_path)
    source.write_text(
        "class Adapter:\n"
        "    def diagnostic(self):\n        return {'new': True}\n"
        "    def transform(self, x):\n        return x + 2\n",
        encoding="utf-8",
    )
    with pytest.raises(RuntimeError, match="current SHA mismatch"):
        verify_fixed_sensor_certificate(
            workspace=tmp_path,
            certificate_relative=certificate.relative_to(tmp_path),
            expected_certificate_sha256=digest(certificate.read_bytes()),
            expected_sensor_snapshot_sha256="sensor",
            diagnostic_transitions=transition,
            certified_source_loader=lambda *_: old,
        )
def test_certificate_change_is_rejected_before_file_checks(tmp_path):
    _, certificate, transition, old = fixture(tmp_path)
    with pytest.raises(RuntimeError, match="certificate bytes changed"):
        verify_fixed_sensor_certificate(
            workspace=tmp_path,
            certificate_relative=certificate.relative_to(tmp_path),
            expected_certificate_sha256="0" * 64,
            expected_sensor_snapshot_sha256="sensor",
            diagnostic_transitions=transition,
            certified_source_loader=lambda *_: old,
        )


def test_transform_symlink_is_rejected(tmp_path):
    source, certificate, transition, old = fixture(tmp_path)
    real_source = tmp_path / "real-adapter.py"
    source.rename(real_source)
    source.symlink_to(real_source.name)
    with pytest.raises(RuntimeError, match="invalid D57 transform path"):
        verify_fixed_sensor_certificate(
            workspace=tmp_path,
            certificate_relative=certificate.relative_to(tmp_path),
            expected_certificate_sha256=digest(certificate.read_bytes()),
            expected_sensor_snapshot_sha256="sensor",
            diagnostic_transitions=transition,
            certified_source_loader=lambda *_: old,
        )


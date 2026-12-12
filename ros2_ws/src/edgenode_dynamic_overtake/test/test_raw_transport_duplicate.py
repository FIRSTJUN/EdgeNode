import json
from types import SimpleNamespace

from edgenode_dynamic_overtake.cloud_redundancy import OriginalSourceLedger
from edgenode_dynamic_overtake.raw_cloud_transport import RearRawTransportNode


NOW = 1_500_000_000


def reference(source=1_000_000_000, *, size=20, digest="a" * 64):
    return {
        "path": "/not-opened-for-a-matching-primary.cdr",
        "source_ns": source,
        "bytes": size,
        "sha256": digest,
    }


class Harness:
    def __init__(self):
        self.ledger = OriginalSourceLedger()
        self.errors = 0
        self.published = []

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=NOW))

    def publish_original(self, value, now, role):
        if self.ledger.admit(value, now, role):
            self.published.append((value, role))


def fallback(node, value):
    RearRawTransportNode.fallback(
        node, SimpleNamespace(data=json.dumps(value, separators=(",", ":"))))


def test_matching_accepted_primary_skips_fallback_file_reopen(monkeypatch):
    node = Harness()
    value = reference()
    assert node.ledger.admit(value, NOW, "primary")

    def unexpected(_):
        raise AssertionError("matching independent metadata must not reopen CDR")

    monkeypatch.setattr(
        "edgenode_dynamic_overtake.cloud_redundancy.verified_original_reference",
        unexpected)
    fallback(node, value)

    assert node.errors == 0
    assert node.ledger.duplicates == 1
    assert node.ledger.accepted == {"primary": 1, "fallback": 0}
    assert node.published == []


def test_fallback_first_and_repeated_fallback_keep_full_verification(monkeypatch):
    node = Harness()
    value = reference()
    verified = []

    def verify(candidate):
        verified.append(candidate)
        return candidate

    monkeypatch.setattr(
        "edgenode_dynamic_overtake.cloud_redundancy.verified_original_reference",
        verify)
    fallback(node, value)
    fallback(node, value)

    assert len(verified) == 2
    assert node.errors == 0
    assert node.ledger.duplicates == 1
    assert node.ledger.accepted == {"primary": 0, "fallback": 1}
    assert node.published == [(value, "fallback")]


def test_primary_mismatch_is_fully_verified_then_fails_closed(monkeypatch):
    node = Harness()
    primary = reference()
    mismatch = reference(size=21, digest="b" * 64)
    assert node.ledger.admit(primary, NOW, "primary")
    verified = []

    def verify(candidate):
        verified.append(candidate)
        return candidate

    monkeypatch.setattr(
        "edgenode_dynamic_overtake.cloud_redundancy.verified_original_reference",
        verify)
    fallback(node, mismatch)

    assert verified == [mismatch]
    assert node.errors == 1
    assert node.ledger.integrity_fault is True
    assert node.ledger.duplicates == 0
    assert node.ledger.accepted == {"primary": 1, "fallback": 0}
    assert node.published == []


def test_missing_primary_uses_verified_fallback_failover(monkeypatch):
    node = Harness()
    value = reference()
    verified = []

    def verify(candidate):
        verified.append(candidate)
        return candidate

    monkeypatch.setattr(
        "edgenode_dynamic_overtake.cloud_redundancy.verified_original_reference",
        verify)
    fallback(node, value)

    assert verified == [value]
    assert node.errors == 0
    assert node.ledger.accepted == {"primary": 0, "fallback": 1}
    assert node.published == [(value, "fallback")]

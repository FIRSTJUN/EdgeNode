"""Independent original-source ingress must fill holes without refreshing data."""
import hashlib,struct
import pytest
from edgenode_dynamic_overtake.cloud_redundancy import OriginalSourceLedger,verified_original_reference

def ref(source,payload=b'whole original CDR'):
    return dict(source_ns=source,bytes=len(payload),sha256=hashlib.sha256(payload).hexdigest())

def test_fallback_fills_primary_hole_but_duplicate_and_late_sources_never_refresh():
    now=100_000_000_000;ledger=OriginalSourceLedger();first=ref(now-400_000_000)
    assert ledger.admit(first,now,'primary')
    assert ledger.admit(ref(now-280_000_000),now,'fallback')
    assert not ledger.admit(first,now,'fallback')
    assert not ledger.admit(ref(now-350_000_000),now,'primary')
    assert ledger.admit(ref(now-100_000_000),now,'primary')
    assert ledger.latest==now-100_000_000 and ledger.accepted=={'primary':2,'fallback':1} and ledger.duplicates==1

def test_conflicting_same_source_latches_no_further_permission():
    now=100_000_000_000;ledger=OriginalSourceLedger();assert ledger.admit(ref(now),now,'primary')
    with pytest.raises(ValueError,match='different bytes'):ledger.admit(ref(now,b'changed'),now,'fallback')
    assert ledger.integrity_fault and not ledger.admit(ref(now+1),now+1,'primary')

def test_both_missing_or_stale_receivers_never_synthesize_fresh_source():
    now=100_000_000_000;ledger=OriginalSourceLedger()
    for role in ('primary','fallback'):
        assert not ledger.admit(ref(now-600_000_001),now,role)
        assert not ledger.admit(ref(now+50_000_001),now,role)
    assert ledger.latest==0 and ledger.accepted=={'primary':0,'fallback':0}

def test_fallback_reference_requires_complete_exact_bytes_and_original_clock(tmp_path,monkeypatch):
    from edgenode_dynamic_overtake import raw_cloud_transport as original
    monkeypatch.setattr(original,'ROOT',tmp_path)
    raw=b'\0\1\0\0'+struct.pack('<iI',100,123)+b'ALL original PointCloud2 payload bytes'
    path=tmp_path/'100000000123.cdr';path.write_bytes(raw)
    value=dict(ref(100_000_000_123,raw),path=str(path))
    assert verified_original_reference(value) is value
    for changed in (dict(value,source_ns=100_000_000_124),dict(value,bytes=len(raw)-1),dict(value,sha256='0'*64)):
        with pytest.raises(ValueError,match='integrity'):verified_original_reference(changed)
    path.write_bytes(raw[:-1])
    with pytest.raises(ValueError,match='integrity'):verified_original_reference(value)

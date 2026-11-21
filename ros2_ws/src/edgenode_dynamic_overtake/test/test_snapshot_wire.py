from copy import deepcopy
import hashlib
import json
from types import SimpleNamespace
import pytest
from edgenode_dynamic_overtake.snapshot_wire import BASIS,MAXIMUM_DECODED_BYTES,encode_snapshot,decode_snapshot,ExactSnapshotPublisher


def frame():
    return json.dumps(dict(status=dict(source_stamp_ns=123456789,frame_seq=18,status_seq=55,published_ns=123456990),points=[[.1234567890123,4.12]]*1000,d_tracking_snapshot=dict(implementation_sha256='same-implementation',tracks=[dict(id=1,covariance=[[.01,0.,0.,0.]]*4,source_ns=123456789)])),separators=(',',':'))


def test_compressed_snapshot_preserves_every_original_byte_and_source_value():
    original=frame();encoded=encode_snapshot(original);raw=json.loads(encoded)
    assert len(encoded)<len(original)/5
    assert raw['decoded_sha256']==hashlib.sha256(original.encode()).hexdigest()
    assert decode_snapshot(encoded,expected=BASIS)==original
    assert json.loads(decode_snapshot(encoded))==json.loads(original)


def test_default_json_is_exact_and_profile_mismatch_rejected():
    original=frame();assert decode_snapshot(original,expected='json')is original
    with pytest.raises(ValueError):decode_snapshot(original,expected=BASIS)
    with pytest.raises(ValueError):decode_snapshot(encode_snapshot(original),expected='json')


@pytest.mark.parametrize('change',[dict(decoded_bytes=0),dict(decoded_bytes=MAXIMUM_DECODED_BYTES+1),dict(decoded_bytes=True),dict(decoded_sha256='wrong'),dict(original_json_zstd_b64='corrupt!')])
def test_corrupt_or_oversized_encoded_snapshot_never_reaches_sensor_admission(change):
    encoded=json.loads(encode_snapshot(frame()));encoded.update(change)
    with pytest.raises((ValueError,KeyError)):decode_snapshot(json.dumps(encoded))


def test_unchanged_decoded_limit_and_publisher_does_not_mutate_original():
    with pytest.raises(ValueError):encode_snapshot('x'*(MAXIMUM_DECODED_BYTES+1))
    rows=[];publisher=ExactSnapshotPublisher(SimpleNamespace(publish=rows.append));message=SimpleNamespace(data=frame());original=deepcopy(message)
    publisher.publish(message);assert message==original
    assert decode_snapshot(rows[0].data)==message.data


@pytest.mark.parametrize('payload',['[]','null','123'])
def test_nonobject_wire_envelope_is_a_value_error_for_existing_stop_contract(payload):
    with pytest.raises(ValueError):decode_snapshot(payload)

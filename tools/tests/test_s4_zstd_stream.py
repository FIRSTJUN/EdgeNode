import hashlib
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from s4_zstd_bytes import compress
from s4_zstd_stream import decode


@pytest.mark.parametrize('size', (131071, 131072, 262144, 262145))
def test_output_buffer_boundary_preserves_all_original_bytes(tmp_path, size):
    data=(bytes(range(256))*((size+255)//256))[:size]
    source=tmp_path/'original'; source.write_bytes(data)
    archive=tmp_path/'frame.zstd'; compress(source,archive)
    target=tmp_path/'restored'
    assert decode(archive,target,maximum_bytes=size)==(hashlib.sha256(data).hexdigest(),size)
    assert target.read_bytes()==data


def test_concatenated_frames_and_truncated_last_frame(tmp_path):
    frames=[]; data=b''
    for i,size in enumerate((131072,262144)):
        source=tmp_path/f'source{i}'; block=bytes([i+1])*size
        source.write_bytes(block); archive=tmp_path/f'frame{i}.zstd'
        compress(source,archive); frames.append(archive.read_bytes()); data+=block
    archive=tmp_path/'joined.zstd'; archive.write_bytes(b''.join(frames))
    target=tmp_path/'restored'
    assert decode(archive,target,maximum_bytes=len(data))[0]==hashlib.sha256(data).hexdigest()
    assert target.read_bytes()==data
    truncated=tmp_path/'truncated.zstd'; truncated.write_bytes(b''.join(frames)[:-1])
    with pytest.raises(ValueError,match='truncated'):
        decode(truncated,tmp_path/'partial',maximum_bytes=len(data))


def test_explicit_size_bound_is_still_enforced(tmp_path):
    source=tmp_path/'original';source.write_bytes(b'x'*131072)
    archive=tmp_path/'frame.zstd';compress(source,archive)
    with pytest.raises(ValueError,match='size bound'):
        decode(archive,tmp_path/'partial',maximum_bytes=131071)

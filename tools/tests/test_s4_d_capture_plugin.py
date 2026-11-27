"""Real installed Humble boundary reproduction and D-only file correction."""
import hashlib
import os
from pathlib import Path
import subprocess
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from s4_d_capture_plugin import environment
from s4_zstd_stream import decode


def harness():
    _,proof=environment(os.environ)
    return str(Path(proof['prefix'])/'bin/d_capture_zstd_contract')


def test_installed_humble_exact_input_multiple_is_reproduced_and_original_survives(tmp_path):
    source=tmp_path/'original.db3';data=b'original source\0'*16384
    assert len(data)%131072==0
    source.write_bytes(data)
    subprocess.run([harness(),'stock',str(source)],check=True,capture_output=True)
    with pytest.raises(ValueError,match='truncated'):
        decode(str(source)+'.zstd',tmp_path/'decoded')
    assert source.read_bytes()==data


def test_d_plugin_finalizes_exact_multiples_and_next_independent_files(tmp_path):
    sources=[]
    for i,size in enumerate((131072,262144,262145,131071)):
        p=tmp_path/f'source{i}.db3'
        p.write_bytes((bytes(range(256))*((size+255)//256))[:size]);sources.append(p)
    subprocess.run([harness(),'fixed',*map(str,sources)],check=True,capture_output=True)
    for i,p in enumerate(sources):
        expected=p.read_bytes();target=tmp_path/f'decoded{i}'
        assert decode(str(p)+'.zstd',target)==(hashlib.sha256(expected).hexdigest(),len(expected))
        assert target.read_bytes()==expected

import hashlib
import json
import sys
from pathlib import Path
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import s4_d_closed_ray_preservation as preservation


def trial(tmp_path,monkeypatch):
    monkeypatch.setattr(preservation,'ROOTS',(tmp_path,))
    root=tmp_path/'closed-d-failure';root.mkdir();(root/'bag').mkdir();(root/'bag/metadata.yaml').write_text('closed')
    (root/'summary.json').write_text(json.dumps(dict(restored=True,final_stop_confirmed=True,rosbag_exit_code=0,error='preserved failure')))
    source=root/'ray-source-archive';source.mkdir();(source/'manifest.json').write_text('{"source_ns":123}')
    (source/'raw.cdr').write_bytes(bytes(range(256))*1000);(source/'ray.bin').write_bytes(b'original\0ray\xff')
    return root,source


def test_every_original_failed_trial_member_roundtrips_and_summary_is_unchanged(tmp_path,monkeypatch):
    root,source=trial(tmp_path,monkeypatch);expected={p.name:p.read_bytes()for p in source.iterdir()};summary=(root/'summary.json').read_bytes()
    result=preservation.archive(root);assert result['complete']
    assert (source/'manifest.json').read_bytes()==expected['manifest.json']
    output=tmp_path/'verified-restore';preservation.restore(root,output)
    assert {p.name:p.read_bytes()for p in output.iterdir()}==expected
    assert (root/'summary.json').read_bytes()==summary


def test_archive_integrity_fault_is_rejected_before_restore_and_unrestored_trial_is_rejected(tmp_path,monkeypatch):
    root,source=trial(tmp_path,monkeypatch);s=json.loads((root/'summary.json').read_text());s['restored']=False;(root/'summary.json').write_text(json.dumps(s))
    with pytest.raises(AssertionError):preservation.archive(root)
    assert (source/'raw.cdr').exists()
    s['restored']=True;(root/'summary.json').write_text(json.dumps(s));preservation.archive(root)
    archive=root/'ray-source-archive.tar.gz';archive.write_bytes(archive.read_bytes()+b'corrupt')
    with pytest.raises(AssertionError):preservation.restore(root,tmp_path/'must-not-exist')
    assert not (tmp_path/'must-not-exist').exists()

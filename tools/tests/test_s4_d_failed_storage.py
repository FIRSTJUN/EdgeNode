"""Protect source evidence on failure, corruption and accidental success scope."""
import hashlib
import json
from pathlib import Path
import sys
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import s4_d_failed_ray_chunks as rays
import s4_closed_bag_preservation as bags
import s4_d_closed_transport_preservation as transport


def fixture(tmp_path,monkeypatch):
    monkeypatch.setattr(rays,'ROOTS',(tmp_path,));monkeypatch.setattr(bags,'ROOTS',(tmp_path,));monkeypatch.setattr(transport,'stopped',lambda:None)
    trial=tmp_path/'failed';(trial/'bag').mkdir(parents=True);(trial/'bag/metadata.yaml').write_text('unchanged metadata')
    (trial/'summary.json').write_text(json.dumps(dict(error='ACK failure; restoration unresolved',rosbag_exit_code=0,rosbag_metadata_present=True,restored=None)))
    (trial/'bag/bag_0.db3').write_bytes(bytes(range(256))*200)
    source=trial/'ray-source-archive';source.mkdir();data={'rays/1.bin':b'original\xffray'*200,'raw/s.cdr':bytes(range(256))*300}
    records=[]
    for name,blob in data.items():
        path=source/name;path.parent.mkdir(parents=True,exist_ok=True);path.write_bytes(blob);records.append(dict(path=name,sha256=hashlib.sha256(blob).hexdigest(),bytes=len(blob)))
    (source/'manifest.json').write_text(json.dumps(dict(files=records,raw_cloud_cdr_files=[],main_raw_cloud_cdr_files=[])))
    return trial,source,data


def test_closed_failed_sources_roundtrip_without_fabricating_restoration(tmp_path,monkeypatch):
    trial,source,data=fixture(tmp_path,monkeypatch);summary=(trial/'summary.json').read_bytes();manifest=(source/'manifest.json').read_bytes();database=(trial/'bag/bag_0.db3').read_bytes()
    assert rays.archive(trial)['complete'];output=tmp_path/'restored-rays';rays.restore(trial,output)
    assert all((output/name).read_bytes()==blob for name,blob in data.items());assert (output/'manifest.json').read_bytes()==manifest
    proof=bags.compress(trial,codec='zstd',closed_failed_only=True);bags.restore(trial,tmp_path/'restored-bag')
    assert (tmp_path/'restored-bag/bag_0.db3').read_bytes()==database
    assert proof['restoration_evidence']['scene_restoration_not_inferred_from_storage_preservation']
    assert (trial/'summary.json').read_bytes()==summary


def test_success_or_missing_closed_bag_metadata_cannot_release_any_source(tmp_path,monkeypatch):
    trial,source,data=fixture(tmp_path,monkeypatch);s=json.loads((trial/'summary.json').read_text());s['success']=True;(trial/'summary.json').write_text(json.dumps(s))
    for archive in (lambda:rays.archive(trial),lambda:bags.compress(trial,closed_failed_only=True)):
        with pytest.raises(AssertionError):archive()
    assert all((source/name).read_bytes()==blob for name,blob in data.items())
    s['success']=False;s['rosbag_exit_code']=None;(trial/'summary.json').write_text(json.dumps(s))
    with pytest.raises(AssertionError):rays.archive(trial)
    with pytest.raises(AssertionError):bags.compress(trial,closed_failed_only=True)
    assert (trial/'bag/bag_0.db3').exists()


def test_manifest_mismatch_keeps_original_and_corrupt_archive_cannot_restore(tmp_path,monkeypatch):
    trial,source,data=fixture(tmp_path,monkeypatch);name=next(iter(data));original=(source/name).read_bytes();(source/name).write_bytes(original+b'changed')
    with pytest.raises(AssertionError):rays.archive(trial)
    assert (source/name).read_bytes()==original+b'changed';(source/name).write_bytes(original);rays.archive(trial)
    proof=json.loads((trial/'lossless-ray-source-chunks.json').read_text());packed=trial/proof['files'][name]['archive'];packed.write_bytes(packed.read_bytes()+b'corrupt')
    with pytest.raises(AssertionError):rays.restore(trial,tmp_path/'bad-restore')


def test_open_source_descriptor_blocks_compression(tmp_path,monkeypatch):
    trial,source,data=fixture(tmp_path,monkeypatch)
    with (source/next(iter(data))).open('rb'):
        with pytest.raises(AssertionError):rays.archive(trial)
    assert all((source/name).exists()for name in data)
    with (trial/'bag/bag_0.db3').open('rb'):
        with pytest.raises(AssertionError):bags.compress(trial,closed_failed_only=True)
    assert (trial/'bag/bag_0.db3').exists()


def nested_fixture(tmp_path,monkeypatch):
    trial,_,_=fixture(tmp_path,monkeypatch);parent=tmp_path/'d100_pending';parent.mkdir()
    target=parent/'random_case';trial.rename(target);return target


def test_nested_d100_requires_explicit_opt_in_and_roundtrip_restores_full_file(tmp_path,monkeypatch):
    trial=nested_fixture(tmp_path,monkeypatch);data=(trial/'bag/bag_0.db3').read_bytes()
    with pytest.raises(AssertionError):bags.compress(trial,closed_failed_only=True)
    result=bags.compress(trial,closed_failed_only=True,include_closed_d_nested=True)
    ledger=json.loads((trial/'bag_0.db3.original-before-lossless.json').read_text())
    assert ledger['original_sha256']==hashlib.sha256(data).hexdigest()
    assert ledger['original_bytes']==len(data) and result['complete']
    bags.restore(trial,tmp_path/'new-restore')
    assert (tmp_path/'new-restore/bag_0.db3').read_bytes()==data


def test_nested_compression_insufficient_space_keeps_original(tmp_path,monkeypatch):
    from types import SimpleNamespace
    trial=nested_fixture(tmp_path,monkeypatch);source=trial/'bag/bag_0.db3';data=source.read_bytes()
    monkeypatch.setattr(bags.shutil,'disk_usage',lambda p:SimpleNamespace(free=0))
    with pytest.raises(AssertionError,match='Insufficient space'):
        bags.compress(trial,closed_failed_only=True,include_closed_d_nested=True)
    assert source.read_bytes()==data and not list((trial/'bag').glob('*.pending'))


def test_nested_roundtrip_failure_cannot_release_original(tmp_path,monkeypatch):
    import io
    trial=nested_fixture(tmp_path,monkeypatch);source=trial/'bag/bag_0.db3';data=source.read_bytes()
    original=bags.gzip.open
    monkeypatch.setattr(bags.gzip,'open',lambda p,mode,**kw:io.BytesIO(b'corrupt')if mode=='rb'else original(p,mode,**kw))
    with pytest.raises(AssertionError):bags.compress(trial,closed_failed_only=True,include_closed_d_nested=True)
    assert source.read_bytes()==data and not(trial/'lossless-bag-preservation.json').exists()


def test_restore_space_shortage_preserves_archive_without_partial_output(tmp_path,monkeypatch):
    from types import SimpleNamespace
    trial,_,_=fixture(tmp_path,monkeypatch)
    bags.compress(trial,closed_failed_only=True)
    archive=trial/'bag/bag_0.db3.gz';expected=archive.read_bytes()
    monkeypatch.setattr(bags.shutil,'disk_usage',lambda p:SimpleNamespace(free=0))
    with pytest.raises(AssertionError,match='Insufficient restore space'):
        bags.restore(trial,tmp_path/'restoration')
    assert archive.read_bytes()==expected and not(tmp_path/'restoration').exists()

"""Complete-byte evidence preservation, scope exclusion and corruption tests."""
import ctypes
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import random
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import s4_d_cas_evidence as cas
import s4_d_failed_archive_cas as repack
import s4_d_closed_ray_preservation as old
from s4_zstd_stream import decode
from s4_native_bag import recorder_environment,preserved_original


def test_new_source_cas_deduplicates_only_identical_complete_bytes_and_restores(tmp_path):
    root=tmp_path/'cas';root.mkdir();data=b'complete original source\0\xff'*5000
    one=cas.put(root,data);two=cas.put(root,data)
    assert one==two and len(list((root/'blobs').iterdir()))==1
    row=dict(one,path='raw/source.cdr',source_ns=123)
    ledger=dict(storage_format=cas.FORMAT,files=[],raw_cloud_cdr_files=[row],main_raw_cloud_cdr_files=[])
    (root/'manifest.json').write_text(json.dumps(ledger));out=tmp_path/'restored';cas.restore(root,out)
    assert (out/row['path']).read_bytes()==data and row['source_ns']==123
    (root/one['blob']).write_bytes(b'corrupt')
    with pytest.raises(ValueError):cas.get(root,one)


def test_stream_decode_is_bounded_truncation_fails_and_existing_output_survives(tmp_path):
    data=bytes(range(256))*2000;source=tmp_path/'source.zstd';source.write_bytes(cas.pack(data))
    target=tmp_path/'decoded'
    assert decode(source,target)==(hashlib.sha256(data).hexdigest(),len(data))
    with pytest.raises(AssertionError):decode(source,target)
    assert target.read_bytes()==data
    with pytest.raises(ValueError):decode(source,tmp_path/'oversize',maximum_bytes=10)
    source.write_bytes(source.read_bytes()[:-4])
    with pytest.raises(ValueError):decode(source,tmp_path/'truncated')


def fixture(tmp_path,monkeypatch,success=False):
    monkeypatch.setattr(repack,'ROOTS',(tmp_path,));monkeypatch.setattr(repack,'stopped',lambda:None)
    trial=tmp_path/'trial';trial.mkdir();(trial/'bag').mkdir();(trial/'bag/metadata.yaml').write_text('closed')
    (trial/'summary.json').write_text(json.dumps(dict(success=success,restored=True,final_stop_confirmed=True,rosbag_exit_code=0)))
    inputs=tmp_path/'input';inputs.mkdir();payload=random.Random(85).randbytes(600000)
    for name in ('one.cdr','two.cdr'):(inputs/name).write_bytes(payload)
    archive=trial/'ray-source-archive.tar.gz'
    with tarfile.open(archive,'x:gz',compresslevel=1)as tar:
        for name in ('one.cdr','two.cdr'):tar.add(inputs/name,arcname=name)
    proof=dict(archive=archive.name,archive_sha256=old.file_digest(archive)[0],archive_bytes=archive.stat().st_size,full_member_round_trip_verified=True,files={name:dict(sha256=hashlib.sha256(payload).hexdigest(),bytes=len(payload))for name in ('one.cdr','two.cdr')})
    (trial/'lossless-ray-source-preservation.json').write_text(json.dumps(proof));return trial,payload,archive.read_bytes()


def test_closed_failed_archive_reconstructs_old_gzip_and_all_original_members(tmp_path,monkeypatch):
    trial,data,original=fixture(tmp_path,monkeypatch);result=repack.repack(trial,True)
    assert result['released']and not(trial/'ray-source-archive.tar.gz').exists()
    target=tmp_path/'exact-old.gz';repack.restore_gzip(trial,target);assert target.read_bytes()==original
    out=tmp_path/'members';old.restore(trial,out)
    assert (out/'one.cdr').read_bytes()==data and(out/'two.cdr').read_bytes()==data


def test_successful_or_open_old_evidence_cannot_be_replaced(tmp_path,monkeypatch):
    trial,data,original=fixture(tmp_path,monkeypatch,True)
    with pytest.raises(ValueError):repack.repack(trial,True)
    assert (trial/'ray-source-archive.tar.gz').read_bytes()==original
    (trial/'summary.json').write_text(json.dumps(dict(success=False,rosbag_exit_code=0)))
    with (trial/'ray-source-archive.tar.gz').open('rb'):
        with pytest.raises(AssertionError):repack.repack(trial,True)


def test_native_removal_hook_requires_original_complete_byte_match_only_in_owned_directory(tmp_path):
    root=tmp_path/'bag';root.mkdir();journal=tmp_path/'journal.jsonl';env,_=recorder_environment(root,journal)
    outside=tmp_path/'outside.db3';outside.write_bytes(b'owned synthetic external test')
    good=root/'good.db3';good.write_bytes(b'original sqlite test bytes'*1000);Path(str(good)+'.zstd').write_bytes(cas.pack(good.read_bytes()))
    bad=root/'bad.db3';bad.write_bytes(b'original remains');Path(str(bad)+'.zstd').write_bytes(cas.pack(b'different'))
    code="import ctypes,sys; c=ctypes.CDLL(None); c.remove.argtypes=[ctypes.c_char_p]; print(c.remove(sys.argv[1].encode()))"
    def remove(path):return subprocess.check_output([sys.executable,'-c',code,str(path)],env=env,text=True).strip()
    assert remove(outside)=='0'and not outside.exists()
    assert remove(good)=='0'and not good.exists()
    assert remove(bad)=='-1'and bad.read_bytes()==b'original remains'
    rows=[json.loads(line)for line in journal.read_text().splitlines()]
    assert [row['success']for row in rows]==[True,False]


def test_rejected_native_archive_keeps_auditable_original_with_exact_journal(tmp_path):
    root=tmp_path/'bag';root.mkdir();original=root/'bag_0.db3'
    data=b'unchanged original SQLite bytes';original.write_bytes(data)
    archive=root/'bag_0.db3.zstd';archive.write_bytes(b'failed archive remains')
    row=dict(archive=archive.name,source_bytes=len(data),source_sha256=hashlib.sha256(data).hexdigest(),success=False)
    journal=tmp_path/'native-sqlite-byte-verification.jsonl';journal.write_text(json.dumps(row)+'\n')
    assert preserved_original(root,archive.name)==original.resolve()
    assert archive.read_bytes()==b'failed archive remains'
    original.write_bytes(data+b'changed')
    with pytest.raises(ValueError,match='full-byte mismatch'):preserved_original(root,archive.name)
    assert preserved_original(root,'missing.db3.zstd') is None
    with pytest.raises(ValueError,match='path'):preserved_original(root,'../bag_0.db3.zstd')

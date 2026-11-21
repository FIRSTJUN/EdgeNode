#!/usr/bin/env python3
"""Byte-verified, per-member compression of CLOSED FAILED D ray/CDR evidence.

Each full source file is round-trip verified and durably indexed before its
redundant representation is released. Completed/successful trials are rejected.
Original summaries and source manifests remain unchanged. No driving processes
or open source descriptors may exist while exchanging representations.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import time
from s4_d_closed_ray_preservation import ROOTS, no_open_files
from s4_d_closed_transport_preservation import stopped
from s4_zstd_bytes import compress, decode


def digest(path):
    h=hashlib.sha256()
    with path.open('rb')as stream:
        while block:=stream.read(4*1024*1024):h.update(block)
    return h.hexdigest(),path.stat().st_size


def save(path,value):
    temporary=path.with_suffix('.json.pending')
    with temporary.open('w')as stream:
        json.dump(value,stream,indent=2);stream.flush();os.fsync(stream.fileno())
    temporary.replace(path)
    descriptor=os.open(path.parent,os.O_DIRECTORY)
    try:os.fsync(descriptor)
    finally:os.close(descriptor)


def archive(trial):
    trial=trial.resolve();assert trial.parent in ROOTS
    summary_path=trial/'summary.json';summary=json.loads(summary_path.read_text())
    assert summary.get('error')and summary.get('success')is not True,'Only failed D trials authorized'
    assert summary.get('rosbag_exit_code')==0 and summary.get('rosbag_metadata_present')and (trial/'bag/metadata.yaml').is_file()
    source=trial/'ray-source-archive';manifest=source/'manifest.json';ledger=json.loads(manifest.read_text());expected={}
    for key in ('files','raw_cloud_cdr_files','main_raw_cloud_cdr_files'):
        for row in ledger.get(key,[]):
            name=row['path'];path=source/name
            assert path.resolve().is_relative_to(source.resolve())and not path.is_symlink()
            assert name not in expected;expected[name]=dict(sha256=row['sha256'],bytes=row['bytes'])
    assert expected;stopped();no_open_files(source)
    directory=trial/'ray-source-chunks';receipt=trial/'lossless-ray-source-chunks.json'
    if receipt.exists():
        proof=json.loads(receipt.read_text());assert proof['summary_sha256']==digest(summary_path)[0]and proof['manifest_sha256']==digest(manifest)[0]
    else:
        directory.mkdir(exist_ok=False)
        proof=dict(scope='USER_AUTHORIZED_CLOSED_FAILED_D_RAY_CDR_FULL_PER_MEMBER_SHA_ROUND_TRIP',summary_sha256=digest(summary_path)[0],manifest_sha256=digest(manifest)[0],expected_files=expected,files={},complete=False,restore_command=f'python3 /workspace/tools/s4_d_failed_ray_chunks.py restore {trial} --output /workspace/local_data/NEW_EMPTY_RAY_RESTORE_DIRECTORY')
        save(receipt,proof)
    for name,wanted in expected.items():
        path=source/name
        if name in proof['files']:
            row=proof['files'][name];packed=trial/row['archive'];assert digest(packed)==(row['archive_sha256'],row['archive_bytes']);assert decode(packed,expected_size=wanted['bytes'])==(wanted['sha256'],wanted['bytes'])
        else:
            assert digest(path)==(wanted['sha256'],wanted['bytes'])
            packed=directory/(hashlib.sha256(name.encode()).hexdigest()+'.zst');pending=packed.with_suffix('.zst.pending');assert not packed.exists()and not pending.exists()
            assert compress(path,pending)==(wanted['sha256'],wanted['bytes'])
            assert decode(pending,expected_size=wanted['bytes'])==(wanted['sha256'],wanted['bytes'])
            pending.rename(packed)
            with packed.open('rb')as stream:os.fsync(stream.fileno())
            sha,size=digest(packed);proof['files'][name]=dict(archive=str(packed.relative_to(trial)),archive_sha256=sha,archive_bytes=size,original_sha256=wanted['sha256'],original_bytes=wanted['bytes'],full_round_trip_verified=True)
            save(receipt,proof)
        if path.exists():
            assert digest(path)==(wanted['sha256'],wanted['bytes']);path.unlink()
    assert set(proof['files'])==set(expected);assert digest(summary_path)[0]==proof['summary_sha256']and digest(manifest)[0]==proof['manifest_sha256'];stopped();no_open_files(source)
    proof.update(complete=True,utc_ns=time.time_ns());save(receipt,proof)
    return dict(complete=True,files=len(expected),original_bytes=sum(x['bytes']for x in expected.values()),archive_bytes=sum(x['archive_bytes']for x in proof['files'].values()),free_bytes=shutil.disk_usage(trial).free,receipt=str(receipt))


def restore(trial,output):
    assert not output.exists();proof=json.loads((trial/'lossless-ray-source-chunks.json').read_text());assert proof['complete']
    assert digest(trial/'ray-source-archive/manifest.json')[0]==proof['manifest_sha256'];output.mkdir(parents=True)
    shutil.copyfile(trial/'ray-source-archive/manifest.json',output/'manifest.json')
    for name,row in proof['files'].items():
        destination=output/name;assert destination.resolve().is_relative_to(output.resolve());destination.parent.mkdir(parents=True,exist_ok=True);packed=trial/row['archive'];assert digest(packed)==(row['archive_sha256'],row['archive_bytes']);assert decode(packed,destination,expected_size=row['original_bytes'])==(row['original_sha256'],row['original_bytes'])
    return dict(restored=str(output),all_original_bytes_verified=True,files=len(proof['files']))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('action',choices=('archive','restore'));parser.add_argument('trial',type=Path);parser.add_argument('--output',type=Path);args=parser.parse_args()
    if args.action=='restore':assert args.output is not None
    print(json.dumps(archive(args.trial)if args.action=='archive'else restore(args.trial,args.output)),flush=True)

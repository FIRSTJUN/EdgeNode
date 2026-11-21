#!/usr/bin/env python3
"""Losslessly preserve CLOSED, restored D ray/CDR evidence; sealed A/B/C untouched."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import tarfile
import time

ROOTS=(Path('/workspace/local_data/s4_d_fixed_sensor_20261120'),
       Path('/workspace/local_data/s4_d_dynamic_overtake_20261119'))


def digest(stream):
    h=hashlib.sha256();size=0
    while block:=stream.read(4*1024*1024):h.update(block);size+=len(block)
    return h.hexdigest(),size


def file_digest(path):
    with path.open('rb') as stream:return digest(stream)


def closed(trial):
    assert trial.parent in ROOTS
    summary=trial/'summary.json';value=json.loads(summary.read_text())
    assert value.get('restored') is True and value.get('final_stop_confirmed') is True
    assert value.get('rosbag_exit_code')==0 and (trial/'bag/metadata.yaml').exists()
    return summary


def no_open_files(directory):
    prefix=str(directory)+'/'
    for process in Path('/proc').glob('[0-9]*/fd'):
        try:
            for fd in process.iterdir():
                try:target=os.readlink(fd)
                except (FileNotFoundError,PermissionError):continue
                assert not target.startswith(prefix),('Closed evidence still open',str(fd),target)
        except (FileNotFoundError,PermissionError):continue


def archive(trial):
    summary=closed(trial);source=trial/'ray-source-archive';no_open_files(source)
    target=trial/'ray-source-archive.tar.gz';receipt=trial/'lossless-ray-source-preservation.json'
    assert source.is_dir() and (source/'manifest.json').exists() and not target.exists() and not receipt.exists()
    paths=sorted(p for p in source.rglob('*')if p.is_file())
    assert paths and all(not p.is_symlink() for p in paths)
    records={str(p.relative_to(source)):dict(zip(('sha256','bytes'),file_digest(p))) for p in paths}
    with tarfile.open(target,'x:gz',compresslevel=1)as tar:
        for path in paths:tar.add(path,arcname=str(path.relative_to(source)),recursive=False)
    seen=set()
    with tarfile.open(target,'r:gz')as tar:
        for member in tar:
            assert member.isfile() and member.name in records
            expected=records[member.name]
            assert digest(tar.extractfile(member))==(expected['sha256'],expected['bytes'])
            seen.add(member.name)
    assert seen==set(records);closed(trial);no_open_files(source)
    for name,expected in records.items():assert file_digest(source/name)==(expected['sha256'],expected['bytes'])
    proof=dict(scope='CLOSED_D_RAY_AND_ORIGINAL_CDR_COMPLETE_BYTE_ROUNDTRIP_NO_SOURCE_MESSAGE_OR_FAILED_DATA_DISCARDED',
        utc_ns=time.time_ns(),original_summary_sha256=file_digest(summary)[0],archive=target.name,
        archive_sha256=file_digest(target)[0],archive_bytes=target.stat().st_size,
        original_bytes=sum(x['bytes'] for x in records.values()),files=records,
        full_member_round_trip_verified=True,redundant_plaintext_released=False,
        restore_command=f'python3 /workspace/tools/s4_d_closed_ray_preservation.py restore {trial} --output /workspace/local_data/NEW_RAY_RESTORE_DIRECTORY')
    receipt.write_text(json.dumps(proof,indent=2))
    with receipt.open('rb')as stream:os.fsync(stream.fileno())
    # Keep the original ledger in place for discovery. Every binary member
    # survives in the verified archive and is restored on explicit audit use.
    for path in paths:
        if path!=source/'manifest.json':path.unlink()
    for directory in sorted((p for p in source.rglob('*')if p.is_dir()),key=lambda p:len(p.parts),reverse=True):directory.rmdir()
    proof['redundant_plaintext_released']=True;receipt.write_text(json.dumps(proof,indent=2))
    return dict(receipt=str(receipt),original_bytes=proof['original_bytes'],archive_bytes=proof['archive_bytes'],complete=True)


def restore(trial,output):
    proof=json.loads((trial/'lossless-ray-source-preservation.json').read_text())
    assert proof['full_member_round_trip_verified'] and not output.exists()
    target=trial/proof['archive']
    if not target.exists()and(trial/'failed-ray-archive-cas/recipe.json').exists():
        from s4_d_failed_archive_cas import restore_members
        return restore_members(trial,output)
    assert file_digest(target)[0]==proof['archive_sha256']
    output.mkdir(parents=True);seen=set()
    with tarfile.open(target,'r:gz')as tar:
        for member in tar:
            assert member.isfile() and member.name in proof['files']
            path=output/member.name;assert path.resolve().is_relative_to(output.resolve())
            path.parent.mkdir(parents=True,exist_ok=True)
            with path.open('xb')as stream:
                import shutil
                shutil.copyfileobj(tar.extractfile(member),stream,4*1024*1024)
            expected=proof['files'][member.name];assert file_digest(path)==(expected['sha256'],expected['bytes']);seen.add(member.name)
    assert seen==set(proof['files']);return dict(restored=str(output),all_original_member_bytes_verified=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('action',choices=('archive','restore'));parser.add_argument('trial',type=Path);parser.add_argument('--output',type=Path);args=parser.parse_args()
    result=archive(args.trial.resolve())if args.action=='archive' else restore(args.trial.resolve(),args.output)
    print(json.dumps(result),flush=True)


if __name__=='__main__':main()

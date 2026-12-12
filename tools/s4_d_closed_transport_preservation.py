#!/usr/bin/env python3
"""Preserve stopped D transport scratch as byte-verified compressed archives.

Trial bags and permanent evidence are never changed. Each original member is
fully round-trip hashed before its redundant scratch representation is removed.
"""
import argparse,hashlib,json,os,tarfile,time
from pathlib import Path

ROOTS=(Path('/tmp/edgenode_d_ray_frames'),Path('/tmp/edgenode_d_raw_clouds'),Path('/tmp/edgenode_d_main_clouds'))

def digest(stream):
    h=hashlib.sha256();size=0
    while block:=stream.read(4*1024*1024):h.update(block);size+=len(block)
    return h.hexdigest(),size

def file_digest(path):
    with path.open('rb') as stream:return digest(stream)

def stopped():
    for process in Path('/proc').glob('[0-9]*/cmdline'):
        try:args=process.read_bytes().split(b'\0')
        except (FileNotFoundError,PermissionError):continue
        # Exact executable names; this tool and shell command text do not match.
        assert not any(Path(os.fsdecode(a)).name in ('rear_sensing_node','rear_raw_transport_node','dynamic_planning_node','cloud_coordinator_node','s4_d_ray_archive.py') for a in args if a),str(process)

def archive(directory,output):
    assert directory.parent in ROOTS and directory.is_dir()
    assert len(directory.name)==32 and all(c in '0123456789abcdef' for c in directory.name)
    stopped();output.mkdir(parents=True,exist_ok=True)
    label=directory.parent.name+'-'+directory.name
    target=output/(label+'.tar.gz');receipt=output/(label+'.json')
    assert not target.exists() and not receipt.exists()
    files=sorted(directory.iterdir());assert files and all(p.is_file() and not p.is_symlink() and p.suffix in ('.bin','.cdr') for p in files)
    records={p.name:dict(sha256=file_digest(p)[0],bytes=p.stat().st_size) for p in files}
    with tarfile.open(target,'x:gz',compresslevel=1) as tar:
        for path in files:tar.add(path,arcname=path.name,recursive=False)
    verified=set()
    with tarfile.open(target,'r:gz') as tar:
        for member in tar:
            assert member.isfile() and member.name in records
            expected=records[member.name]
            assert digest(tar.extractfile(member))==(expected['sha256'],expected['bytes'])
            verified.add(member.name)
    assert verified==set(records)
    stopped()
    for path in files:assert file_digest(path)==(records[path.name]['sha256'],records[path.name]['bytes'])
    proof=dict(scope='CLOSED_D_TRANSPORT_SCRATCH_FULL_BYTE_ROUND_TRIP_NO_TRIAL_EVIDENCE_CHANGED',original_directory=str(directory),archive=str(target),archive_sha256=file_digest(target)[0],archive_bytes=target.stat().st_size,files=records,full_round_trip_verified=True,utc_ns=time.time_ns(),scratch_released=False)
    receipt.write_text(json.dumps(proof,indent=2))
    with receipt.open('rb') as stream:os.fsync(stream.fileno())
    for path in files:path.unlink()
    directory.rmdir();proof['scratch_released']=True;receipt.write_text(json.dumps(proof,indent=2))
    return dict(receipt=str(receipt),original_bytes=sum(r['bytes'] for r in records.values()),archive_bytes=proof['archive_bytes'])

def restore(receipt,output):
    proof=json.loads(receipt.read_text());assert proof['full_round_trip_verified'] and not output.exists()
    source=Path(proof['archive']);assert file_digest(source)[0]==proof['archive_sha256']
    output.mkdir(parents=True);seen=set()
    with tarfile.open(source,'r:gz') as tar:
        for member in tar:
            assert member.isfile() and member.name in proof['files'] and Path(member.name).name==member.name
            with (output/member.name).open('xb') as stream:
                import shutil
                shutil.copyfileobj(tar.extractfile(member),stream,4*1024*1024)
            expected=proof['files'][member.name]
            assert file_digest(output/member.name)==(expected['sha256'],expected['bytes']);seen.add(member.name)
    assert seen==set(proof['files'])
    return dict(restored=str(output),full_bytes_verified=True)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('action',choices=('archive','restore'));p.add_argument('source',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    print(json.dumps(archive(a.source,a.output) if a.action=='archive' else restore(a.source,a.output)))
if __name__=='__main__':main()

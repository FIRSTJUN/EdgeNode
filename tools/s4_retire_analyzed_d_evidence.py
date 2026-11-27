#!/usr/bin/env python3
"""Explicit manifest retirement of analyzed D prototypes, user approved2026-11-23.

Only direct, pre-D78 trials in the fixed sensor experiment root are eligible.
All JSON, reports, samples, source snapshots and every D100 original survive.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import stat
import time

ROOT=Path('/workspace/local_data/s4_d_fixed_sensor_20261120')
KINDS={'bag','ray-source-archive','ray-source-chunks','failed-ray-archive-cas','failed-ray-chunks'}
SUFFIXES=('.db3','.db3.gz','.db3.zst','.db3.zstd','.bin','.cdr','.gz','.zst','.zstd')
SCOPE='EXPLICIT_ANALYZED_PRE_D78_BINARY_DATA_DELETE_ALL_D100_AND_RESULTS_RETAINED'


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path,value):
    with path.open('x')as f:
        json.dump(value,f,ensure_ascii=False,indent=2);f.flush();os.fsync(f.fileno())


def trial_path(name):
    m=re.fullmatch(r'd(\d+)(?:r\d+)?_[a-zA-Z0-9_]+',name)
    if not m or not 30<=int(m[1])<78:raise ValueError('Protected or invalid trial')
    p=ROOT/name
    if not p.is_dir()or p.is_symlink()or p.resolve()!=p:raise ValueError('Noncanonical trial')
    return p


def allowed(path,trial):
    if path.is_symlink()or not path.is_file()or path.resolve()!=path:return False
    rel=path.relative_to(trial)
    return (rel.parts[0]in KINDS and path.name.endswith(SUFFIXES)
            or rel.parts==('ray-source-archive.tar.gz',))


def proof(path):return dict(path=str(path),sha256=sha(path),bytes=path.stat().st_size)


def closed(trial):
    value=json.loads((trial/'summary.json').read_text())
    assert value.get('restored')is True and value.get('final_stop_confirmed')is True
    assert value.get('rosbag_exit_code')==0 and (trial/'bag/metadata.yaml').is_file()
    assert value.get('success')is True or value.get('error')
    assert any('audit'in f.name or 'analysis'in f.name for f in trial.glob('*.json'))


def unused(trials,rows):
    identities={(r['device'],r['inode'])for r in rows};prefixes=tuple(str(p)+'/'for p in trials)
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            for fd in (proc/'fd').iterdir():
                try:
                    target=os.readlink(fd);info=fd.stat()
                    assert not target.startswith(prefixes),'Trial file still in use: '+target
                    assert (info.st_dev,info.st_ino)not in identities,'Source inode still in use'
                except (FileNotFoundError,PermissionError):continue
            for line in (proc/'maps').read_text().splitlines():
                assert not any(' '+prefix in line for prefix in prefixes),'Trial mapping still in use'
        except (FileNotFoundError,PermissionError,ProcessLookupError):continue


def plan(selection,authorization,output):
    consent=json.loads(authorization.read_text())
    assert consent['used_data_delete_allowed']and not consent['unresolved_unique_data_delete_allowed']
    from s4_d_closed_transport_preservation import stopped
    stopped();rows=[];trials=[]
    for entry in json.loads(selection.read_text())['trials']:
        p=trial_path(entry['name']);closed(p);assert entry['analysis_complete_reason']
        report=Path(entry['report']);assert report.is_relative_to(Path('/workspace/docs'))
        retained=[proof(f)for f in sorted(p.rglob('*.json'))if f.is_file()and not f.is_symlink()]
        retained.extend([proof(p/'bag/metadata.yaml'),proof(report)])
        selected=[]
        for f in sorted(p.rglob('*')):
            if not allowed(f,p):continue
            s=f.stat();r=dict(path=str(f),trial=str(p),bytes=s.st_size,allocated_bytes=s.st_blocks*512,
                device=s.st_dev,inode=s.st_ino,mtime_ns=s.st_mtime_ns)
            selected.append(r);rows.append(r)
        assert selected
        trials.append(dict(path=str(p),analysis_complete_reason=entry['analysis_complete_reason'],retained=retained))
    unused([Path(t['path'])for t in trials],rows)
    result=dict(scope=SCOPE,authorization=proof(authorization),selection=proof(selection),
        trials=trials,files=rows,allocated_bytes=sum(r['allocated_bytes']for r in rows),
        logical_bytes=sum(r['bytes']for r in rows),before_disk=shutil.disk_usage(ROOT)._asdict(),created_ns=time.time_ns())
    write(output,result);return result


def apply(plan_path,receipt):
    assert not receipt.exists();p=json.loads(plan_path.read_text());assert p['scope']==SCOPE
    for item in [p['authorization'],p['selection']]:assert sha(Path(item['path']))==item['sha256']
    from s4_d_closed_transport_preservation import stopped
    stopped()
    for t in p['trials']:
        trial=trial_path(Path(t['path']).name);assert str(trial)==t['path'];closed(trial)
        for item in t['retained']:assert sha(Path(item['path']))==item['sha256']
    for r in p['files']:
        f=Path(r['path']);assert allowed(f,Path(r['trial']))
        s=f.stat();assert stat.S_ISREG(s.st_mode)
        assert (s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns)==(r['device'],r['inode'],r['bytes'],r['mtime_ns'])
    unused([Path(t['path'])for t in p['trials']],p['files']);before=shutil.disk_usage(ROOT)._asdict()
    for t in p['trials']:
        marker=dict(scope=SCOPE,raw_data_available=False,plan=str(plan_path),plan_sha256=sha(plan_path),
            receipt=str(receipt),all_results_and_sources_retained=True,direct_original_replay_available=False)
        write(Path(t['path'])/'RAW_DATA_RETIRED.json',marker)
        write(Path(t['path'])/'bag/RAW_DATA_RETIRED.json',marker)
    journal=receipt.with_suffix('.deleted.jsonl')
    with journal.open('x')as f:
        for row in p['files']:
            f.write(json.dumps(row)+'\n');f.flush();os.fsync(f.fileno());Path(row['path']).unlink()
    for t in p['trials']:
        for item in t['retained']:assert sha(Path(item['path']))==item['sha256']
    after=shutil.disk_usage(ROOT)._asdict();result=dict(scope=SCOPE,plan=str(plan_path),plan_sha256=sha(plan_path),
        deleted_files=len(p['files']),trials=len(p['trials']),logical_bytes_removed=p['logical_bytes'],
        allocated_bytes_listed=p['allocated_bytes'],before_disk=before,after_disk=after,
        observed_free_bytes_increase=after['free']-before['free'],all_listed_files_absent=all(not Path(r['path']).exists()for r in p['files']),
        all_retained_json_metadata_and_reports_reverified=True,all_d100_originals_retained=True,journal=str(journal),completed_ns=time.time_ns())
    write(receipt,result);return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('action',choices=['plan','apply'])
    parser.add_argument('--selection',type=Path);parser.add_argument('--authorization',type=Path)
    parser.add_argument('--plan',type=Path,required=True);parser.add_argument('--receipt',type=Path)
    a=parser.parse_args();r=plan(a.selection,a.authorization,a.plan)if a.action=='plan'else apply(a.plan,a.receipt)
    print(json.dumps({k:v for k,v in r.items()if k not in ('files','trials')},ensure_ascii=False,indent=2))

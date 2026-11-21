#!/usr/bin/env python3
"""Explicitly retire used v61/A/B/C ROS bags under the user's 2026-11-22 policy.

No compression or restoration claim: raw data is permanently removed. Code,
maps, profiles, summaries, audit metrics, build/tests and metadata are retained.
Unresolved D data and every unlisted path are excluded.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import stat
import subprocess
import time

ROOT=Path('/workspace')
BASELINES={
    's4_final_completion_20261118':('final-v61-package','29eef7ed2eb04d592521367b9ca90aaa004763b0'),
    's4_a_scurve_20261119':('final-a-package','fc81ffbebbd10b088f0250c96bb410b0db73a96d'),
    's4_b_static20_20261119':('final-b-package','000045f489f5c7045fcd9ce0247e0dde52a45dc6'),
    's4_c_dynamic_tracking_20261119':('final-c-package','0d5437697b1e906b840ce4b3ec54e34816b270fd'),
}
SUFFIXES=('.db3','.db3.gz','.db3.zst','.db3.zstd','.mcap','.mcap.gz','.mcap.zst','.mcap.zstd','.db3-wal','.db3-shm')
REPORTS={'s4_final_completion_20261118':'s4_static_final_completion.md',
         's4_a_scurve_20261119':'s4_a_scurve.md',
         's4_b_static20_20261119':'s4_b_static20.md',
         's4_c_dynamic_tracking_20261119':'s4_c_dynamic_tracking.md'}


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path,value):
    with path.open('x')as stream:json.dump(value,stream,indent=2);stream.flush();os.fsync(stream.fileno())


def retained(path):return dict(path=str(path.relative_to(ROOT)),sha256=sha(path),bytes=path.stat().st_size)


def outcome(trial):
    path=trial/'summary.json'
    if not path.exists()and trial.name.endswith('-control-detail'):
        path=trial.with_name(trial.name.removesuffix('-control-detail'))/'summary.json'
    if not path.exists():raise ValueError('No terminal trial summary: '+str(trial))
    value=json.loads(path.read_text())
    if value.get('rosbag_exit_code')!=0:raise ValueError('Bag was not closed normally: '+str(trial))
    if value.get('success')is not True and not value.get('error'):raise ValueError('No final success/failure outcome: '+str(trial))
    return path,value


def no_open_sources(files):
    paths={str(Path(row['path']).resolve())for row in files}
    for process in Path('/proc').glob('[0-9]*/fd'):
        try:
            for fd in process.iterdir():
                try:target=os.readlink(fd)
                except (FileNotFoundError,PermissionError):continue
                if target in paths:raise ValueError('Listed source is in use: '+str(fd))
        except (FileNotFoundError,PermissionError):continue


def plan(output):
    if output.exists():raise FileExistsError(output)
    records=[];trials=[];excluded=[];baselines=[]
    for name,(package,commit)in BASELINES.items():
        root=ROOT/'local_data'/name;receipt=root/package/'commit-receipt.json'
        completion=json.loads(receipt.read_text())
        if commit not in completion.values():raise ValueError('Completion commit receipt mismatch')
        subprocess.run(['git','merge-base','--is-ancestor',commit,'HEAD'],cwd=ROOT,check=True)
        baselines.append(dict(root=str(root),commit=commit,completion=retained(receipt),
                              final_report=retained(ROOT/'docs'/REPORTS[name]),
                              evidence_index=retained(root/package/'evidence-index.json')))
        for metadata in sorted(root.rglob('metadata.yaml')):
            bag=metadata.parent
            if bag.name!='bag'or bag.is_symlink():continue
            try:summary,value=outcome(bag.parent)
            except ValueError as error:excluded.append(dict(bag=str(bag),reason=str(error)));continue
            selected=[]
            for path in sorted(bag.iterdir()):
                if not path.name.endswith(SUFFIXES):continue
                if path.is_symlink()or not path.is_file()or not path.resolve().is_relative_to(root.resolve()):raise ValueError('Unexpected source path: '+str(path))
                info=path.stat();row=dict(path=str(path),root=str(root),bag=str(bag),bytes=info.st_size,allocated_bytes=info.st_blocks*512,device=info.st_dev,inode=info.st_ino,mtime_ns=info.st_mtime_ns,category='COMPLETED_BASELINE_CLOSED_ROSBAG_DATA')
                selected.append(row);records.append(row)
            if selected:trials.append(dict(bag=str(bag),summary=retained(summary),metadata=retained(metadata),final_outcome='SUCCESS'if value.get('success')else'FAILED_WITH_TERMINAL_ERROR',analysis_basis='Completed phase commit and final package; later validated corrections retained; no incomplete process uses source',raw_files=len(selected)))
    no_open_sources(records)
    result=dict(scope='USER_EXPLICIT_DELETE_USED_V61_A_B_C_BAGS_SUCCESS_AND_FAILURE_NO_D_SOURCE',created_utc_ns=time.time_ns(),before_disk=shutil.disk_usage(ROOT)._asdict(),baselines=baselines,trials=trials,files=records,excluded=excluded,bytes_listed=sum(row['bytes']for row in records),permanently_unreplayable_after_apply=True,preserved='All code/config/map/model/resource, final JSON/JSONL/audits/metrics, test/build, metadata and completion commits')
    write(output,result);return result


def apply(plan_path,receipt):
    if receipt.exists():raise FileExistsError(receipt)
    value=json.loads(plan_path.read_text())
    if value['scope']!='USER_EXPLICIT_DELETE_USED_V61_A_B_C_BAGS_SUCCESS_AND_FAILURE_NO_D_SOURCE':raise ValueError('Invalid retirement plan scope')
    for baseline in value['baselines']:
        name=Path(baseline['root']).name
        if name not in BASELINES or Path(baseline['root'])!=ROOT/'local_data'/name or baseline['commit']!=BASELINES[name][1]:raise ValueError('Unapproved baseline root')
        p=ROOT/baseline['completion']['path']
        if sha(p)!=baseline['completion']['sha256']:raise ValueError('Completion receipt changed')
        for key in ('final_report','evidence_index'):
            record=baseline[key]
            if sha(ROOT/record['path'])!=record['sha256']:raise ValueError('Final results/report changed')
    for trial in value['trials']:
        for key in ('summary','metadata'):
            record=trial[key]
            if sha(ROOT/record['path'])!=record['sha256']:raise ValueError('Terminal evidence changed')
    for row in value['files']:
        path=Path(row['path']);root=Path(row['root'])
        if root.name not in BASELINES or root!=ROOT/'local_data'/root.name or path.parent!=Path(row['bag'])or path.parent.name!='bag'or not path.name.endswith(SUFFIXES)or path.is_symlink()or not path.resolve().is_relative_to(root.resolve()):raise ValueError('Unapproved deletion path')
        info=path.stat()
        if not stat.S_ISREG(info.st_mode)or(info.st_dev,info.st_ino,info.st_size,info.st_mtime_ns)!=(row['device'],row['inode'],row['bytes'],row['mtime_ns']):raise ValueError('Source changed after listing')
    no_open_sources(value['files']);journal=receipt.with_suffix('.deleted.jsonl');deleted=0
    for trial in value['trials']:
        marker=Path(trial['bag'])/'RAW_DATA_RETIRED.json'
        write(marker,dict(policy='USER_2026_11_22_USED_EXPERIMENT_RAW_DATA_DELETION',plan=str(plan_path),plan_sha256=sha(plan_path),receipt=str(receipt),utc_ns=time.time_ns(),raw_data_available=False,metadata_and_final_results_retained=True,no_direct_bag_replay_or_raw_reverification_possible=True))
    with journal.open('x')as stream:
        for row in value['files']:
            # Persist the exact authorized path and size BEFORE removal.
            stream.write(json.dumps(dict(path=row['path'],bytes=row['bytes'],inode=row['inode']))+'\n');stream.flush();os.fsync(stream.fileno())
            Path(row['path']).unlink();deleted+=1
    after=shutil.disk_usage(ROOT)._asdict();result=dict(scope=value['scope'],plan=str(plan_path),plan_sha256=sha(plan_path),utc_ns=time.time_ns(),deleted_files=deleted,logical_bytes_removed=value['bytes_listed'],before_disk=value['before_disk'],after_disk=after,observed_free_bytes_increase=after['free']-value['before_disk']['free'],all_listed_files_absent=all(not Path(row['path']).exists()for row in value['files']),retained_reports_and_completion_receipts_verified=True,raw_data_available=False,journal=str(journal))
    write(receipt,result);return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('action',choices=('plan','apply'));p.add_argument('--plan',type=Path,required=True);p.add_argument('--receipt',type=Path);a=p.parse_args();result=plan(a.plan)if a.action=='plan'else apply(a.plan,a.receipt);print(json.dumps({k:v for k,v in result.items()if k not in ('files','trials','baselines')},indent=2))

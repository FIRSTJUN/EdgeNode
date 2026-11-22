#!/usr/bin/env python3
"""완료 v61 이전 정적 S4 bag만 명시 목록으로 실제 삭제한다."""
import argparse
import json
import os
from pathlib import Path
import shutil
import stat
import subprocess
import time
from s4_retire_completed_evidence import ROOT, SUFFIXES, sha, retained, write, no_open_sources, outcome

LEGACY = {
    's4_followup_20261118', 's4_integrated_lattice_20261117',
    's4_live_validation_20261117', 's4_resume_20261117_2128',
    's4_static_integrated_validation_20261118',
}
COMMIT = '29eef7ed2eb04d592521367b9ca90aaa004763b0'
SCOPE = '사용 완료된 v61 이전 정적 S4 bag 실제 삭제, 미해결 D 및 실행 리소스 제외'


def validate_source(row):
    path, root = Path(row['path']), Path(row['root'])
    if (root.name not in LEGACY or root != ROOT/'local_data'/root.name
            or root.is_symlink() or path.is_symlink()
            or path.parent != Path(row['bag']) or path.parent.name != 'bag'
            or not path.name.endswith(SUFFIXES)
            or not path.resolve().is_relative_to(root.resolve())):
        raise ValueError('승인된 이전 정적 실험 bag 경로가 아님: '+str(path))
    info=path.stat()
    if (not stat.S_ISREG(info.st_mode) or
            (info.st_dev,info.st_ino,info.st_size,info.st_mtime_ns) !=
            (row['device'],row['inode'],row['bytes'],row['mtime_ns'])):
        raise ValueError('목록 작성 뒤 원본이 변경됨: '+str(path))


def plan(output):
    if output.exists():raise FileExistsError(output)
    completion=ROOT/'local_data/s4_final_completion_20261118/final-v61-package/commit-receipt.json'
    assert COMMIT in json.loads(completion.read_text()).values()
    subprocess.run(['git','merge-base','--is-ancestor',COMMIT,'HEAD'],cwd=ROOT,check=True)
    references=[completion,ROOT/'docs/s4_static_final_completion.md',
                ROOT/'local_data/s4_final_completion_20261118/final-v61-package/evidence-index.json']
    files=[];trials=[];excluded=[]
    for name in sorted(LEGACY):
        root=ROOT/'local_data'/name
        assert root.is_dir() and not root.is_symlink()
        for metadata in sorted(root.rglob('metadata.yaml')):
            bag=metadata.parent
            if bag.name!='bag' or bag.is_symlink():
                if any(p.name.endswith(SUFFIXES)for p in bag.iterdir()):
                    excluded.append(dict(bag=str(bag),reason='명시적으로 허용된 bag 디렉터리 구조 밖의 자료, 별도 종료 근거 확인 전 보호'))
                continue
            selected=[p for p in sorted(bag.iterdir())if p.name.endswith(SUFFIXES)]
            if not selected:continue
            try:summary,value=outcome(bag.parent)
            except ValueError as error:
                excluded.append(dict(bag=str(bag),reason=str(error)));continue
            rows=[]
            for path in selected:
                info=path.stat();row=dict(path=str(path),root=str(root),bag=str(bag),
                    bytes=info.st_size,device=info.st_dev,inode=info.st_ino,mtime_ns=info.st_mtime_ns)
                validate_source(row);rows.append(row)
            files.extend(rows)
            trials.append(dict(bag=str(bag),summary=retained(summary),metadata=retained(metadata),
                outcome='성공'if value.get('success')else'종료된 실패',
                completed_analysis_basis='후속 v61 실제 검증 완료와 완료 커밋 보존. 현재 D 원인 분석은 별도 D 원본 사용. 이전 정적 원시 bag은 실행 입력이 아님.',
                file_count=len(rows)))
    no_open_sources(files)
    result=dict(scope=SCOPE,created_utc_ns=time.time_ns(),completion_commit=COMMIT,
        preserved_references=[retained(p)for p in references],before_disk=shutil.disk_usage(ROOT)._asdict(),
        files=files,trials=trials,excluded=excluded,bytes_listed=sum(v['bytes']for v in files),
        deletion_effect='적용 후 해당 원본의 직접 bag 재생·원본 재검증 불가능. 결과 JSON·로그·코드·지도·설정·모델 보존.')
    write(output,result);return result


def apply(plan_path,receipt):
    if receipt.exists():raise FileExistsError(receipt)
    value=json.loads(plan_path.read_text())
    assert value['scope']==SCOPE and value['completion_commit']==COMMIT
    for record in value['preserved_references']:
        assert sha(ROOT/record['path'])==record['sha256'],'완료 근거 변경'
    for trial in value['trials']:
        for key in ('summary','metadata'):
            record=trial[key];assert sha(ROOT/record['path'])==record['sha256'],'종료·판정 근거 변경'
    for row in value['files']:validate_source(row)
    no_open_sources(value['files']);before=shutil.disk_usage(ROOT)._asdict()
    for trial in value['trials']:
        write(Path(trial['bag'])/'RAW_DATA_RETIRED.json',dict(policy='사용자 2026-11-22 사용 완료 실험 원본 삭제',
            plan=str(plan_path),plan_sha256=sha(plan_path),receipt=str(receipt),raw_data_available=False,
            metadata_and_final_results_retained=True,no_direct_bag_replay_or_raw_reverification_possible=True))
    journal=receipt.with_suffix('.deleted.jsonl')
    with journal.open('x')as stream:
        for row in value['files']:
            stream.write(json.dumps(row)+'\n');stream.flush();os.fsync(stream.fileno())
            Path(row['path']).unlink()
    after=shutil.disk_usage(ROOT)._asdict();result=dict(scope=SCOPE,utc_ns=time.time_ns(),
        plan=str(plan_path),plan_sha256=sha(plan_path),journal=str(journal),deleted_files=len(value['files']),
        deleted_bags=len(value['trials']),logical_bytes_removed=value['bytes_listed'],before_disk=before,
        after_disk=after,observed_free_bytes_increase=after['free']-before['free'],
        all_listed_files_absent=all(not Path(v['path']).exists()for v in value['files']),
        final_results_retained=True,raw_data_available=False)
    write(receipt,result);return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('action',choices=('plan','apply'))
    parser.add_argument('--plan',type=Path,required=True);parser.add_argument('--receipt',type=Path)
    args=parser.parse_args();value=plan(args.plan)if args.action=='plan'else apply(args.plan,args.receipt)
    print(json.dumps({k:v for k,v in value.items()if k not in ('files','trials')},ensure_ascii=False,indent=2))

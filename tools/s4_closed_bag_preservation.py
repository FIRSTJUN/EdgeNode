#!/usr/bin/env python3
"""Losslessly preserve closed S4 experiment bags, with verified restore.

Only SQLite's byte representation changes. Metadata, summaries, raw messages,
source snapshots and logs remain. A full gzip round trip SHA256 match is
required before exchanging the uncompressed representation for the archive.
Completed v61/A/B/C packages are outside the permitted root.
"""
import argparse,gzip,hashlib,json,os,shutil,time,math
from pathlib import Path

ROOT=Path('/workspace/local_data/s4_d_dynamic_overtake_20261119')
ROOTS=(ROOT,Path('/workspace/local_data/s4_d_fixed_sensor_20261120'))
LEGACY_ROOTS=tuple(Path('/workspace/local_data',name) for name in
    ('s4_followup_20261118','s4_static_integrated_validation_20261118',
     's4_integrated_lattice_20261117','s4_live_validation_20261117'))
def digest(stream):
    h=hashlib.sha256();size=0
    while block:=stream.read(4*1024*1024):h.update(block);size+=len(block)
    return h.hexdigest(),size
def file_digest(filename):
    with filename.open('rb') as stream:return digest(stream)
def source_files_unused(files):
    targets={str(p.resolve()) for p in files}
    for proc in Path('/proc').glob('[0-9]*/fd'):
        try:
            for descriptor in proc.iterdir():
                try:target=os.readlink(descriptor)
                except (FileNotFoundError,PermissionError):continue
                assert target not in targets,('bag still open',str(descriptor),target)
        except (FileNotFoundError,PermissionError):continue

def compress(trial,codec='gzip',restoration_receipt=None,include_closed_d_success=False,include_closed_d_calibration=False,include_closed_legacy_s4=False,closed_failed_only=False,include_closed_d_nested=False):
    trial=trial.resolve();assert trial.is_dir()
    legacy=any(trial.is_relative_to(root) and trial!=root for root in LEGACY_ROOTS)
    nested=bool(include_closed_d_nested and closed_failed_only and any(
        trial.is_relative_to(root) and len(trial.relative_to(root).parts)==2
        and trial.parent.name.startswith('d100_') for root in ROOTS))
    assert trial.parent in ROOTS or include_closed_legacy_s4 and legacy or nested
    summary=json.loads((trial/'summary.json').read_text())
    if closed_failed_only:
        assert not legacy and (trial.parent in ROOTS or nested)
        assert summary.get('error') and summary.get('success') is not True,'Only closed failed D evidence authorized'
        from s4_d_closed_transport_preservation import stopped
        stopped()
    stationary=bool(include_closed_d_calibration
        and trial.parent==ROOTS[1]
        and summary.get('scope')=='STATIONARY_EXTRINSIC_DATA_COLLECTION_NOT_DRIVING_QUALIFICATION')
    assert not summary.get('success') or include_closed_d_success or stationary
    restoration_evidence=dict(summary_sha256=file_digest(trial/'summary.json')[0],summary_restored=summary.get('restored'))
    if stationary:
        assert all(summary.get(k) is False for k in ('ego_motion_enabled_by_tool','sensor_mutation_by_tool','ego_relocation_by_tool'))
        assert summary.get('stop_confirmed') and summary.get('original_inventory_restored') and summary.get('runtime_files_unchanged')
        assert summary['original_ego_position_error_m']<.05 and not summary['final_parameters']['enable_drive']
        final=summary['final_runtime'];values=final['values'];assert final['ctrl_publishers']==1
        assert values['/ego_vehicle_status']['speed_kmh']<=.15 and values['/ctrl_cmd']['accel']==0. and values['/ctrl_cmd']['brake']>=.6
        before=summary['actors_before']['states'];after=summary['actors_after']['states']
        assert sorted(x['actor_info']['id']['value'] for x in before)==sorted(x['actor_info']['id']['value'] for x in after)
        restoration_evidence.update(stationary_no_motion_or_relocation=True,original_inventory_restored=True,original_summary_unchanged=True)
    elif closed_failed_only:
        restoration_evidence.update(closed_failed_only=True,all_d_runtime_writers_stopped=True,original_failed_summary_unchanged=True,scene_restoration_not_inferred_from_storage_preservation=True)
    elif not summary.get('restored'):
        # One historical observer/RPC failure recovered in a separate, already
        # recorded physical recovery. Never rewrite its original failed summary.
        assert trial.name=='d35_fixed_start5_npc30_pass20' and trial.parent==ROOTS[1]
        required=trial.parent/'d35-failed-trial-restoration-receipt-r1.json'
        assert restoration_receipt is not None and restoration_receipt.resolve()==required
        recovered=json.loads(required.read_text())
        assert recovered['scope']=='EXPLICIT_RECOVERY_OF_FAILED_D35_TRIAL_ORIGINAL_SUMMARY_UNCHANGED'
        assert recovered['success'] and recovered['restored'] and not recovered['final_parameters']['enable_drive']
        final=recovered['final'];values=final['values'];assert final['ctrl_publishers']==1
        assert values['/ego_vehicle_status']['speed_kmh']<=.15 and values['/ctrl_cmd']['accel']==0. and values['/ctrl_cmd']['brake']>=.6
        assert all(row['status']=='STATUS_CODE_SUCCESS' for row in recovered['cleanup'])
        before=summary['actors_before_first_service']['states'];after=recovered['actors_after']['states']
        assert sorted(x['actor_info']['id']['value'] for x in before)==sorted(x['actor_info']['id']['value'] for x in after)
        ego=next(x for x in after if x['actor_info']['id']['value']=='Ego')['transform'];original=summary['ego_before']['transform']
        assert math.hypot(ego['location']['x']-original['location']['x'],ego['location']['y']-original['location']['y'])<.05
        assert abs((ego['rotation']['z']-original['rotation']['z']+180)%360-180)<.02
        restoration_evidence.update(separate_receipt=str(required),separate_receipt_sha256=file_digest(required)[0],original_failed_summary_unchanged=True)
    assert summary.get('rosbag_exit_code')==0 and summary.get('rosbag_metadata_present')
    bag=trial/'bag';assert (bag/'metadata.yaml').exists()
    receipt=trial/'lossless-bag-preservation.json';assert not receipt.exists()
    files=sorted(bag.glob('*.db3'));assert files
    assert bag.resolve()==bag and all(p.resolve()==p and p.is_file() and not p.is_symlink()for p in files)
    # No writer may have any source SQLite file open.
    source_files_unused(files)
    records=[]
    for original in files:
        archived=original.with_suffix('.db3.zst' if codec=='zstd' else '.db3.gz');pending=archived.with_suffix(archived.suffix+'.pending');assert not archived.exists() and not pending.exists()
        identity=original.stat()
        if nested:
            # Admit even an incompressible file plus a2.5GiB cleanup reserve.
            assert shutil.disk_usage(trial).free>=identity.st_size+64*1024**2+round(2.5*1024**3),'Insufficient space; original retained'
        before,size=file_digest(original)
        if nested:
            ledger=trial/(original.name+'.original-before-lossless.json');assert not ledger.exists()
            with ledger.open('x')as stream:
                json.dump(dict(original=str(original),original_sha256=before,original_bytes=size,
                    user_authorization='2026-11-23 explicit unresolved D lossless representation replacement',
                    source_inode=identity.st_ino,source_mtime_ns=identity.st_mtime_ns,archive=str(archived),utc_ns=time.time_ns()),stream,indent=2)
                stream.flush();os.fsync(stream.fileno())
        if codec=='zstd':
            from s4_zstd_bytes import compress as encode,decode
            assert encode(original,pending)==(before,size)
            after,decoded_size=decode(pending,expected_size=size)
        else:
            with original.open('rb') as source,gzip.open(pending,'wb',compresslevel=1) as destination:shutil.copyfileobj(source,destination,4*1024*1024)
            with gzip.open(pending,'rb') as stream:after,decoded_size=digest(stream)
        assert (after,decoded_size)==(before,size)
        with pending.open('rb')as stream:os.fsync(stream.fileno())
        assert file_digest(original)==(before,size),'Original changed; no source released'
        current=original.stat();assert (current.st_ino,current.st_size,current.st_mtime_ns)==(identity.st_ino,identity.st_size,identity.st_mtime_ns)
        source_files_unused(files)
        archived_sha,archived_size=file_digest(pending);pending.rename(archived)
        record=dict(original=str(original.relative_to(trial)),original_sha256=before,original_bytes=size,archive=str(archived.relative_to(trial)),archive_sha256=archived_sha,archive_bytes=archived_size,codec=codec,full_round_trip_verified=True)
        records.append(record)
        # Save the proof before releasing duplicate byte-for-byte data.
        scope='LOSSLESS_REPRESENTATION_OF_CLOSED_'+('LEGACY_S4' if legacy else 'D')+'_BAGS_NO_MESSAGE_DATA_REMOVED'
        receipt.write_text(json.dumps(dict(scope=scope,original_summary_success=summary.get('success'),original_verification=summary.get('verification'),restoration_evidence=restoration_evidence,files=records,restore_command=f'python3 /workspace/tools/s4_closed_bag_preservation.py restore {trial} --output /workspace/local_data/RESTORE_TO_A_NEW_DIRECTORY',complete=False),indent=2))
        with receipt.open('rb')as stream:os.fsync(stream.fileno())
        directory=os.open(str(bag),os.O_RDONLY|os.O_DIRECTORY)
        try:os.fsync(directory)
        finally:os.close(directory)
        original.unlink()
    data=json.loads(receipt.read_text());data.update(complete=True,completed_utc_ns=time.time_ns());receipt.write_text(json.dumps(data,indent=2))
    return data
def restore(trial,output):
    assert not output.exists();receipt=json.loads((trial/'lossless-bag-preservation.json').read_text());assert receipt['complete']
    disk_parent=output.parent
    while not disk_parent.exists():disk_parent=disk_parent.parent
    required=sum(row['original_bytes']for row in receipt['files'])+round(2.5*1024**3)
    assert shutil.disk_usage(disk_parent).free>=required,'Insufficient restore space; archive retained and no output created'
    output.mkdir(parents=True);shutil.copyfile(trial/'bag/metadata.yaml',output/'metadata.yaml')
    for row in receipt['files']:
        archive=trial/row['archive'];assert file_digest(archive)==(row['archive_sha256'],row['archive_bytes'])
        destination=output/Path(row['original']).name
        if row.get('codec')=='zstd':
            from s4_zstd_bytes import decode
            assert decode(archive,destination,expected_size=row['original_bytes'])==(row['original_sha256'],row['original_bytes'])
        else:
            with gzip.open(archive,'rb') as source,destination.open('xb') as stream:shutil.copyfileobj(source,stream,4*1024*1024)
        assert file_digest(destination)==(row['original_sha256'],row['original_bytes'])
    return dict(restored=str(output),byte_identical_to_original=True)
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('action',choices=('compress','restore'));p.add_argument('trial',type=Path);p.add_argument('--output',type=Path);p.add_argument('--codec',choices=('gzip','zstd'),default='gzip');p.add_argument('--restoration-receipt',type=Path);p.add_argument('--include-closed-d-success','--include-closed-success',action='store_true',help='Explicitly include restored prototype successes; completed v61/A/B/C roots remain excluded');p.add_argument('--include-closed-d-calibration',action='store_true',help='Include closed D stationary calibration with no-motion and restored-inventory evidence; all original SHA and byte proofs remain required');p.add_argument('--include-closed-legacy-s4',action='store_true',help='Explicitly allow older closed S4 experiment roots only; sealed v61/A/B/C result roots remain excluded');p.add_argument('--closed-failed-only',action='store_true',help='User-authorized closed failed D only; all D runtime writers must be stopped; never infer scene restoration')
    p.add_argument('--include-closed-d-nested',action='store_true',help='2026-11-23 explicit approval: closed failed trials directly inside a D100 experiment; full SHA/size verification and original preservation on failure required')
    a=p.parse_args()
    if a.action=='restore':assert a.output is not None
    print(json.dumps(compress(a.trial,a.codec,a.restoration_receipt,a.include_closed_d_success,a.include_closed_d_calibration,a.include_closed_legacy_s4,a.closed_failed_only,a.include_closed_d_nested) if a.action=='compress' else restore(a.trial,a.output),indent=2))
if __name__=='__main__':main()

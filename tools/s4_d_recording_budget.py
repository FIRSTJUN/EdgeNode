"""Conservative disk admission from closed records of the same D capture format."""
import json
from pathlib import Path
import shutil
import time

import yaml


def estimate(measured_rates,maximum_motion_s,*,closing_s=30.,factor=1.5,reserve_bytes=round(2.5*1024**3)):
    assert measured_rates and all(rate>0 for rate in measured_rates)
    assert maximum_motion_s>0 and closing_s>=0 and factor>=1. and reserve_bytes>0
    rate=max(measured_rates);capture_s=maximum_motion_s+closing_s
    estimate_bytes=round(rate*capture_s*factor)
    return dict(maximum_measured_closed_bytes_per_s=rate,maximum_motion_s=maximum_motion_s,
        closing_allowance_s=closing_s,capture_seconds_budget=capture_s,storage_variability_factor=factor,
        estimated_recording_bytes=estimate_bytes,stop_and_close_reserve_bytes=reserve_bytes,
        required_initial_free_bytes=max(8*1024**3,estimate_bytes+reserve_bytes))


def record(references,maximum_motion_s,output):
    assert not output.exists();rows=[]
    for directory in references:
        directory=Path(directory)
        assert directory.is_relative_to(Path('/workspace/local_data/s4_d_fixed_sensor_20261120'))
        summary=json.loads((directory/'summary.json').read_text())
        assert summary['rosbag_exit_code']==0 and summary.get('restored')and summary.get('final_stop_confirmed')
        assert summary.get('evidence_format')=='native_compact'
        assert summary.get('native_bag_full_byte_verification',{}).get('success')
        metadata=yaml.safe_load((directory/'bag/metadata.yaml').read_text())['rosbag2_bagfile_information']
        assert metadata.get('compression_format')=='edgenode_d_zstd'
        seconds=metadata['duration']['nanoseconds']/1e9;assert seconds>0
        # Include closed ray/CDR archives and finalized sample copies, since
        # their space is part of a complete audited trial as well as the bag.
        size=sum(p.stat().st_size for p in directory.rglob('*')if p.is_file()and not p.is_symlink())
        rows.append(dict(trial=str(directory),all_retained_trial_bytes=size,
            actual_bag_duration_s=seconds,complete_capture_bytes_per_s=size/seconds))
    proof=estimate([r['complete_capture_bytes_per_s']for r in rows],maximum_motion_s)
    free=shutil.disk_usage('/workspace').free
    proof.update(scope='STORAGE_ONLY_NO_SENSOR_CLOCK_OR_DRIVING_SAFETY_CHANGE',references=rows,
        available_bytes=free,admitted=free>=proof['required_initial_free_bytes'],
        estimated_free_after_capture_bytes=free-proof['estimated_recording_bytes'],created_ns=time.time_ns())
    output.write_text(json.dumps(proof,indent=2));return proof

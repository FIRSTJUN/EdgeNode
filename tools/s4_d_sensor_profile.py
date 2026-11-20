#!/usr/bin/env python3
"""Read-only audit of USER-LOCKED sensors; never install/load old profiles."""
import argparse,hashlib,json
from pathlib import Path
FIXED_SHA256='d626c84ab53a4991b5a17317abf2b4815f0e3af81c2f857d2dabaabc537eb4f5'
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--sensor-save-dir',type=Path,default=Path.home()/'Desktop/MoraiLauncher_Lin/MoraiLauncher_Lin_Data/SaveFile/Sensor/26.R1.H3',help='If present, verify the current host Sonata file; no files are copied or loaded')
    a=p.parse_args();snapshot=Path(__file__).resolve().parents[1]/'config/s4_d/user_fixed_sensors_20261120.json'
    assert hashlib.sha256(snapshot.read_bytes()).hexdigest()==FIXED_SHA256
    host=a.sensor_save_dir/'SensorInfo_2020_Hyundai_Sonata.json';verified=False
    if host.exists():
        assert hashlib.sha256(host.read_bytes()).hexdigest()==FIXED_SHA256,'Saved sensor configuration changed; stop and investigate, never reload an old profile'
        verified=True
    print(json.dumps(dict(sensor_configuration_locked=True,sensor_mutation_supported=False,files_written=0,fixed_snapshot=str(snapshot),sha256=FIXED_SHA256,host_saved_configuration_verified=verified,active_runtime_requires_raw_reception_and_calibration_validation=True,legacy_2_20m_profiles='HISTORICAL_ONLY_DO_NOT_LOAD'),indent=2))
if __name__=='__main__':main()

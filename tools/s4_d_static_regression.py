#!/usr/bin/env python3
"""Run the preserved B static observer on a pinned, existing D stack.

No launch or parameter mode switch is performed. The B tool owns scene setup,
actual driving, stop and restoration. D/C source and profiles are pinned around
that complete execution; no SDK truth is forwarded to Planning.
"""
import hashlib
import importlib
import json
import pathlib
import subprocess
import sys
import tarfile
import time
from s4_stage_trial import capture


def d_capture():
    result=capture()
    for name in ('edgenode_dynamic_tracking','edgenode_dynamic_overtake'):
        root=pathlib.Path(importlib.import_module(name).__file__).parent
        result['modules'][name]=dict(module_path=str(root),files={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(root.iterdir()) if p.suffix in ('.py','.cpp','.so')})
    result['d_profiles']={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(pathlib.Path('/workspace/config/s4_d').glob('*.yaml'))}
    return result


def main():
    from edgenode_dynamic_overtake.provenance import implementation_sha256
    from morai_drive import Monitor,rclpy
    from std_msgs.msg import String
    args=sys.argv[1:]
    if args and args[0]=='--':args=args[1:]
    output=pathlib.Path(args[args.index('--output')+1]);assert not output.exists()
    fingerprint=implementation_sha256()
    rclpy.init();observer=Monitor(reliable_supervision=True)
    observer.create_subscription(String,'/planning/phase_d_runtime',lambda m:observer.receive('/planning/phase_d_runtime',m),1)
    try:
        deadline=time.monotonic()+30.
        while time.monotonic()<deadline:
            observer.spin(.1)
            if observer.fresh() and observer.stopped() and observer.values.get('/planning/phase_d_runtime',{}).get('implementation_sha256')==fingerprint:break
        else:raise RuntimeError('Existing D stack not stopped/source ready')
        assert not observer.parameters()['enable_drive'] and observer.count_publishers('/ctrl_cmd')==1
        assert observer.values['/planning/s4_sensor_state']['ready']
        admission=observer.snapshot()
    finally:observer.destroy_node();rclpy.shutdown()
    before=d_capture();manifest=output.parent/(output.name+'-d-static-runtime-admission.json');assert not manifest.exists()
    manifest.write_text(json.dumps(dict(implementation_sha256=fingerprint,admission=admission,before=before),indent=2))
    code=subprocess.run([sys.executable,'/workspace/tools/s4_stage_trial.py','--stage','B','--',*args]).returncode
    after=d_capture();unchanged=before['modules']==after['modules'] and before['d_profiles']==after['d_profiles'] and fingerprint==implementation_sha256()
    receipt=dict(phase='D_STATIC_REGRESSION_WITH_PRESERVED_B_OBSERVER',implementation_sha256=fingerprint,runtime_files_unchanged=unchanged,before=before,after=after,trial_exit=code,actor_truth_to_planning=False)
    if output.exists():
        (output/'runtime-d-static-regression-manifest.json').write_text(json.dumps(receipt,indent=2))
        with tarfile.open(output/'runtime-d-static-source.tar.gz','x:gz') as archive:
            for name in ('edgenode_dynamic_tracking','edgenode_dynamic_overtake'):
                for filename in before['modules'][name]['files']:archive.add(filename,arcname=name+'/'+pathlib.Path(filename).name)
            for filename in before['d_profiles']:archive.add(filename,arcname='config/s4_d/'+pathlib.Path(filename).name)
    assert unchanged,'D/C runtime or profile changed during static actual regression'
    return code


if __name__=='__main__':raise SystemExit(main())

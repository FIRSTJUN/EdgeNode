"""Build a content-addressed D recorder plugin; never edit system ROS."""
import hashlib
import json
from pathlib import Path
import subprocess

FORMAT='edgenode_d_zstd'


def environment(original):
    source=Path(__file__).with_name('s4_d_capture_zstd')
    hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(source.iterdir()) if p.is_file()}
    identity=hashlib.sha256(json.dumps(hashes,sort_keys=True).encode()).hexdigest()
    root=Path('/workspace/local_data/s4_d_capture_native_builds')/('frame-finalization-'+identity)
    root.mkdir(exist_ok=True,parents=True);prefix=root/'install';receipt=root/'build.json'
    commands=[['cmake','-S',str(source),'-B',str(root/'build'),
        '-DCMAKE_BUILD_TYPE=Release','-DCMAKE_INSTALL_PREFIX='+str(prefix),
        '-DPython3_EXECUTABLE=/usr/bin/python3','-DPYTHON_EXECUTABLE=/usr/bin/python3'],
        ['cmake','--build',str(root/'build'),'--parallel','2'],
        ['cmake','--install',str(root/'build')]]
    env=dict(original)
    if not receipt.exists():
        with (root/'build.log').open('w') as log:
            for command in commands:subprocess.run(command,env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
        binary=prefix/'lib/libedgenode_d_capture_zstd.so'
        receipt.write_text(json.dumps(dict(format=FORMAT,compression_level=1,source_hashes=hashes,
            binary=str(binary),binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
            prefix=str(prefix),commands=commands,system_ros_changed=False),indent=2))
    proof=json.loads(receipt.read_text())
    if proof['source_hashes']!=hashes or hashlib.sha256(Path(proof['binary']).read_bytes()).hexdigest()!=proof['binary_sha256']:
        raise ValueError('D capture plugin identity changed')
    env['AMENT_PREFIX_PATH']=str(prefix)+(':'+env['AMENT_PREFIX_PATH'] if env.get('AMENT_PREFIX_PATH') else '')
    return env,proof

import hashlib,json,importlib.util
from pathlib import Path
from functools import lru_cache
@lru_cache(maxsize=1)
def _loaded_manifest():
    files={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(Path(__file__).parent.glob('*.py'))}
    source=Path(__file__).resolve().with_name('_radius_native.cpp');spec=importlib.util.find_spec('edgenode_dynamic_overtake._radius_native')
    if source.exists():files['native_radius_source']=hashlib.sha256(source.read_bytes()).hexdigest()
    if spec is not None and spec.origin:files['native_radius_binary']=hashlib.sha256(Path(spec.origin).read_bytes()).hexdigest()
    bounds=Path(__file__).resolve().with_name('_bounds_native.cpp')
    bounds_spec=importlib.util.find_spec('edgenode_dynamic_overtake._bounds_native')
    if bounds.exists():files['native_bounds_source']=hashlib.sha256(bounds.read_bytes()).hexdigest()
    if bounds_spec is not None and bounds_spec.origin:files['native_bounds_binary']=hashlib.sha256(Path(bounds_spec.origin).read_bytes()).hexdigest()
    ground=Path(__file__).resolve().with_name('_ground_native.cpp')
    ground_spec=importlib.util.find_spec('edgenode_dynamic_overtake._ground_native')
    if ground.exists():files['native_ground_source']=hashlib.sha256(ground.read_bytes()).hexdigest()
    if ground_spec is not None and ground_spec.origin:files['native_ground_binary']=hashlib.sha256(Path(ground_spec.origin).read_bytes()).hexdigest()
    return files
def manifest():return dict(_loaded_manifest())
@lru_cache(maxsize=1)
def implementation_sha256():return hashlib.sha256(json.dumps(manifest(),sort_keys=True).encode()).hexdigest()

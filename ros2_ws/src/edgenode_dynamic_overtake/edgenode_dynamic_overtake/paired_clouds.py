"""D-only coordination of unchanged complete front LiDAR source messages.

Both detectors receive the same physical epoch before either advances. This
changes scheduling, not points, sensor clocks, transforms, or safety limits.
"""
import hashlib,json,time,uuid
from pathlib import Path
from collections import deque
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from .raw_cloud_transport import source_stamp

MAIN_ROOT=Path('/tmp/edgenode_d_main_clouds')

class MainCloudFiles:
    def __init__(self):
        self.directory=MAIN_ROOT/uuid.uuid4().hex;self.directory.mkdir(parents=True);self.files=deque()
    def write(self,raw,stamp):
        assert source_stamp(raw)==stamp
        path=self.directory/(str(stamp)+'.cdr');pending=path.with_suffix('.pending')
        pending.write_bytes(raw);pending.replace(path);self.files.append((time.monotonic(),path))
        while self.files and self.files[0][0]<time.monotonic()-6.:
            _,old=self.files.popleft();old.unlink(missing_ok=True)
        return dict(path=str(path),source_ns=stamp,bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest())

def read_main_cloud(reference):
    path=Path(reference['path']).resolve(strict=True)
    if not path.is_relative_to(MAIN_ROOT.resolve()):raise ValueError('Main raw pointer outside owned transport')
    data=path.read_bytes()
    if (len(data)!=reference['bytes'] or hashlib.sha256(data).hexdigest()!=reference['sha256']
            or source_stamp(data)!=reference['source_ns']):raise ValueError('Original main cloud integrity failure')
    cloud=deserialize_message(data,PointCloud2)
    if cloud.header.frame_id!='/map':raise ValueError('User-fixed main LiDAR frame changed')
    return cloud

class CloudPairSchedule:
    """One complete epoch in flight; no acknowledgement synthesizes READY."""
    def __init__(self):
        self.pending={'main':{},'roof':{}};self.inflight=None;self.last=0;self.timeouts=0
    def add(self,kind,stamp,value):
        self.pending[kind][stamp]=value
        self.pending[kind]=dict(sorted(self.pending[kind].items())[-8:])
    def acknowledge(self,kind,stamp,ready):
        if self.inflight is not None and ready and self.inflight[kind]==stamp:self.inflight['done'].add(kind)
    def take(self,now):
        if self.inflight is not None:
            if self.inflight['done']!={'main','roof'}:
                if now-self.inflight['sent_ns']<=350_000_000:return None
                self.timeouts+=1
            self.inflight=None
        for stamp,raw in sorted(self.pending['main'].items(),reverse=True):
            if stamp<=self.last or not -.05<=(now-stamp)/1e9<=.15:continue
            roof=min(self.pending['roof'],key=lambda ns:abs(ns-stamp),default=None)
            if roof is None or abs(roof-stamp)>20_000_000 or not -.05<=(now-roof)/1e9<=.15:continue
            reference=self.pending['roof'][roof];self.last=stamp
            self.inflight=dict(main=stamp,roof=roof,sent_ns=now,done=set())
            self.pending['main']={ns:v for ns,v in self.pending['main'].items() if ns>stamp}
            self.pending['roof']={ns:v for ns,v in self.pending['roof'].items() if ns>roof}
            return stamp,raw,reference
        return None

#!/usr/bin/env python3
"""Preserve immutable D ray files during a trial; no ROS/Actor/control input.

This observer never grants planning permission. It copies complete atomic
source files before the bounded transport ring expires, preserving their
original header and bytes when large DDS archive messages are dropped.
"""
import hashlib,json,os,shutil,signal,struct,time
from pathlib import Path

class RayArchive:
    def __init__(self,directory,compact=False,require_authoritative_raw=False):
        self.directory=directory;directory.mkdir(exist_ok=False)
        self.compact=compact;self.records={'files':[],'raw_cloud_cdr_files':[],'main_raw_cloud_cdr_files':[]}
        self.require_authoritative_raw=require_authoritative_raw;self.seen=set();self.errors=[];self.oldest_mtime=time.time()-.6
        self._last_status_counts=None;self._last_status_time=0.
    def save(self,source,destination,group):
        if self.compact:
            from s4_d_cas_evidence import put
            from edgenode_dynamic_overtake.raw_cloud_transport import source_stamp
            data=source.read_bytes()
            if group=='files':
                magic,stamp=struct.unpack_from('<8sQ',data)
                if magic!=b'EDNDRAY1'or(len(data)-16)%24:raise ValueError('Invalid original decision ray bytes')
            else:stamp=source_stamp(data)
            row=put(self.directory,data);row.update(path=str(destination.relative_to(self.directory)),source_ns=stamp)
            self.records[group].append(row)
        else:
            destination.parent.mkdir(parents=True,exist_ok=True)
            try:os.link(source,destination)
            except OSError:shutil.copyfile(source,destination)
            if self.require_authoritative_raw and group!='files':
                from edgenode_dynamic_overtake.raw_cloud_transport import source_stamp
                data=destination.read_bytes();stamp=source_stamp(data)
                self.records[group].append(dict(path=str(destination.relative_to(self.directory)),
                    source_ns=stamp,sha256=hashlib.sha256(data).hexdigest(),bytes=len(data)))
    def capture(self):
        for source in Path('/tmp/edgenode_d_ray_frames').glob('*/*.bin'):
            key=(source.parent.name,source.name)
            if key in self.seen:continue
            try:
                if source.stat().st_mtime<self.oldest_mtime:self.seen.add(key);continue
            except FileNotFoundError:continue
            destination=self.directory/source.parent.name/source.name
            try:
                self.save(source,destination,'files')
            except FileNotFoundError:continue
            self.seen.add(key)
        # Preserve the exact original CDR as well as transformed decision rays.
        # Large BEST_EFFORT raw bags can miss a source received by the relay.
        for source in Path('/tmp/edgenode_d_raw_clouds').glob('*/*.cdr'):
            key=('raw-cloud-cdr',source.parent.name,source.name)
            if key in self.seen:continue
            try:
                if source.stat().st_mtime<self.oldest_mtime:self.seen.add(key);continue
                destination=self.directory/'raw-cloud-cdr'/source.parent.name/source.name
                self.save(source,destination,'raw_cloud_cdr_files')
            except FileNotFoundError:continue
            self.seen.add(key)
        for source in Path('/tmp/edgenode_d_main_clouds').glob('*/*.cdr'):
            key=('main-raw-cloud-cdr',source.parent.name,source.name)
            if key in self.seen:continue
            try:
                if source.stat().st_mtime<self.oldest_mtime:self.seen.add(key);continue
                destination=self.directory/'main-raw-cloud-cdr'/source.parent.name/source.name
                self.save(source,destination,'main_raw_cloud_cdr_files')
            except FileNotFoundError:continue
            self.seen.add(key)
        if self.require_authoritative_raw:
            counts=tuple(len(self.records[name])for name in ('raw_cloud_cdr_files','main_raw_cloud_cdr_files'))
            now=time.time()
            if counts!=self._last_status_counts or now-self._last_status_time>=.2:
                from s4_d_authoritative_raw import write_live_status
                write_live_status(self.directory,self.records,self.errors,time.time_ns(),
                    'native_cas'if self.compact else'exact_files')
                self._last_status_counts=counts;self._last_status_time=now
    def finalize(self):
        self.capture();rows=[]
        if self.compact:
            from s4_d_cas_evidence import FORMAT,get
            for records in self.records.values():
                for record in records:get(self.directory,record)
            value=dict(self.records,storage_format=FORMAT,scope='NEW_RECORDING_EXACT_SOURCE_BYTES_ALL_LOGICAL_PATHS_TIMES_SHA_PRESERVED',errors=self.errors,restore_command=f'python3 /workspace/tools/s4_d_cas_evidence.py {self.directory} --output NEW_EMPTY_DIRECTORY')
            with (self.directory/'manifest.json').open('x')as stream:json.dump(value,stream,indent=2);stream.flush();os.fsync(stream.fileno())
            if self.require_authoritative_raw and (self.errors or not self.records['raw_cloud_cdr_files'] or not self.records['main_raw_cloud_cdr_files']):
                raise RuntimeError('Required authoritative original CDR streams were not preserved')
            return len(self.records['files'])
        for filename in sorted(self.directory.glob('*/*.bin')):
            data=filename.read_bytes();magic,source_ns=struct.unpack_from('<8sQ',data)
            assert magic==b'EDNDRAY1' and (len(data)-16)%24==0
            rows.append(dict(path=str(filename.relative_to(self.directory)),source_ns=source_ns,sha256=hashlib.sha256(data).hexdigest(),bytes=len(data)))
        from edgenode_dynamic_overtake.raw_cloud_transport import source_stamp
        clouds=[]
        for filename in sorted((self.directory/'raw-cloud-cdr').glob('*/*.cdr')):
            data=filename.read_bytes();clouds.append(dict(path=str(filename.relative_to(self.directory)),source_ns=source_stamp(data),sha256=hashlib.sha256(data).hexdigest(),bytes=len(data)))
        main_clouds=[]
        for filename in sorted((self.directory/'main-raw-cloud-cdr').glob('*/*.cdr')):
            data=filename.read_bytes();main_clouds.append(dict(path=str(filename.relative_to(self.directory)),source_ns=source_stamp(data),sha256=hashlib.sha256(data).hexdigest(),bytes=len(data)))
        (self.directory/'manifest.json').write_text(json.dumps(dict(scope='EXACT_ATOMIC_TRANSPORT_BYTES_PRESERVED_BY_READ_ONLY_TRIAL_OBSERVER',files=rows,raw_cloud_cdr_files=clouds,main_raw_cloud_cdr_files=main_clouds),indent=2))
        return len(rows)

def main():
    import argparse
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('output',type=Path);parser.add_argument('--compact',action='store_true');parser.add_argument('--require-authoritative-raw',action='store_true');a=parser.parse_args()
    observer=RayArchive(a.output,a.compact,a.require_authoritative_raw);running=True
    def stop(*args):
        nonlocal running
        running=False
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    try:
        while running:observer.capture();time.sleep(.1)
    finally:print('Archived immutable ray sources:',observer.finalize(),flush=True)

if __name__=='__main__':main()

"""Lossless content addressed storage for NEW D source evidence.

Logical source paths, original source times and full byte hashes stay in the
manifest. Only identical complete bytes share a blob. No ROS/control input.
"""
import ctypes
import hashlib
import json
import os
from pathlib import Path
from s4_zstd_bytes import lib,check

FORMAT='D_EXACT_SOURCE_CAS_ZSTD_V1'
MAXIMUM_BYTES=32*1024**2


def pack(data):
    if not 0<len(data)<=MAXIMUM_BYTES:raise ValueError('Source blob size bound')
    capacity=lib.ZSTD_compressBound(len(data));out=ctypes.create_string_buffer(capacity)
    count=check(lib.ZSTD_compress(out,capacity,data,len(data),1))
    return out.raw[:count]


def unpack(data,expected_size):
    if not 0<expected_size<=MAXIMUM_BYTES:raise ValueError('Source blob size bound')
    size=lib.ZSTD_getFrameContentSize(data,len(data))
    if size!=expected_size:raise ValueError('Source blob content size mismatch')
    out=ctypes.create_string_buffer(size)
    count=check(lib.ZSTD_decompress(out,size,data,len(data)))
    if count!=size:raise ValueError('Source blob decode size mismatch')
    return out.raw[:count]


def put(directory,data):
    directory=Path(directory);sha=hashlib.sha256(data).hexdigest()
    path=directory/'blobs'/f'{sha}.zst';path.parent.mkdir(exist_ok=True,parents=True)
    if path.exists():
        if unpack(path.read_bytes(),len(data))!=data:raise ValueError('Existing source blob corrupt')
    else:
        encoded=pack(data)
        if unpack(encoded,len(data))!=data:raise ValueError('Source blob round trip mismatch')
        with path.open('xb')as stream:stream.write(encoded);stream.flush();os.fsync(stream.fileno())
    return dict(sha256=sha,bytes=len(data),blob=str(path.relative_to(directory)),
                blob_sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def get(directory,record):
    directory=Path(directory);path=(directory/record['blob']).resolve()
    if not path.is_relative_to(directory.resolve()):raise ValueError('Invalid source blob path')
    encoded=path.read_bytes()
    if hashlib.sha256(encoded).hexdigest()!=record['blob_sha256']:raise ValueError('Source blob archive hash mismatch')
    data=unpack(encoded,record['bytes'])
    if hashlib.sha256(data).hexdigest()!=record['sha256']:raise ValueError('Original source bytes mismatch')
    return data


def read_source(directory,manifest,record):
    if manifest.get('storage_format')==FORMAT:return get(directory,record)
    directory=Path(directory);path=(directory/record['path']).resolve()
    if not path.is_relative_to(directory.resolve()):raise ValueError('Invalid source path')
    data=path.read_bytes()
    if len(data)!=record['bytes']or hashlib.sha256(data).hexdigest()!=record['sha256']:
        raise ValueError('Original source bytes mismatch')
    return data


def restore(directory,output):
    directory=Path(directory);output=Path(output)
    if output.exists():raise FileExistsError(output)
    manifest=json.loads((directory/'manifest.json').read_text())
    if manifest.get('storage_format')!=FORMAT:raise ValueError('Not native D CAS format')
    output.mkdir(parents=True)
    for group in ('files','raw_cloud_cdr_files','main_raw_cloud_cdr_files'):
        for row in manifest[group]:
            path=(output/row['path']).resolve()
            if not path.is_relative_to(output.resolve()):raise ValueError('Invalid restored source path')
            data=get(directory,row);path.parent.mkdir(parents=True,exist_ok=True)
            with path.open('xb')as stream:stream.write(data)
    (output/'manifest.json').write_bytes((directory/'manifest.json').read_bytes())


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args();restore(a.directory,a.output)

"""Bounded streaming decode for native rosbag2 zstd frames of unknown size."""
import ctypes
import hashlib
from pathlib import Path

from s4_zstd_bytes import lib,check


class InBuffer(ctypes.Structure):
    _fields_=[('src',ctypes.c_void_p),('size',ctypes.c_size_t),('pos',ctypes.c_size_t)]


class OutBuffer(ctypes.Structure):
    _fields_=[('dst',ctypes.c_void_p),('size',ctypes.c_size_t),('pos',ctypes.c_size_t)]


lib.ZSTD_createDStream.restype=ctypes.c_void_p
lib.ZSTD_freeDStream.argtypes=[ctypes.c_void_p]
lib.ZSTD_freeDStream.restype=ctypes.c_size_t
lib.ZSTD_initDStream.argtypes=[ctypes.c_void_p]
lib.ZSTD_initDStream.restype=ctypes.c_size_t
lib.ZSTD_decompressStream.argtypes=[ctypes.c_void_p,ctypes.POINTER(OutBuffer),ctypes.POINTER(InBuffer)]
lib.ZSTD_decompressStream.restype=ctypes.c_size_t


def decode(source,destination,*,maximum_bytes=128*1024**2):
    """Create a NEW bounded output and return its full SHA256 and byte count."""
    source=Path(source);destination=Path(destination)
    assert maximum_bytes>0 and not destination.exists()
    context=lib.ZSTD_createDStream()
    if not context:raise MemoryError('Cannot allocate zstd decoder')
    size=0;digest=hashlib.sha256();remaining=None;capacity=131072
    output=ctypes.create_string_buffer(capacity)
    try:
        check(lib.ZSTD_initDStream(context))
        with source.open('rb')as original,destination.open('xb')as target:
            while block:=original.read(capacity):
                incoming=ctypes.create_string_buffer(block)
                view=InBuffer(ctypes.cast(incoming,ctypes.c_void_p),len(block),0)
                while True:
                    out=OutBuffer(ctypes.cast(output,ctypes.c_void_p),capacity,0)
                    before=view.pos
                    remaining=check(lib.ZSTD_decompressStream(context,ctypes.byref(out),ctypes.byref(view)))
                    size+=out.pos
                    if size>maximum_bytes:raise ValueError('Decoded evidence exceeds explicit size bound')
                    data=output.raw[:out.pos];digest.update(data);target.write(data)
                    # A completed frame may fill the output buffer exactly.
                    # Calling again with no input then starts the next frame
                    # and reports its missing header as apparent truncation.
                    if view.pos==view.size and (remaining==0 or out.pos<capacity):break
                    if view.pos==before and not out.pos:raise ValueError('Zstd decoder made no progress')
            if remaining!=0 or not size:raise ValueError('Empty or truncated native zstd frame')
        return digest.hexdigest(),size
    finally:check(lib.ZSTD_freeDStream(context))

"""Lossless libzstd codec for closed evidence, without extra Python packages.

Whole-file operations are limited to3.5GB per file; larger recordings must be
split or use the existing streaming gzip preservation tool. No input is edited.
ABI declarations match the installed /usr/include/zstd.h public C interface.
"""
import ctypes,ctypes.util,hashlib,mmap
from pathlib import Path

LIMIT=3_500_000_000
lib=ctypes.CDLL(ctypes.util.find_library('zstd'))
lib.ZSTD_compressBound.argtypes=[ctypes.c_size_t];lib.ZSTD_compressBound.restype=ctypes.c_size_t
lib.ZSTD_compress.argtypes=[ctypes.c_void_p,ctypes.c_size_t,ctypes.c_void_p,ctypes.c_size_t,ctypes.c_int];lib.ZSTD_compress.restype=ctypes.c_size_t
lib.ZSTD_decompress.argtypes=[ctypes.c_void_p,ctypes.c_size_t,ctypes.c_void_p,ctypes.c_size_t];lib.ZSTD_decompress.restype=ctypes.c_size_t
lib.ZSTD_getFrameContentSize.argtypes=[ctypes.c_void_p,ctypes.c_size_t];lib.ZSTD_getFrameContentSize.restype=ctypes.c_ulonglong
lib.ZSTD_isError.argtypes=[ctypes.c_size_t];lib.ZSTD_isError.restype=ctypes.c_uint
lib.ZSTD_getErrorName.argtypes=[ctypes.c_size_t];lib.ZSTD_getErrorName.restype=ctypes.c_char_p
lib.ZSTD_versionString.restype=ctypes.c_char_p

def check(size):
    if lib.ZSTD_isError(size):raise ValueError(lib.ZSTD_getErrorName(size).decode())
    return size

def pointer(mapping):return ctypes.addressof(ctypes.c_char.from_buffer(mapping))

def compress(source,destination):
    source=Path(source);size=source.stat().st_size
    if not 0<size<=LIMIT:raise ValueError('zstd evidence file must be within3.5GB; use split files or streaming gzip')
    with source.open('rb') as stream,mmap.mmap(stream.fileno(),0,access=mmap.ACCESS_COPY) as original:
        sha=hashlib.sha256(original).hexdigest();capacity=lib.ZSTD_compressBound(size);output=ctypes.create_string_buffer(capacity)
        count=check(lib.ZSTD_compress(output,capacity,pointer(original),size,1))
        with Path(destination).open('xb') as target:target.write(memoryview(output).cast('B')[:count])
    return sha,size

def decode(source,destination=None,*,expected_size=None):
    with Path(source).open('rb') as stream,mmap.mmap(stream.fileno(),0,access=mmap.ACCESS_COPY) as compressed:
        length=lib.ZSTD_getFrameContentSize(pointer(compressed),len(compressed))
        if not 0<length<=LIMIT or expected_size is not None and length!=expected_size:raise ValueError('Invalid or unbounded zstd evidence size')
        output=ctypes.create_string_buffer(length);count=check(lib.ZSTD_decompress(output,length,pointer(compressed),len(compressed)))
        if count!=length:raise ValueError('zstd evidence length mismatch')
        data=memoryview(output).cast('B')[:count];sha=hashlib.sha256(data).hexdigest()
        if destination is not None:
            with Path(destination).open('xb') as target:target.write(data)
    return sha,count

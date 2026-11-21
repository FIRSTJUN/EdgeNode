"""Opt-in D wire encoding of EXACT atomic JSON; source/safety data unchanged.

The existing262144 byte decoded envelope limit is retained. Every original
byte is checked before JSON admission. This reduces RTPS fragmentation only;
it grants no freshness, path or motion permission. A smaller wire volume is
not proof that transfer latency or any particular failure has been fixed.
"""
import base64
import ctypes
import ctypes.util
import hashlib
import json

BASIS='D_EXACT_ATOMIC_SNAPSHOT_ZSTD_V1'
MAXIMUM_DECODED_BYTES=262144
MAXIMUM_WIRE_BYTES=400000
_library=None


def library():
    global _library
    if _library is None:
        lib=ctypes.CDLL(ctypes.util.find_library('zstd'))
        lib.ZSTD_compressBound.argtypes=[ctypes.c_size_t];lib.ZSTD_compressBound.restype=ctypes.c_size_t
        lib.ZSTD_compress.argtypes=[ctypes.c_void_p,ctypes.c_size_t,ctypes.c_void_p,ctypes.c_size_t,ctypes.c_int];lib.ZSTD_compress.restype=ctypes.c_size_t
        lib.ZSTD_decompress.argtypes=[ctypes.c_void_p,ctypes.c_size_t,ctypes.c_void_p,ctypes.c_size_t];lib.ZSTD_decompress.restype=ctypes.c_size_t
        lib.ZSTD_getFrameContentSize.argtypes=[ctypes.c_void_p,ctypes.c_size_t];lib.ZSTD_getFrameContentSize.restype=ctypes.c_ulonglong
        lib.ZSTD_isError.argtypes=[ctypes.c_size_t];lib.ZSTD_isError.restype=ctypes.c_uint
        _library=lib
    return _library


def encode_snapshot(payload):
    data=payload.encode('utf-8')
    if not 0<len(data)<=MAXIMUM_DECODED_BYTES:raise ValueError('D atomic decoded envelope size limit')
    lib=library();capacity=lib.ZSTD_compressBound(len(data));buffer=ctypes.create_string_buffer(capacity)
    size=lib.ZSTD_compress(buffer,capacity,data,len(data),1)
    if lib.ZSTD_isError(size):raise ValueError('D atomic compression failed')
    return json.dumps(dict(wire_encoding=BASIS,decoded_bytes=len(data),
                           decoded_sha256=hashlib.sha256(data).hexdigest(),
                           original_json_zstd_b64=base64.b64encode(buffer.raw[:size]).decode('ascii')),
                      separators=(',',':'))


def decode_snapshot(payload,*,expected='auto'):
    if len(payload.encode('utf-8'))>MAXIMUM_WIRE_BYTES:raise ValueError('D atomic wire size limit')
    value=json.loads(payload)
    if not isinstance(value,dict):raise ValueError('D atomic envelope must be an object')
    if value.get('wire_encoding')!=BASIS:
        if expected not in ('auto','json'):raise ValueError('D atomic wire profile mismatch')
        return payload
    if expected not in ('auto',BASIS):raise ValueError('D atomic wire profile mismatch')
    size=value.get('decoded_bytes')
    if type(size)is not int or not 0<size<=MAXIMUM_DECODED_BYTES:raise ValueError('D atomic decoded size limit')
    data=base64.b64decode(value['original_json_zstd_b64'],validate=True);lib=library()
    if lib.ZSTD_getFrameContentSize(data,len(data))!=size:raise ValueError('D atomic compressed content size mismatch')
    buffer=ctypes.create_string_buffer(size);count=lib.ZSTD_decompress(buffer,size,data,len(data))
    if lib.ZSTD_isError(count)or count!=size:raise ValueError('D atomic snapshot decode failed')
    original=buffer.raw[:size]
    if hashlib.sha256(original).hexdigest()!=value.get('decoded_sha256'):raise ValueError('D atomic original byte hash mismatch')
    return original.decode('utf-8')


class ExactSnapshotPublisher:
    def __init__(self,publisher):self.publisher=publisher
    def publish(self,message):
        return self.publisher.publish(type(message)(data=encode_snapshot(message.data)))

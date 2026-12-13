"""Small dynamic client for the MORAI Drive gRPC protocol descriptors."""

import base64
import os
from pathlib import Path
import re

import grpc
from google.protobuf import (
    descriptor_pb2, descriptor_pool, json_format, message_factory)


EXAMPLE_ROOT = Path(os.environ.get(
    'MORAI_GRPC_EXAMPLE_ROOT', '/tmp/edgenode_morai_grpc_example'))
PROTO_ROOT = EXAMPLE_ROOT / 'MoraiStandardProtos/Protos'
if not PROTO_ROOT.is_dir():
    raise RuntimeError(
        f'MORAI protocol descriptors not found at {PROTO_ROOT}; run '
        'bash tools/setup_morai_grpc_dependency.sh first')

pool = descriptor_pool.DescriptorPool()
pending = []
for path in PROTO_ROOT.rglob('*.cs'):
    match = re.search(r'FromBase64String\((.*?)\);', path.read_text(), re.S)
    if not match:
        continue
    raw = base64.b64decode(''.join(
        re.findall(r'"([A-Za-z0-9+/=]+)"', match.group(1))))
    pending.append((descriptor_pb2.FileDescriptorProto.FromString(raw), raw))

files = []
while pending:
    rest = []
    for proto, raw in pending:
        try:
            files.append(pool.AddSerializedFile(raw))
        except TypeError:
            rest.append((proto, raw))
    if len(rest) == len(pending):
        raise RuntimeError([
            (proto.name, list(proto.dependency)) for proto, _ in rest])
    pending = rest

channel = grpc.insecure_channel('127.0.0.1:7789')


def call(service, method, data=None):
    descriptor = pool.FindServiceByName(
        'morai_sim_api.' + service).methods_by_name[method]
    request = json_format.ParseDict(
        data or {}, message_factory.GetMessageClass(
            descriptor.input_type)())
    rpc = channel.unary_unary(
        '/' + descriptor.containing_service.full_name + '/' + method,
        request_serializer=lambda message: message.SerializeToString(),
        response_deserializer=message_factory.GetMessageClass(
            descriptor.output_type).FromString)
    reply = rpc(request, timeout=4.0)
    return json_format.MessageToDict(
        reply, preserving_proto_field_name=True)

"""실험 시작 전 D 프로세스의 사라진 IPv4 바인딩을 검사한다."""
import fcntl
import os
from pathlib import Path
import socket
import struct


def assigned_ipv4():
    values = {}
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        for _, name in socket.if_nameindex():
            try:
                reply = fcntl.ioctl(probe, 0x8915, struct.pack('256s', name.encode()))
            except OSError:
                continue
            values[name] = socket.inet_ntoa(reply[20:24])
    return values


def unassigned_bindings(rows, addresses):
    allowed = set(addresses) | {'0.0.0.0'}
    return [row for row in rows if row['address'] not in allowed]


def process_udp_bindings(pid):
    inodes = set()
    for fd in (Path('/proc') / str(pid) / 'fd').iterdir():
        try:
            target = os.readlink(fd)
        except OSError:
            continue
        if target.startswith('socket:['):
            inodes.add(target[8:-1])
    rows = []
    for line in Path('/proc/net/udp').read_text().splitlines()[1:]:
        fields = line.split()
        if fields[9] not in inodes:
            continue
        address, port = fields[1].split(':')
        rows.append(dict(address=socket.inet_ntoa(bytes.fromhex(address)[::-1]),
                         port=int(port, 16), inode=fields[9], drops=int(fields[-1])))
    return rows


def verify_process_ipv4(pid):
    interfaces = assigned_ipv4()
    rows = process_udp_bindings(pid)
    faults = unassigned_bindings(rows, interfaces.values())
    if faults:
        raise RuntimeError('D 프로세스 DDS 소켓이 현재 미할당 IPv4에 남아 있음: '
                           + str(dict(pid=pid, interfaces=interfaces, sockets=faults)))
    return dict(interfaces=interfaces, ipv4_sockets=rows,
                unassigned_ipv4_bindings=[], network_settings_changed=False)

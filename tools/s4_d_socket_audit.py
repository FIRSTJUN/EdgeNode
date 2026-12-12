"""Read Linux UDP socket capacities/drops for selected D processes only."""
import json
import os
import socket
import struct
from pathlib import Path


def udp_memory():
    rows={}
    # SOCK_DIAG_BY_FAMILY / INET_DIAG_SKMEMINFO: read-only kernel query.
    for family in (socket.AF_INET,socket.AF_INET6):
        request=struct.pack('=BBBBI',family,socket.IPPROTO_UDP,1<<6,0,0xffffffff)+bytes(48)
        header=struct.pack('=IHHII',16+len(request),20,0x301,1,0)
        with socket.socket(socket.AF_NETLINK,socket.SOCK_RAW,4) as channel:
            channel.settimeout(2.);channel.send(header+request);done=False
            while not done:
                data=channel.recv(1<<20);offset=0
                while offset+16<=len(data):
                    length,kind,flags,sequence,pid=struct.unpack_from('=IHHII',data,offset)
                    if length<16:raise ValueError('Malformed socket diagnostic header')
                    payload=data[offset+16:offset+length];offset+=(length+3)&~3
                    if kind==3:done=True;break
                    if kind==2:
                        error=struct.unpack_from('=i',payload)[0]
                        if error:raise OSError(-error,os.strerror(-error))
                        continue
                    if len(payload)<72:continue
                    inode=struct.unpack_from('=I',payload,68)[0];position=72
                    while position+4<=len(payload):
                        size,attribute=struct.unpack_from('=HH',payload,position)
                        if size<4:raise ValueError('Malformed socket memory attribute')
                        if attribute==7 and size>=36:
                            values=struct.unpack_from('='+str((size-4)//4)+'I',payload,position+4)
                            rows[inode]=dict(receive_bytes=values[1],send_bytes=values[3],queued_receive_bytes=values[0],drops=values[8]if len(values)>8 else None)
                        position+=(size+3)&~3
    return rows


def process_sockets(pid,memory=None):
    memory=udp_memory()if memory is None else memory;found={}
    for descriptor in Path('/proc',str(pid),'fd').iterdir():
        try:target=os.readlink(descriptor)
        except (FileNotFoundError,PermissionError):continue
        if not target.startswith('socket:['):continue
        inode=int(target[8:-1])
        if inode in memory:found[inode]=dict(inode=inode,**memory[inode])
    return list(found.values())


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--pid',type=int,action='append',required=True);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args();assert not args.output.exists()
    memory=udp_memory();result={str(pid):process_sockets(pid,memory)for pid in args.pid};args.output.write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))

"""The optional native auditor reads real sockets without changing outcomes."""
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest


@pytest.mark.parametrize('requested', [65536, 8388608])
def test_auditor_matches_actual_socket_and_preserves_errors(tmp_path, requested):
    source = Path(__file__).resolve().parents[1] / 's4_socket_getsockopt_audit.c'
    library = tmp_path / 'socket_audit.so'
    subprocess.run(['cc', '-O2', '-Wall', '-Wextra', '-Werror', '-shared', '-fPIC',
                    '-o', str(library), str(source), '-ldl', '-pthread'], check=True)
    child = r'''
import errno,json,os,socket
with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
    s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,REQUESTED)
    s.bind(('127.0.0.1',0))
    actual=s.getsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF)
    inode=os.fstat(s.fileno()).st_ino
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as other:
        try:other.bind(s.getsockname())
        except OSError as error:assert error.errno==errno.EADDRINUSE
        else:raise AssertionError('Auditor changed bind failure')
    print(json.dumps(dict(pid=os.getpid(),inode=inode,receive=actual)),flush=True)
    input()
'''.replace('REQUESTED', str(requested))
    process = subprocess.Popen([sys.executable, '-c', child], stdin=subprocess.PIPE,
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                               env=dict(os.environ, LD_PRELOAD=str(library),
                                        EDGENODE_SOCKET_AUDIT_DIRECTORY=str(tmp_path)))
    try:
        actual = json.loads(process.stdout.readline())
        rows = [json.loads(line) for line in
                (tmp_path / (str(actual['pid']) + '.jsonl')).read_text().splitlines()]
        bound = [row for row in rows if row['inode'] == actual['inode'] and row['event'] == 'bind']
        assert len(bound) == 1
        assert bound[0]['getsockopt_so_rcvbuf'] == actual['receive']
        sys.path.insert(0, str(source.parent))
        from s4_d_socket_audit import process_sockets
        diagnosed = [row for row in process_sockets(actual['pid']) if row['inode'] == actual['inode']]
        assert len(diagnosed) == 1 and diagnosed[0]['receive_bytes'] == actual['receive']
        process.communicate('\n', timeout=10)
        assert process.returncode == 0
    finally:
        if process.poll() is None:
            process.kill()
            process.communicate()

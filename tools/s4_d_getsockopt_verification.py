#!/usr/bin/env python3
"""Cross-check native getsockopt rows with live D process inode diagnostics."""
import argparse
import hashlib
import json
from pathlib import Path
import time

from s4_d_trial import runtime


def verify(audit_directory, library, output):
    assert not output.exists()
    actual = runtime()
    transport = actual['d_transport']
    assert transport['kernel_rmem_max'] >= 8388608
    assert transport['kernel_rmem_default'] == 212992
    records = []
    for process in transport['processes']:
        pid = process['pid']
        rows = [json.loads(line) for line in (audit_directory / (str(pid) + '.jsonl')).read_text().splitlines()]
        assert str(library.resolve()) in Path('/proc', str(pid), 'maps').read_text()
        current = {row['inode']: row for row in process['sockets']}
        matched = [dict(audit=row, socket_diagnostic=current[row['inode']]) for row in rows
                   if row['event'] == 'bind' and row['inode'] in current
                   and row['getsockopt_so_rcvbuf'] == current[row['inode']]['receive_bytes']
                   and row['getsockopt_so_rcvbuf'] == 16777216]
        assert matched, ('No matching LIVE same-process/same-inode 16MiB getsockopt and diagnostic', pid)
        records.append(dict(pid=pid, profile=process['profile'], matched=matched,
                            original_audit=str(audit_directory / (str(pid) + '.jsonl'))))
    assert len(records) >= 11
    result = dict(success=True, scope='ACTUAL_D_NODES_NATIVE_GETSOCKOPT_AND_LIVE_NETLINK_SAME_INODES',
                  requested_receive_bytes=8388608, actual_linux_receive_bytes=16777216,
                  processes=records, runtime=actual, audit_library=str(library),
                  audit_library_sha256=hashlib.sha256(library.read_bytes()).hexdigest(),
                  socket_options_changed_by_auditor=False, utc_ns=time.time_ns())
    output.write_text(json.dumps(result, indent=2))
    print(json.dumps(dict(success=True, actual_processes=len(records), receive_bytes=16777216)), flush=True)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--audit-directory', type=Path, required=True)
    parser.add_argument('--library', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    arguments = parser.parse_args()
    verify(arguments.audit_directory, arguments.library, arguments.output)

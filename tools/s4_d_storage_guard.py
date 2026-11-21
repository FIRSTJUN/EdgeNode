#!/usr/bin/env python3
"""Bound a D observer's recording space and retain its ordinary stop/cleanup.

This process never publishes control or changes a ROS parameter. On low disk it
sends SIGINT once to its own observer, which executes the existing stop/restore
finally block. The recorder's raw data and original failed result are retained.
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time


def guard(command, receipt, *, minimum_free_bytes, abort_free_bytes,
          workdir=Path('/workspace'), free=None):
    assert command and not receipt.exists()
    assert minimum_free_bytes > abort_free_bytes > 0
    free = free or (lambda: shutil.disk_usage(workdir).free)
    before = free()
    result = dict(scope='D_OBSERVER_STORAGE_ADMISSION_AND_SINGLE_OWNED_SIGINT',
                  argv=command, initial_free_bytes=before,
                  minimum_free_bytes=minimum_free_bytes,
                  abort_free_bytes=abort_free_bytes, child_started=False,
                  storage_abort=False)
    if before < minimum_free_bytes:
        result.update(success=False, reason='INSUFFICIENT_RECORDING_SPACE_NO_CHILD')
        receipt.write_text(json.dumps(result, indent=2))
        return 1
    child = subprocess.Popen(command, cwd=workdir, start_new_session=True)
    result.update(child_started=True, child_pid=child.pid, started_ns=time.time_ns())
    receipt.write_text(json.dumps(result, indent=2))
    while child.poll() is None:
        available = free()
        if available < abort_free_bytes and not result['storage_abort']:
            result.update(storage_abort=True, abort_free_bytes_observed=available,
                          interrupt_ns=time.time_ns())
            receipt.write_text(json.dumps(result, indent=2))
            try:
                os.kill(child.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        time.sleep(.05)
    result.update(child_exit=child.returncode, final_free_bytes=free(),
                  completed_ns=time.time_ns(),
                  success=child.returncode == 0 and not result['storage_abort'])
    receipt.write_text(json.dumps(result, indent=2))
    return 0 if result['success'] else 1


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--receipt',type=Path,required=True)
    parser.add_argument('--minimum-free-gib',type=float,default=6.)
    parser.add_argument('--abort-free-gib',type=float,default=2.5)
    parser.add_argument('command',nargs=argparse.REMAINDER)
    args=parser.parse_args()
    command=args.command[1:] if args.command[:1]==['--'] else args.command
    raise SystemExit(guard(command,args.receipt,
                           minimum_free_bytes=round(args.minimum_free_gib*1024**3),
                           abort_free_bytes=round(args.abort_free_gib*1024**3)))

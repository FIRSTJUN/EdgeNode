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


def process_identity(pid):
    root=Path('/proc')/str(pid)
    return dict(pid=pid,start_ticks=(root/'stat').read_text().rpartition(')')[2].split()[19],
                argv=(root/'cmdline').read_bytes().rstrip(b'\0').decode().split('\0'))


def started_child_identity(child,expected_argv,*,timeout_s=3.,
                           read_identity=process_identity,clock=time.monotonic,
                           sleep=time.sleep):
    """Bind an already-created child to its intended final executable.

    Only the Popen child PID is examined. A startup exec may change argv but
    never permits a different start time. No process is signaled here, and a
    later signal must still recheck the complete saved identity.
    """
    deadline=clock()+timeout_s;start_ticks=None;matched=None
    while True:
        identity=read_identity(child.pid)
        if start_ticks is None:start_ticks=identity['start_ticks']
        if identity['start_ticks']!=start_ticks:
            raise RuntimeError('Owned child start time changed; no identity rebound')
        if identity['argv']==list(expected_argv):
            if matched==identity:return identity
            matched=identity
        else:matched=None
        if child.poll()is not None:
            raise RuntimeError('Owned child exited before stable executable identity')
        if clock()>=deadline:
            raise RuntimeError('Owned child executable did not match launch argv')
        sleep(.01)


def signal_owned(identity,signum,*,read_identity=process_identity,send=os.kill):
    if signum not in (signal.SIGINT,signal.SIGTERM):
        raise ValueError('Only graceful owned-process signals are supported')
    observed=read_identity(identity['pid'])
    if observed!=identity:
        raise RuntimeError('D observer PID identity changed; no signal sent: '+
                           json.dumps(dict(expected=identity,observed=observed),sort_keys=True))
    send(identity['pid'],signum)


def interrupt_owned(identity,*,read_identity=process_identity,send=os.kill):
    signal_owned(identity,signal.SIGINT,read_identity=read_identity,send=send)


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
    identity=process_identity(child.pid)
    result.update(child_started=True, child_pid=child.pid, child_identity=identity, started_ns=time.time_ns())
    receipt.write_text(json.dumps(result, indent=2))
    while child.poll() is None:
        available = free()
        if available < abort_free_bytes and not result['storage_abort']:
            result.update(storage_abort=True, abort_free_bytes_observed=available,
                          interrupt_ns=time.time_ns())
            receipt.write_text(json.dumps(result, indent=2))
            try:
                interrupt_owned(identity)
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

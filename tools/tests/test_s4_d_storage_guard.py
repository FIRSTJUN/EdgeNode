from pathlib import Path
import json
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from s4_d_storage_guard import guard,interrupt_owned,signal_owned,started_child_identity,process_identity
import signal
import pytest


def test_low_initial_space_never_starts_observer(tmp_path):
    marker=tmp_path/'must-not-start';receipt=tmp_path/'guard.json'
    command=[sys.executable,'-c',f'from pathlib import Path;Path({str(marker)!r}).touch()']
    assert guard(command,receipt,minimum_free_bytes=100,abort_free_bytes=50,
                 workdir=tmp_path,free=lambda:99)==1
    assert not marker.exists() and not json.loads(receipt.read_text())['child_started']


def test_recording_space_abort_reaches_existing_observer_cleanup(tmp_path):
    ready=tmp_path/'ready';cleaned=tmp_path/'cleaned';receipt=tmp_path/'guard.json'
    script=f'''import signal,time
from pathlib import Path
def stop(*args):
    Path({str(cleaned)!r}).touch()
    raise SystemExit(0)
signal.signal(signal.SIGINT,stop)
Path({str(ready)!r}).touch()
while True:time.sleep(.01)
'''
    assert guard([sys.executable,'-c',script],receipt,minimum_free_bytes=100,
                 abort_free_bytes=50,workdir=tmp_path,
                 free=lambda:40 if ready.exists() else 200)==1
    value=json.loads(receipt.read_text())
    assert cleaned.exists() and value['storage_abort'] and value['child_exit']==0
    assert value['child_started'] and not value['success']


def test_successful_observer_completion_is_preserved(tmp_path):
    receipt=tmp_path/'guard.json'
    assert guard([sys.executable,'-c','pass'],receipt,minimum_free_bytes=100,
                 abort_free_bytes=50,workdir=tmp_path,free=lambda:200)==0
    value=json.loads(receipt.read_text())
    assert value['success'] and not value['storage_abort'] and value['child_exit']==0


def test_changed_pid_start_or_command_never_receives_a_signal():
    saved=dict(pid=123,start_ticks='1',argv=['owned-d-observer']);sent=[]
    for changed in (dict(saved,start_ticks='2'),dict(saved,argv=['unowned'])):
        with pytest.raises(RuntimeError,match='no signal'):
            interrupt_owned(saved,read_identity=lambda pid:changed,send=lambda *args:sent.append(args))
    assert sent==[]
    interrupt_owned(saved,read_identity=lambda pid:dict(saved),send=lambda *args:sent.append(args))
    assert len(sent)==1 and sent[0][0]==123


def test_recorder_termination_also_rechecks_exact_pid_start_and_command():
    saved=dict(pid=123,start_ticks='1',argv=['owned-d-recorder']);sent=[]
    with pytest.raises(RuntimeError,match='no signal'):
        signal_owned(saved,signal.SIGTERM,read_identity=lambda pid:dict(saved,start_ticks='2'),
            send=lambda *args:sent.append(args))
    assert not sent
    signal_owned(saved,signal.SIGTERM,read_identity=lambda pid:dict(saved),
        send=lambda *args:sent.append(args))
    assert sent==[(123,signal.SIGTERM)]


def test_child_exec_transition_is_observed_before_binding_final_command(tmp_path):
    import subprocess
    import time
    ready=tmp_path/'ready';closed=tmp_path/'closed'
    final=f'''import signal,time
from pathlib import Path
def stop(*args):
    Path({str(closed)!r}).touch()
    raise SystemExit(0)
signal.signal(signal.SIGINT,stop)
Path({str(ready)!r}).touch()
while True:time.sleep(.01)
'''
    expected=[sys.executable,'-c',final]
    initial=[sys.executable,'-c',f'import os,time;time.sleep(.05);os.execv({sys.executable!r},{expected!r})']
    child=subprocess.Popen(initial)
    identity=None
    try:
        identity=started_child_identity(child,expected)
        assert identity==process_identity(child.pid) and identity['argv']==expected
        deadline=time.monotonic()+3.
        while not ready.exists()and time.monotonic()<deadline:time.sleep(.01)
        assert ready.exists()
        signal_owned(identity,signal.SIGINT)
        assert child.wait(timeout=3.)==0 and closed.exists()
    finally:
        if child.poll()is None:
            # This PID came from this test's Popen; allow only the two exact
            # programs created above, then recheck before a graceful signal.
            live=process_identity(child.pid)
            assert live['argv']in (initial,expected)
            signal_owned(live,signal.SIGTERM);child.wait(timeout=3.)


def test_startup_identity_never_rebinds_reused_pid_or_unexpected_program():
    from types import SimpleNamespace
    child=SimpleNamespace(pid=123,poll=lambda:None)
    identities=iter([dict(pid=123,start_ticks='1',argv=['initial']),
                     dict(pid=123,start_ticks='2',argv=['expected'])])
    with pytest.raises(RuntimeError,match='no identity rebound'):
        started_child_identity(child,['expected'],read_identity=lambda pid:next(identities),sleep=lambda _:None)
    with pytest.raises(RuntimeError,match='did not match'):
        started_child_identity(child,['expected'],timeout_s=0,
            read_identity=lambda pid:dict(pid=123,start_ticks='1',argv=['other']))


def test_changed_identity_error_preserves_both_commands_without_signaling():
    old=dict(pid=123,start_ticks='1',argv=['startup'])
    live=dict(old,argv=['later']);sent=[]
    with pytest.raises(RuntimeError)as caught:
        signal_owned(old,signal.SIGINT,read_identity=lambda _:live,send=lambda *args:sent.append(args))
    assert not sent and 'startup'in str(caught.value)and 'later'in str(caught.value)

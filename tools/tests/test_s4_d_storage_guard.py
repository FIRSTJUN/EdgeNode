from pathlib import Path
import json
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from s4_d_storage_guard import guard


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

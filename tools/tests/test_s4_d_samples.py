import json
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from s4_d_samples import finalize_samples


def test_terminal_failure_before_first_emit_is_auditable(tmp_path):
    rows=[dict(t=.06,terminal_fault='SENSOR_HOLD')]
    proof=finalize_samples(tmp_path,rows)
    assert proof['terminal_error_rows_preserved'] and proof['all_in_memory_rows']==1
    assert json.loads((tmp_path/'samples.jsonl').read_text())==rows[0]
    assert (tmp_path/'samples.jsonl').read_bytes()==(tmp_path/'samples-finalized.jsonl').read_bytes()


def test_original_stream_survives_while_terminal_row_is_added_to_canonical_audit(tmp_path):
    original='{"t":1}\n';(tmp_path/'samples.jsonl').write_text(original)
    rows=[dict(t=1),dict(t=2,terminal_fault=True)];proof=finalize_samples(tmp_path,rows)
    assert (tmp_path/'samples-stream.jsonl').read_text()==original
    assert proof['streaming_archive']=='samples-stream.jsonl'
    assert [json.loads(x)for x in (tmp_path/'samples.jsonl').read_text().splitlines()]==rows


def test_minimal_capture_keeps_one_canonical_sample_file(tmp_path):
    proof=finalize_samples(tmp_path,[dict(t=1)],canonical_link=False)
    assert proof['canonical_link'] is False
    assert (tmp_path/'samples-finalized.jsonl').is_file()
    assert not (tmp_path/'samples.jsonl').exists()

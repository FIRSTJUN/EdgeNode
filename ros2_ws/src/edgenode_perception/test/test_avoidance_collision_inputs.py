"""Adapter consumes existing records without upgrading measurement validity."""
import copy
import json
from pathlib import Path
import pytest
from edgenode_perception.avoidance_collision_inputs import validate_recorded_path


def test_existing_real_morai_records_remain_unknown_without_simultaneous_path():
    file=Path(__file__).resolve().parents[4]/'local_data/apf_input_audit/occupancy_live_fixed.json'
    if not file.is_file():pytest.skip('Actual MORAI record not installed')
    records=json.loads(file.read_text());before=copy.deepcopy(records)
    for p in records:
        r=validate_recorded_path(None,p,dict(scope='REAL_RECORD'),p['generated_stamp_s'])
        assert r['collision_status']=='UNKNOWN'
        assert 'NO_GENERATED_GEOMETRY_VALID_PATH' in r['reason']
        assert not r['execution_authorized']
    assert records==before


def test_bare_verified_flags_do_not_replace_existing_artifact_loader(tmp_path):
    file=tmp_path/'claimed_qualification.json';file.write_text(json.dumps(dict(schema=2,verified=True,trajectory_prediction_verified=True)))
    packet=dict(stamp_s=100.,frame_id='map',tf_status='EXACT_STAMP',simple_verified=True,tracks=[])
    r=validate_recorded_path(None,packet,dict(scope='REAL_RECORD',qualification_path=str(file),time_profile_verified=True),100.)
    assert r['collision_status']=='UNKNOWN'
    assert any(x.startswith('SIMPLE_EVIDENCE_INVALID') for x in r['reason'])

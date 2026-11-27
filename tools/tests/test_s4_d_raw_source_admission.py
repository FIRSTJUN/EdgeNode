import json
from pathlib import Path

from s4_d_raw_source_admission import qualify


def actual():
    return json.loads((Path(__file__).parent/'data/d100-r12-original-raw-source-receipts.json').read_text())


def test_actual_closed_original_sensor_receipts_qualify():
    assert qualify(actual())['success']


def test_actual_empty_preflight_is_not_successful_discovery():
    value=actual();value['rows']=[]
    proof=qualify(value)
    assert not proof['success']and len(proof['failures'])==6


def test_captured_old_data_cannot_replace_current_live_receipts():
    value=actual();value['measurement_ended_ns']+=1_000_000_000
    assert not qualify(value)['success']


def test_one_original_sensor_missing_blocks_launch_admission():
    value=actual();value['rows']=[r for r in value['rows']if r['topic']!='/lidar_rear/points']
    assert not qualify(value)['success']


def test_source_reversal_or_an_existing_controller_is_not_admission():
    value=actual();value['rows'].reverse();assert not qualify(value)['success']
    value=actual();value['ctrl_publishers']=1;assert not qualify(value)['success']

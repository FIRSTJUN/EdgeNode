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


def synthetic(*,outlier_gaps=0,outlier_s=.36):
    start=1_000_000_000_000
    gaps=[.2]*100
    for index in range(outlier_gaps):
        gaps[index*2]=outlier_s
        gaps[index*2+1]=.4-outlier_s
    stamps=[start]
    for gap in gaps:stamps.append(stamps[-1]+round(gap*1e9))
    rows=[]
    for topic in ('/lidar/points','/lidar_rear/points','/gps','/Imu',
                  '/ego_vehicle_status','/camera/image/compressed'):
        rows.extend(dict(topic=topic,source_ns=stamp,received_ns=stamp+10_000_000)
                    for stamp in stamps)
    return dict(rows=rows,measurement_ended_ns=stamps[-1]+20_000_000,
                ctrl_publishers=0)


def test_single_sub_freshness_outlier_is_reported_but_p99_qualifies():
    proof=qualify(synthetic(outlier_gaps=1))
    assert proof['success']
    assert proof['topics']['/gps']['maximum_source_gap_s']==.36
    assert proof['topics']['/gps']['source_gap_p99_s']==.2
    assert proof['topics']['/gps']['performance_gap_exceedances']==1


def test_sustained_performance_degradation_or_freshness_breach_blocks():
    assert not qualify(synthetic(outlier_gaps=2))['success']
    assert not qualify(synthetic(outlier_gaps=1,outlier_s=.61))['success']

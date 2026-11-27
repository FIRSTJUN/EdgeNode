from copy import deepcopy
from dataclasses import asdict
import pytest
from edgenode_planning.vehicle_geometry import sonata_geometry
from edgenode_dynamic_overtake.traffic import assess
from s4_d_admission_replay import replay


def prediction():
    body = sonata_geometry()
    value = dict(points=[[float(x), 0., 0.] for x in range(40)],
                 pose=[0., 0., 0.], speed_kmh=20., tracks=[], body=asdict(body),
                 options=dict(now_ns=2_300_000_000, source_ns=2_000_000_000,
                              minimum_speed_kmh=18., horizon_s=2.3, margin_m=.4))
    value['result'] = assess(value['points'], value['pose'], value['speed_kmh'],
                             value['tracks'], body, **value['options'])
    return value


def test_exact_replay_and_hypothetical_age_never_mutate_original_evidence():
    value = prediction(); before = deepcopy(value)
    result = replay(value, (.05, .6))
    assert result['exact_original_result_match'] and result['original_age_s'] == .3
    assert result['source_ns'] == 2_000_000_000 and value == before
    assert [r['result']['source_age_s'] for r in result['age_sweep_analysis_only']] == [.05, .6]


def test_mismatched_original_and_invalid_age_cannot_be_qualified():
    value = prediction(); value['result']['ready'] = False
    assert not replay(value, ())['exact_original_result_match']
    for bad in (-.1, .61, float('nan'), float('inf'), True):
        with pytest.raises(ValueError):replay(prediction(), (bad,))

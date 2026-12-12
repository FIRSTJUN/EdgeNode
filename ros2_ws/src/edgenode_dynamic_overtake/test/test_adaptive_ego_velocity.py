from copy import deepcopy
import numpy as np
import pytest
from edgenode_dynamic_tracking.ego_history import EgoHistory
from edgenode_dynamic_overtake.adaptive_ego_velocity import measured_source_velocity
from edgenode_dynamic_overtake.source_ego_speed import source_raw_position_velocity, apply_source_speed


def add(history, ns, speed=2.):
    history.add(ns, (ns/1e9*speed, 0., 0.), 100.)


def test_nominal_valid_pair_is_returned_exactly_without_changing_existing_basis():
    h = EgoHistory()
    for i in range(20): add(h, 1_000_000_000+i*50_000_000)
    assert measured_source_velocity(h, 1_800_000_000) == source_raw_position_velocity(h, 1_800_000_000)


def test_missing_historical_endpoint_uses_actual_position_and_actual_duration():
    h = EgoHistory()
    for ns in [1_000_000_000, 1_050_000_000, 1_340_000_000, 1_390_000_000, 1_440_000_000]:
        add(h, ns)
    stamp = 1_420_000_000
    assert h.sample(stamp-300_000_000) is None
    assert source_raw_position_velocity(h, stamp) is None
    value = measured_source_velocity(h, stamp)
    assert value['speed_mps'] == pytest.approx(2.)
    assert value['velocity_xy_mps'] == pytest.approx([2., 0.])
    assert value['baseline_original_source_ns'] in [row[0]for row in h.rows]
    assert value['measurement_interval_s'] == pytest.approx((stamp-value['baseline_original_source_ns'])/1e9)
    assert value['current_pose_source_bracket_ns'] == [1_390_000_000, 1_440_000_000]
    assert value['source_pose_interpolation_max_gap_ns'] == 250_000_000


def test_unpaired_current_pose_is_still_rejected_without_extrapolation():
    h = EgoHistory()
    for ns in [1_000_000_000, 1_050_000_000, 1_340_000_000]: add(h, ns)
    assert measured_source_velocity(h, 1_200_000_000) is None
    assert measured_source_velocity(h, 1_400_000_000) is None


def test_relocation_and_insufficient_measured_history_still_reject():
    h = EgoHistory()
    add(h, 1_000_000_000)
    assert measured_source_velocity(h, 1_000_000_000) is None
    assert h.add(1_200_000_000, (300., 0., 0.), 0.)
    assert measured_source_velocity(h, 1_200_000_000) is None


def test_relative_sample_never_changes_absolute_track_covariance_source_or_safety():
    h = EgoHistory()
    for ns in [1_000_000_000, 1_050_000_000, 1_340_000_000, 1_390_000_000, 1_440_000_000]: add(h, ns)
    stamp = 1_420_000_000
    track = dict(usable=True, velocity_xy_mps=[3., 0.], covariance=np.eye(4).tolist(),
                 observed_ns=stamp, center_xy=[20., 0.])
    saved = deepcopy(track)
    value = dict(ready=True, source_stamp_ns=stamp, source_age_s=.2,
                 ego_source_pose=[(0., 0., 0.), 100.], tracks=[track])
    apply_source_speed(value, measured_source_velocity(h, stamp))
    assert value['ready'] and value['source_stamp_ns'] == stamp and value['source_age_s'] == .2
    assert all(track[k] == v for k, v in saved.items())
    assert track['relative_velocity_xy_mps'] == pytest.approx([1., 0.])
    apply_source_speed(value, None)
    assert not value['ready'] and not track['usable']


def test_existing_independent_tracking_fault_cannot_be_cleared_by_velocity_pair():
    h = EgoHistory()
    for i in range(20): add(h, 1_000_000_000+i*50_000_000)
    value = dict(ready=False, reason='TRACKING_SOURCE_STALE', source_stamp_ns=1_800_000_000,
                 ego_source_pose=[(0., 0., 0.), 100.], tracks=[])
    apply_source_speed(value, measured_source_velocity(h, 1_800_000_000))
    assert not value['ready'] and value['reason'] == 'TRACKING_SOURCE_STALE'


def test_original_maximum_measured_velocity_and_invalid_model_still_reject():
    h = EgoHistory()
    for i in range(20): add(h, 1_000_000_000+i*50_000_000, speed=40.)
    assert measured_source_velocity(h, 1_800_000_000) is None
    assert measured_source_velocity(h, 1_800_000_000, acceleration_std_mps2=float('nan')) is None

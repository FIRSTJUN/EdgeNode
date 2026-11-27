"""D's 1 ms prior-pose support never changes the original source gates."""
import math

import pytest

from edgenode_dynamic_overtake.bounded_past_pose import (
    BASIS, BASE_OBSERVATION_PADDING_M, MAX_ACCELERATION_MPS2,
    MAX_ERROR_BOUND_M, MAX_PAST_DELTA_NS, MAX_YAW_ACCELERATION_RADPS2,
    REQUIRED_OBSERVATION_PADDING_M, BoundedPastPoseHistory, padding_contract,
    vehicle_observation_radius,
)
from edgenode_perception.pose_history import PoseHistory


def history():
    base=PoseHistory(max_gap_sec=.25)
    wrapped=BoundedPastPoseHistory(base,100.)
    base.add(1_000_000_000,(0.,0.,0.))
    wrapped.record_motion(1_000_000_000,1.,0.)
    base.add(1_100_000_000,(.1,0.,0.))
    wrapped.record_motion(1_100_000_000,1.,0.)
    return base,wrapped


def test_exact_and_existing_interpolation_are_byte_value_unchanged():
    base,wrapped=history()
    for source in (1_000_000_000,1_050_000_000,1_100_000_000):
        assert wrapped.sample(source)==base.sample(source)
    assert wrapped.uses==wrapped.rejections==0


def test_actual_r19_shape_accepts_only_original_prior_pose_with_bounded_error():
    base,wrapped=history()
    # No future bracket: the original prior pose is exactly 1 ms earlier.
    source=1_101_000_000
    value=wrapped.sample(source)
    assert value['pose']==base.rows[-1][1]
    assert value['nearest_delta_ms']==1.
    evidence=value['d_bounded_past_pose']
    assert evidence['basis']==BASIS and evidence['accepted'] is True
    assert evidence['delta_ns']==MAX_PAST_DELTA_NS
    assert evidence['total_error_bound_m']<=MAX_ERROR_BOUND_M
    assert evidence['source_stamp_ns']==source
    assert evidence['prior_pose_source_ns']==1_100_000_000
    assert evidence['source_stamp_unchanged'] is True
    assert wrapped.max_gap_ns==250_000_000
    assert wrapped.sample(source)==value
    assert wrapped.uses==1
    assert wrapped.snapshot()['accepted_source_ns']==[source]


@pytest.mark.parametrize('source',[1_101_000_001,1_102_000_000])
def test_more_than_one_millisecond_is_rejected(source):
    _base,wrapped=history()
    assert wrapped.sample(source) is None
    assert wrapped.uses==0


def test_future_only_pose_and_clock_regression_are_rejected():
    base=PoseHistory(max_gap_sec=.25)
    wrapped=BoundedPastPoseHistory(base,100.)
    assert wrapped.add(2_000_000_000,(0.,0.,0.)) is True
    wrapped.record_motion(2_000_000_000,0.,0.)
    assert wrapped.sample(1_999_000_000) is None
    assert wrapped.add(1_900_000_000,(0.,0.,0.)) is False
    assert list(wrapped.rows)==[(2_000_000_000,(0.,0.,0.))]


def test_missing_motion_and_excess_error_fail_closed():
    base=PoseHistory(max_gap_sec=.25)
    wrapped=BoundedPastPoseHistory(base,100.)
    wrapped.add(1_000_000_000,(0.,0.,0.))
    wrapped.add(1_100_000_000,(.1,0.,0.))
    assert wrapped.sample(1_101_000_000) is None
    assert wrapped.last['reason']=='D_PRIOR_POSE_MOTION_UNAVAILABLE'
    # A fast pose yaw change, not an uncertain reported angular twist, closes
    # the gate.  The reported twist is diagnostic-only for yaw permission.
    base.rows[-2]=(base.rows[-2][0],(0.,0.,0.))
    base.rows[-1]=(base.rows[-1][0],(.1,0.,.1))
    wrapped.record_motion(1_100_000_000,1.,0.)
    assert wrapped.sample(1_101_000_000) is None
    assert wrapped.last['reason']=='D_PRIOR_POSE_ERROR_BOUND_EXCEEDED'
    assert wrapped.last['total_error_bound_m']>MAX_ERROR_BOUND_M


def test_unknown_angular_twist_covariance_never_grants_yaw_permission():
    _base,wrapped=history()
    covariance=[0.]*36
    covariance[0]=.2898493838390169
    for index in (7,14,21,28,35):covariance[index]=1_000_000.
    wrapped.record_motion(1_100_000_000,1.2756,-3.6e-5,covariance,covariance)
    value=wrapped.sample(1_101_000_000)
    evidence=value['d_bounded_past_pose']
    assert evidence['reported_yaw_rate_used_for_permission'] is False
    assert evidence['twist_covariance_diagonal'][-1]==1_000_000.
    assert evidence['total_error_bound_m']<=MAX_ERROR_BOUND_M


def test_r19_source_3481_uses_only_its_sealed_original_prior_pose():
    base=PoseHistory(max_gap_sec=.25)
    wrapped=BoundedPastPoseHistory(base,vehicle_observation_radius(
        -60.,100.,-40.,40.,1.19,0.))
    older=1_795_579_083_353_000_000
    prior=1_795_579_083_480_000_000
    source=1_795_579_083_481_000_000
    wrapped.add(older,(201.28636534539575,1701.180408106404,
                       -1.5654833706324234))
    wrapped.add(prior,(201.28722619708924,1701.0184076758917,
                       -1.5654850700520526))
    covariance=[0.]*36
    for index,value in zip((0,7,14,21,28,35),
            (.2898493838390169,1e6,1e6,1e6,1e6,1e6)):
        covariance[index]=value
    pose_covariance=[0.]*36
    for index,value in zip((0,7,14,21,28,35),
            (.02002778587762246,.03987685851107972,1e6,1e6,1e6,
             .0008965809362904554)):
        pose_covariance[index]=value
    wrapped.record_motion(prior,1.2756119506274342,-3.611007196013816e-5,
                          covariance,pose_covariance)

    value=wrapped.sample(source)

    evidence=value['d_bounded_past_pose']
    assert value['pose']==base.rows[-1][1]
    assert evidence['source_stamp_ns']==source
    assert evidence['prior_pose_source_ns']==prior
    assert evidence['delta_ns']==1_000_000
    assert evidence['history_span_ns']==127_000_000
    assert evidence['reported_yaw_rate_used_for_permission'] is False
    assert evidence['total_error_bound_m']<.05
    assert evidence['maximum_observation_range_m']==pytest.approx(
        math.hypot(101.19,40.))
    assert evidence['required_total_observation_padding_m']==pytest.approx(.15)


def test_relocation_clear_drops_old_motion_support():
    _base,wrapped=history()
    assert wrapped.add(1_200_000_000,(100.,100.,0.)) is True
    wrapped.record_motion(1_200_000_000,0.,0.)
    assert len(wrapped.rows)==1
    assert wrapped.sample(1_201_000_000) is None
    assert set(wrapped.motion)=={1_200_000_000}


def test_safety_constants_are_tight_and_finite():
    assert MAX_PAST_DELTA_NS==1_000_000
    assert MAX_ERROR_BOUND_M==.05
    assert BASE_OBSERVATION_PADDING_M==.1
    assert REQUIRED_OBSERVATION_PADDING_M==pytest.approx(.15)
    assert MAX_ACCELERATION_MPS2==10.
    assert MAX_YAW_ACCELERATION_RADPS2==5.
    assert all(math.isfinite(v) for v in (MAX_ERROR_BOUND_M,MAX_PAST_DELTA_NS))


def test_vehicle_observation_radius_includes_fixed_sensor_translation():
    radius=vehicle_observation_radius(-60.,100.,-40.,40.,1.19,0.)
    assert radius==pytest.approx(math.hypot(101.19,40.))
    assert radius>max(math.hypot(x,y) for x in (-60.,100.) for y in (-40.,40.))
    with pytest.raises(ValueError):
        vehicle_observation_radius(1.,-1.,-1.,1.,0.,0.)


def test_opt_in_cannot_start_without_separately_reserved_padding():
    assert padding_contract(False,.1)==dict(enabled=False)
    with pytest.raises(ValueError,match='PADDING_UNRESERVED'):
        padding_contract(True,.149999)
    contract=padding_contract(True,.15)
    assert contract['extra_observation_padding_m']==.05
    assert contract['actual_observation_padding_m']==.15

"""D-only support for the fixed one-millisecond MORAI pose/source skew.

The completed detector still gets first refusal: exact source poses and the
existing bounded two-sided interpolation are returned byte-for-byte.  Only
when those are unavailable may one ORIGINAL, strictly earlier pose support a
cloud at most 1 ms later.  The support is rejected unless independent pose
motion and the original odometry twist fit inside a separately reserved
planning padding.  No source stamp, freshness deadline or interpolation gap
is changed.
"""
from bisect import bisect_right
from collections import deque
import math


BASIS = 'D_ORIGINAL_PRIOR_POSE_1MS_BOUNDED_V1'
MAX_PAST_DELTA_NS = 1_000_000
MAX_ERROR_BOUND_M = .05
BASE_OBSERVATION_PADDING_M = .1
REQUIRED_OBSERVATION_PADDING_M = BASE_OBSERVATION_PADDING_M + MAX_ERROR_BOUND_M
# These are deliberately above, never equal to, the preserved controller
# envelope.  At 20 km/h, L=2.84 m, |delta|=0.610865 rad,
# |delta_dot|=0.6 rad/s and |a|=9 m/s^2, the bicycle-model yaw-acceleration
# bound is 3.969 rad/s^2.  Rounding it to 5 and longitudinal acceleration to
# 10 keeps this exceptional one-millisecond support conservative.
MAX_ACCELERATION_MPS2 = 10.
MAX_YAW_ACCELERATION_RADPS2 = 5.


def _angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def vehicle_observation_radius(roi_min_x,roi_max_x,roi_min_y,roi_max_y,
                               offset_x_m,offset_y_m):
    """Maximum ROI radius about Ego, including the fixed sensor translation."""
    values=(roi_min_x,roi_max_x,roi_min_y,roi_max_y,offset_x_m,offset_y_m)
    if (not all(isinstance(value,(int,float)) and not isinstance(value,bool)
                and math.isfinite(value) for value in values)
            or roi_min_x>roi_max_x or roi_min_y>roi_max_y):
        raise ValueError('finite ordered ROI and sensor offset required')
    return max(math.hypot(x+offset_x_m,y+offset_y_m)
               for x in (roi_min_x,roi_max_x)
               for y in (roi_min_y,roi_max_y))


def padding_contract(enabled, actual_padding_m):
    if type(enabled) is not bool:
        raise ValueError('D_BOUNDED_PAST_POSE_REQUIRES_BOOLEAN')
    if not enabled:
        return dict(enabled=False)
    if (not isinstance(actual_padding_m,(int,float))
            or isinstance(actual_padding_m,bool)
            or not math.isfinite(actual_padding_m)
            or actual_padding_m+1e-12<REQUIRED_OBSERVATION_PADDING_M):
        raise ValueError('D_BOUNDED_PAST_POSE_PADDING_UNRESERVED')
    return dict(enabled=True,basis=BASIS,
                extra_observation_padding_m=MAX_ERROR_BOUND_M,
                required_observation_padding_m=REQUIRED_OBSERVATION_PADDING_M,
                actual_observation_padding_m=float(actual_padding_m),
                collision_clearances_unchanged=True,
                source_freshness_unchanged=True)


class BoundedPastPoseHistory:
    """Wrap ``PoseHistory`` without changing its normal interpolation."""

    def __init__(self, history, maximum_observation_range_m):
        if (not math.isfinite(maximum_observation_range_m)
                or maximum_observation_range_m <= 0.):
            raise ValueError('positive finite observation range required')
        self.history = history
        self.maximum_observation_range_m = float(maximum_observation_range_m)
        self.motion = {}
        self.uses = 0
        self.accepted_sources = deque(maxlen=64)
        self.rejections = 0
        self.last = None

    @property
    def rows(self):
        return self.history.rows

    @property
    def max_gap_ns(self):
        return self.history.max_gap_ns

    def clear(self):
        self.history.clear()
        self.motion.clear()
        self.accepted_sources.clear()

    def add(self, stamp_ns, pose):
        added = self.history.add(stamp_ns, pose)
        if added:
            retained = {row[0] for row in self.history.rows}
            self.motion = {key: value for key, value in self.motion.items()
                           if key in retained}
        return added

    def record_motion(self, stamp_ns, speed_mps, yaw_rate_radps,
                      twist_covariance=(), pose_covariance=()):
        if (type(stamp_ns) is not int or stamp_ns <= 0
                or not all(math.isfinite(value)
                           for value in (speed_mps, yaw_rate_radps))
                or speed_mps < 0.):
            return False
        if not self.rows or self.rows[-1][0] != stamp_ns:
            return False
        def covariance(values):
            values=tuple(values)
            return (values if len(values)==36 and all(math.isfinite(v) for v in values)
                    and all(values[i]>=0. for i in (0,7,14,21,28,35)) else None)
        self.motion[stamp_ns] = dict(
            reported_speed_mps=float(speed_mps),
            reported_yaw_rate_radps=float(yaw_rate_radps),
            twist_covariance=covariance(twist_covariance),
            pose_covariance=covariance(pose_covariance))
        retained = {row[0] for row in self.rows}
        self.motion = {key: value for key, value in self.motion.items()
                       if key in retained}
        return True

    def sample(self, stamp_ns):
        normal = self.history.sample(stamp_ns)
        if normal is not None:
            return normal
        if type(stamp_ns) is not int or stamp_ns <= 0:
            return None
        rows = list(self.rows)
        index = bisect_right([row[0] for row in rows], stamp_ns)
        if index < 2:
            return None
        previous_ns, previous_pose = rows[index - 1]
        delta_ns = stamp_ns - previous_ns
        if not 0 < delta_ns <= MAX_PAST_DELTA_NS:
            return None
        older_ns, older_pose = rows[index - 2]
        history_ns = previous_ns - older_ns
        if not 0 < history_ns <= self.max_gap_ns:
            self.rejections += 1
            self.last = dict(source_stamp_ns=stamp_ns,
                             prior_pose_source_ns=previous_ns,
                             accepted=False, reason='D_PRIOR_POSE_HISTORY_GAP')
            return None
        reported = self.motion.get(previous_ns)
        if reported is None:
            self.rejections += 1
            self.last = dict(source_stamp_ns=stamp_ns,
                             prior_pose_source_ns=previous_ns,
                             accepted=False, reason='D_PRIOR_POSE_MOTION_UNAVAILABLE')
            return None
        history_s = history_ns / 1e9
        measured_speed = math.dist(older_pose[:2], previous_pose[:2]) / history_s
        measured_yaw_rate = abs(_angle(previous_pose[2] - older_pose[2])) / history_s
        # Unknown MORAI angular-twist covariance is common (1e6 on the yaw
        # diagonal), so it must not grant this support.  Bound the endpoint
        # yaw rate from two ORIGINAL poses plus the preserved vehicle dynamics.
        # Reported speed can only enlarge, never reduce, the translational bound.
        speed = max(reported['reported_speed_mps'],
                    measured_speed+.5*MAX_ACCELERATION_MPS2*history_s)
        yaw_rate = measured_yaw_rate+.5*MAX_YAW_ACCELERATION_RADPS2*history_s
        delta_s = delta_ns / 1e9
        translation = speed * delta_s + .5 * MAX_ACCELERATION_MPS2 * delta_s ** 2
        rotation = self.maximum_observation_range_m * (
            yaw_rate * delta_s + .5 * MAX_YAW_ACCELERATION_RADPS2 * delta_s ** 2)
        error_bound = translation + rotation
        evidence = dict(
            basis=BASIS, source_stamp_ns=stamp_ns,
            prior_pose_source_ns=previous_ns, delta_ns=delta_ns,
            history_span_ns=history_ns,
            reported_speed_mps=reported['reported_speed_mps'],
            reported_yaw_rate_radps=reported['reported_yaw_rate_radps'],
            measured_speed_mps=measured_speed,
            measured_yaw_rate_radps=measured_yaw_rate,
            bounded_speed_mps=speed,bounded_yaw_rate_radps=yaw_rate,
            reported_yaw_rate_used_for_permission=False,
            twist_covariance_diagonal=([reported['twist_covariance'][i]
                for i in (0,7,14,21,28,35)]
                if reported['twist_covariance'] is not None else None),
            pose_covariance_diagonal=([reported['pose_covariance'][i]
                for i in (0,7,14,21,28,35)]
                if reported['pose_covariance'] is not None else None),
            maximum_observation_range_m=self.maximum_observation_range_m,
            translation_error_bound_m=translation,
            rotation_error_bound_m=rotation,
            total_error_bound_m=error_bound,
            required_extra_observation_padding_m=MAX_ERROR_BOUND_M,
                    required_total_observation_padding_m=REQUIRED_OBSERVATION_PADDING_M,
            source_stamp_unchanged=True, interpolation_gap_unchanged=True)
        if not math.isfinite(error_bound) or error_bound > MAX_ERROR_BOUND_M:
            self.rejections += 1
            self.last = dict(evidence, accepted=False,
                             reason='D_PRIOR_POSE_ERROR_BOUND_EXCEEDED')
            return None
        # Pair admission and actual cloud processing may query the same source.
        # Count a source once so the runtime diagnostic is a frame count, not a
        # callback-call count.  The returned pose/evidence remains identical.
        if stamp_ns not in self.accepted_sources:
            self.uses += 1
            self.accepted_sources.append(stamp_ns)
        self.last = dict(evidence, accepted=True, reason='')
        return dict(pose=previous_pose, span_ms=None,
                    nearest_delta_ms=delta_ns / 1e6,
                    d_bounded_past_pose=self.last)

    def snapshot(self):
        return dict(basis=BASIS, enabled=True,
                    maximum_past_delta_ns=MAX_PAST_DELTA_NS,
                    maximum_error_bound_m=MAX_ERROR_BOUND_M,
                    baseline_observation_padding_m=BASE_OBSERVATION_PADDING_M,
                    required_total_observation_padding_m=REQUIRED_OBSERVATION_PADDING_M,
                    original_interpolation_max_gap_ns=self.max_gap_ns,
                    uses=self.uses, rejections=self.rejections,
                    accepted_source_ns=list(self.accepted_sources),
                    last=self.last, source_stamps_unchanged=True,
                    freshness_thresholds_unchanged=True)

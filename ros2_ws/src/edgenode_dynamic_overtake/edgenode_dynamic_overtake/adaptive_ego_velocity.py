"""D opt-in measured displacement when the nominal past endpoint is unpaired.

Current source pose interpolation retains its unchanged 250ms maximum gap.
Fallback uses an actually received past ROS position, never an extrapolated
pose, simulator speed, Actor truth, receipt time or rewritten source epoch.
Absolute object velocities/covariances and all physical safety checks remain
in the existing tracker/planner; this supplies the relative-speed transaction.
"""
from bisect import bisect_left
import math

from .source_ego_speed import source_raw_position_velocity

BASIS = 'RAW_EGO_POSITION_ADAPTIVE_MEASURED_DISPLACEMENT_0_15_TO_0_45S'


def measured_source_velocity(history, stamp, *, acceleration_std_mps2=1.5):
    if not math.isfinite(acceleration_std_mps2) or acceleration_std_mps2 < 0:
        return None
    nominal = source_raw_position_velocity(history, stamp)
    if nominal is not None:
        return nominal
    if type(stamp) is not int:
        return None
    current = history.sample(stamp)
    if current is None:
        return None
    rows = list(history.rows)
    candidates = [(ns, pose) for ns, pose, _ in rows
                  if 150_000_000 <= stamp-ns <= 450_000_000]
    if not candidates:
        return None
    previous_ns, previous = min(candidates,
                               key=lambda row: (abs(stamp-row[0]-300_000_000), row[0]))
    interval = (stamp-previous_ns)/1e9
    velocity = [(a-b)/interval for a, b in zip(current[0][:2], previous[:2])]
    speed = math.hypot(*velocity)
    if not all(math.isfinite(v) for v in velocity) or speed > 30.:
        return None
    i = bisect_left([row[0] for row in rows], stamp)
    current_bracket = ([stamp, stamp] if i < len(rows) and rows[i][0] == stamp
                       else [rows[i-1][0], rows[i][0]])
    return dict(speed_mps=speed, velocity_xy_mps=velocity,
                source_bracket_ns=[previous_ns, stamp],
                current_pose_source_bracket_ns=current_bracket,
                baseline_original_source_ns=previous_ns,
                measurement_interval_s=interval,
                nominal_interval_s=.3,
                baseline_window_effect_std_mps=acceleration_std_mps2*abs(interval-.3)/2,
                basis=BASIS,
                fallback_reason='NOMINAL_PAST_ENDPOINT_UNPAIRED_USE_MEASURED_ORIGINAL_ENDPOINT',
                source_pose_interpolation_max_gap_ns=history.max_gap_ns,
                source_clock_unchanged=True)

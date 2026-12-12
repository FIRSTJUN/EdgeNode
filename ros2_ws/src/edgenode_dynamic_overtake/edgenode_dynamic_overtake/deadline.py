"""Start expensive validation only when original input deadlines have slack.

Deferral publishes no new path or speed and never renews any input clock.
The existing watchdog and Control expiry remain active during the idle gap.
"""
from collections import deque
from statistics import median
import math


def active_source_budget(phase,estimate,minimum_slack_s=0.):
    """D 선택적 시작 여유. 실제 source 한도와 최종 검사는 바꾸지 않는다."""
    if (not math.isfinite(estimate) or estimate<0. or
            not math.isfinite(minimum_slack_s) or
            not (minimum_slack_s==0. or .2<=minimum_slack_s<=.45)):
        raise ValueError('D_ACTIVE_SOURCE_SLACK_INVALID')
    # The configured floor belongs to an already active maneuver. Requiring
    # it before admission can permanently starve ENTRY when rear evidence is
    # delivered with less remaining lifetime. Admission instead reserves its
    # measured cost and repeats the live rear proof at the commit boundary.
    return max(estimate,minimum_slack_s)if phase=='active'else estimate

class ValidationBudget:
    """Recent measured cost, expiring independently of successful execution.

    A slow earlier callback cannot make future validation permanently idle.
    Use the recent median execution cost; a single CPU scheduling outlier must
    not prevent validation of later fresh inputs. This estimate grants no
    permission: final source-time admission and physical checks are unchanged.
    This is scheduling only; all original deadline checks still grant or
    reject the resulting command using its unchanged source clocks.
    """
    def __init__(self,initial,minimum,window_s=2.):
        self.initial=initial;self.minimum=minimum;self.window_s=window_s;self.costs=deque(maxlen=8)
    def estimate(self,now):
        while self.costs and self.costs[0][0]<now-self.window_s:self.costs.popleft()
        return max(self.minimum,(median([cost for _,cost in self.costs]) if self.costs else self.initial)+.02)
    def record(self,now,cost):self.costs.append((now,cost))


def validation_phase(planner):
    if getattr(planner,'dynamic',None) is not None:return 'active'
    pending=getattr(planner,'_proposal_future',None)
    return 'admission' if pending is not None and pending.done() else 'normal'

def raw_remaining_seconds(node,now_ns):
    """Deadline shared by every plan: current raw LiDAR and Ego pose only."""
    guard=node.sensor_guard;status,_,receipt,steady=guard.matched
    deadlines=[status['source_stamp_ns']+guard.max_age_ns,status['frame_received_ns']+guard.timeout_ns,receipt+guard.timeout_ns,guard.status['published_ns']+guard.timeout_ns,node.latest_pose_stamp_ns+guard.max_age_ns]
    remaining=min((deadline-now_ns)/1e9 for deadline in deadlines)
    remaining=min(remaining,(steady+guard.timeout_ns-guard.steady_time_ns())/1e9)
    return remaining

def remaining_seconds(node,now_ns):
    remaining=raw_remaining_seconds(node,now_ns)
    guard=node.sensor_guard
    value=node.traffic;source=value.get('source_stamp_ns');coverage=node.coverage()
    if not value.get('ready') or type(source)is not int or not coverage.get('auxiliary_ready'):return None
    remaining=min(remaining,(source+guard.max_age_ns-now_ns)/1e9,(coverage['auxiliary_source_ns']+guard.max_age_ns-now_ns)/1e9,(coverage['evidence_published_ns']+guard.timeout_ns-now_ns)/1e9)
    for row in coverage.get('rear_sensors',[]):remaining=min(remaining,(row['ray'].source_ns+guard.max_age_ns-now_ns)/1e9)
    return remaining

def admission_remaining_seconds(node,now_ns):
    """Reserve owner work while rear proof is reacquired at commit.

    Raw collision geometry, pose and tracking must cover the measured owner
    work. Rear rays are excluded only from this scheduling reserve because
    admission repeats their unchanged 0.6 s physical proof immediately before
    ENTRY. No source clock is renewed here.
    """
    remaining=raw_remaining_seconds(node,now_ns)
    value=node.traffic;source=value.get('source_stamp_ns')
    if not value.get('ready') or type(source)is not int:return None
    return min(remaining,(source+500_000_000-now_ns)/1e9)

def should_defer(node,now_ns,budget_s):
    # A fault/expired input must reach the unchanged stop logic immediately.
    if node.sensor_reason(now_ns) or node._sensor_pause is not None:return False,None
    remaining=remaining_seconds(node,now_ns)
    return remaining is not None and 0.<remaining<budget_s,remaining

def should_defer_raw(node,now_ns,budget_s):
    """Reserve NORMAL raw/path safety without waiting for lateral evidence.

    Tracking, rear rays and auxiliary views remain mandatory for dynamic
    admission and every active maneuver.  They are not inputs to the native
    lane's current-raw collision, road, braking-distance or curvature checks.
    """
    if node.sensor_reason(now_ns) or node._sensor_pause is not None:return False,None
    remaining=raw_remaining_seconds(node,now_ns)
    return 0.<remaining<budget_s,remaining

def should_defer_admission(node,now_ns,budget_s):
    if node.sensor_reason(now_ns) or node._sensor_pause is not None:return False,None
    remaining=admission_remaining_seconds(node,now_ns)
    return remaining is not None and 0.<remaining<budget_s,remaining


def deadline_basis_for_phase(phase,raw_normal_deadline):
    """Select only the clocks consumed by the transaction being run.

    A forced current-lane FOLLOW after optional admission cancellation is a
    raw NORMAL transaction even though a completed lateral proposal keeps the
    scheduler's phase label at ``admission``.  It must not be withheld by the
    older tracking/rear clock that caused the optional cancellation.
    """
    if raw_normal_deadline:return 'raw'
    if phase=='admission':return 'admission'
    return 'all'


class PlanningTransactionDeferred(BaseException):
    """Internal cancellation, not a failed safety check or motion permission.

    Like asyncio cancellation it must cross the preserved generic Exception
    rejection handler. Only the D owner catches this exact type, grants no new
    motion path/positive speed, and rechecks the ORIGINAL sensor/distance/watchdog contracts.
    All ordinary faults retain the original rejection/STOP behavior.
    """

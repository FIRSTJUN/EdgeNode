"""Expose planning's signal decision to the ABC selector, without path authority."""
import json
import math
from collections import deque
from copy import copy
from concurrent.futures import ThreadPoolExecutor

from edgenode_behavior_msgs.msg import BehaviorPlan
from std_msgs.msg import String

from .map_matcher import angle_difference_deg, closest_point_on_link
from .signal_control import SignalControl
from .route_stopline_fallback import map_associations, route_stopline_candidates
from .traffic_light_gate import finite, route_digest


def route_view(route, links):
    """Index the planner's actual (possibly corrected or resumed) polyline."""
    points = route['points']
    ranges = []
    cursor = 0
    for key in route['link_ids']:
        native = links[key]['points']
        first = cursor
        if ranges and points[cursor][:2] != native[0][:2]:
            first += 1
        if first >= len(points) or points[first][:2] != native[0][:2]:
            raise ValueError('ROUTE_LINK_START_MISMATCH:' + key)
        cursor = first + 1
        while cursor < len(points) and points[cursor][:2] != native[-1][:2]:
            cursor += 1
        if cursor >= len(points):
            raise ValueError('ROUTE_LINK_END_MISMATCH:' + key)
        ranges.append((first, cursor))
    if not ranges or cursor != len(points) - 1:
        raise ValueError('ROUTE_RANGE_INCOMPLETE')
    return dict(route, link_point_ranges=ranges)


def integrated_control(catalog, mgeo, hdmap):
    """Settings of morai_integrated and autonomy_camera_baseline at 347b846."""
    control = SignalControl(
        catalog, mgeo_dir=mgeo, boundary_dir=hdmap, require_lamp_fusion=False,
        morai_straight_speed_trial=False, morai_straight_sign_trial=False,
        reviewed_clear_speed_kmh=60.)
    gate = control.gate
    gate.camera_first_unreviewed = bool(getattr(gate, 'road_limits', None))
    gate.morai_unprotected_right = gate.camera_first_unreviewed
    gate.morai_small_signal_recovery = False
    gate.stop_only = True
    control.normal_road = True
    control.camera_frame_id = 'Camera-4'
    return control


def prepare_route(route, links, waypoints, gate):
    """Build the original geometry cache off the planning timer, without live state."""
    view = route_view(route, links)
    identity = (route_digest(view['points']), tuple(view['link_ids']))
    key = (identity, waypoints, tuple(view['link_point_ranges']), gate.camera_first_unreviewed)
    markings = route_stopline_candidates(view, gate.road_limits)
    entries = map_associations(gate.config, view, gate.road_limits,
                               camera_first=gate.camera_first_unreviewed)
    return view, markings, (key, entries)


class SignalBridge:
    """Consume one coherent planning tick instead of joining asynchronous topics."""

    def __init__(self, node, catalog, mgeo, hdmap):
        self.clock = node.get_clock()
        self.cap = node.create_publisher(String, '/traffic_light/speed_cap', 10)
        self.state = node.create_publisher(String, '/traffic_light/state', 10)
        self.gate = node.create_publisher(String, '/planning/traffic_light_gate', 10)
        self.control = integrated_control(catalog, mgeo, hdmap)
        self.matcher = copy(node.map_matcher)
        self.overtake_plan = None
        self.plan_subscription = node.create_subscription(
            BehaviorPlan, '/behavior/selected_plan', self.observe_plan, 1)
        self.speed = None
        self.speed_ns = 0
        self.source_route = self.route = None
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='signal_geometry')
        self.pending = None
        self.history = deque(maxlen=10)
        self.first_crossing_failure = None
        self.camera_error = 'SIGNAL_CAMERA_NO_FRAME'
        self.camera_stamp = 0
        self.camera_subscription = node.create_subscription(
            String, '/recognition/traffic_light/detections', self.observe_camera, 1)

    def observe_velocity(self, speed_mps):
        self.speed = speed_mps * 3.6
        if -.01 < self.speed < 0.:
            self.speed = 0.

    def observe_camera(self, message):
        now = self.clock.now().nanoseconds
        self.control.observe_detection(message.data, now)
        frame = self.control.gate.payload
        if not frame:
            self.camera_error = 'SIGNAL_CAMERA_INVALID_PAYLOAD'
            return
        stamp = frame['source_stamp_ns']
        if (frame['frame_id'] != self.control.camera_frame_id
                or frame['image_size'] != [640, 480]):
            self.camera_error = 'SIGNAL_CAMERA_CALIBRATION_MISMATCH'
        elif type(stamp) is not int or stamp <= self.camera_stamp or stamp > now:
            self.camera_error = 'SIGNAL_CAMERA_INVALID_TIMESTAMP'
        else:
            self.camera_stamp = stamp
            self.camera_error = None

    def take_pending_camera(self):
        """Read the depth-one DDS inbox before deciding, in the same exclusive group.

        A busy planning timer can run ahead of the subscriber callback. An empty
        inbox never refreshes the source stamp or repeats a detection.
        """
        sub = self.camera_subscription
        try:
            with sub.handle:
                taken = sub.handle.take_message(sub.msg_type, sub.raw)
        except Exception as exc:
            self.camera_error = 'SIGNAL_CAMERA_TRANSPORT_ERROR:' + type(exc).__name__
            return
        if taken is not None:
            self.observe_camera(taken[0])

    def observe_plan(self, plan):
        self.overtake_plan = plan if (
            plan.module_id == 'phase_d_dynamic' and plan.valid and plan.active
            and not plan.common_stop
            and (plan.control_state in ('D_ENTRY', 'D_PASS', 'D_RETURN')
                 or (plan.control_state == 'D_SAFE_STOP' and plan.target_speed_kmh == 0.))
            and plan.header.frame_id == plan.path.header.frame_id == 'map'
            and plan.header.stamp == plan.path.header.stamp
            and len(plan.path.poses) >= 2) else None

    def overtake_match(self, pose, original, link):
        """Bind a selected passing path to its parallel mission lane for signal lookup."""
        plan = self.overtake_plan
        adjacent = self.matcher.links_by_id.get(link)
        if plan is None or not adjacent or any(
                lane.get('link_type') not in ('6', 6) for lane in (original, adjacent)):
            return None
        stamp = plan.header.stamp.sec * 10**9 + plan.header.stamp.nanosec
        if stamp <= 0 or not 0 <= self.clock.now().nanoseconds - stamp <= 600_000_000:
            return None
        if not any(original.get(side + '_lane_change_dst_link_idx') == link
                   and adjacent.get(back + '_lane_change_dst_link_idx') == original['idx']
                   for side, back in (('left', 'right'), ('right', 'left'))):
            return None
        # A separately controlled lane cannot inherit another lane's light.
        if any(h['link_id'] == link for h in self.control.gate.road_limits.vehicle_signal_heads):
            return None
        points = [(p.pose.position.x, p.pose.position.y) for p in plan.path.poses]
        if not all(math.isfinite(v) for p in points for v in p):
            return None
        x, y, yaw = pose
        path_error, path_heading = closest_point_on_link(x, y, {'points': points})
        distance, heading = closest_point_on_link(x, y, adjacent)
        _, route_heading = closest_point_on_link(x, y, original)
        if (path_error > 1. or distance > min(1., self.matcher.max_match_distance_m)
                or angle_difference_deg(route_heading, heading) > 10.
                or angle_difference_deg(path_heading, math.degrees(yaw)) > 10.
                or angle_difference_deg(heading, math.degrees(yaw)) > self.matcher.max_heading_diff_deg):
            return None
        return dict(link_id=original['idx'], distance=distance,
                    heading_diff=angle_difference_deg(route_heading, math.degrees(yaw)))

    def route_match(self, pose, segment, current_link=None):
        """Resolve coincident connectors using the active global segment.

        The unrestricted match may name a sibling at a fork. Re-run the
        same matcher on the directed route segment, with its original
        distance, heading and search bounds. Never modify A's match.
        """
        if type(segment) is not int:
            raise ValueError('SIGNAL_ROUTE_SEGMENT_MISSING')
        matches = [key for key, (start, end) in zip(
            self.route['link_ids'], self.route['link_point_ranges'])
            if start <= segment < end and key in self.matcher.links_by_id]
        self.matcher.links = [self.matcher.links_by_id[key] for key in matches]
        result = self.matcher.match(pose[0], pose[1], math.degrees(pose[2]))
        if not result and len(self.matcher.links) == 1:
            result = self.overtake_match(pose, self.matcher.links[0], current_link)
        if not result:
            raise ValueError('SIGNAL_ROUTE_GEOMETRY_UNVERIFIED')
        return result

    def evaluate(self, route, links, waypoints, progress, pose, stamp,
                 match, status, link, distance, heading, local_points, segment):
        control = self.control
        if not control.reviewed:
            raise ValueError(control.configuration_failure)
        if not control.gate.camera_first_unreviewed:
            raise ValueError('SIGNAL_MAP_GEOMETRY_UNAVAILABLE')
        if not route or status != 'GLOBAL_PATH_READY':
            raise ValueError('SIGNAL_ROUTE:' + str(status))
        if route is not self.source_route:
            if self.pending is not None:
                self.pending.cancel()
            self.pending = self.worker.submit(
                prepare_route, route, links, tuple(waypoints or ()), control.gate)
            self.source_route = route
            self.route = None
            self.history.clear()
            self.first_crossing_failure = None
            control.gate.reset()
        if self.route is None:
            if not self.pending.done():
                raise ValueError('SIGNAL_ROUTE_PREPARING')
            self.route, control.gate.route_stopline_index, control.gate._fallback_cache = (
                self.pending.result())
            self.pending = None
        if match != 'MATCHED' or not link:
            raise ValueError('SIGNAL_MAP_MATCH:' + str(match))
        if not local_points:
            raise ValueError('SIGNAL_LOCAL_PATH_MISSING')
        if not pose or not all(finite(v) for v in pose):
            raise ValueError('SIGNAL_INVALID_POSE')
        for key, value in (('PROGRESS', progress), ('DISTANCE', distance),
                           ('HEADING', heading), ('SPEED', self.speed)):
            if not finite(value):
                raise ValueError('SIGNAL_INVALID_' + key)
        now = self.clock.now().nanoseconds
        if not stamp or not 0 <= now - stamp <= 600_000_000:
            raise ValueError('SIGNAL_ODOMETRY_STALE')
        if self.camera_error:
            raise ValueError(self.camera_error)
        if not 0 <= now - self.camera_stamp <= 500_000_000:
            raise ValueError('SIGNAL_CAMERA_STALE')
        if link not in self.route['link_ids']:
            match_result = self.route_match(pose, segment, link)
            link = match_result['link_id']
            distance = match_result['distance']
            heading = match_result['heading_diff']
        # Fresh empty predictions are forwarded unchanged, including when
        # an already-entered intersection temporarily hides the signal head.
        proof = control.gate.entry_evidence
        interrupted = control.gate.interrupted_entry
        previous_progress = control.gate.last_progress
        previous_time = control.gate.last_now
        decision = control.decision(
            route=self.route, progress=progress, speed_kmh=self.speed,
            speed_stamp=self.speed_ns, now=now, heading_diff=heading, waypoints=waypoints,
            ego_yaw=pose[2], camera_pose=pose, local_points=local_points,
            current_link=link, map_distance=distance, path_verified=True)
        decision['signal_route_link'] = link
        if decision.get('reason') == 'PROGRESS_DISCONTINUITY':
            decision['input_values'] = dict(
                delta_m=progress-previous_progress, elapsed_s=(now-previous_time)/1e9,
                odometry_kmh=self.speed, odometry_age_ms=(now-stamp)/1e6,
                segment=segment)
        if decision.get('reason') == 'UNVERIFIED_STOP_LINE_CROSSING':
            # The gate consumes its proof on the first failed tick. Preserve that
            # tick for inspection without feeding this snapshot back into it.
            if self.first_crossing_failure is None:
                self.first_crossing_failure = dict(
                    stamp_ns=now, link=link, line=decision.get('stop_line_id'),
                    front_m=decision.get('front_distance_to_stopline_m'),
                    camera_stamp_ns=self.camera_stamp,
                    permission=permission_details(proof, now),
                    interrupted=permission_details(interrupted[0], now) if interrupted else None,
                    previous_ticks=list(self.history))
            decision['first_crossing_failure'] = self.first_crossing_failure
        else:
            self.first_crossing_failure = None
        if decision.get('reason') == 'POSE_OR_SPEED_INVALID':
            decision['input_values'] = dict(odometry_kmh=self.speed, progress_m=progress,
                                            heading_diff_deg=heading, stamp_ns=stamp)
        return decision

    def publish(self, route, links, waypoints, progress, pose, stamp,
                match, status, link, distance, heading, local_points, segment):
        try:
            self.take_pending_camera()
            decision = self.evaluate(route, links, waypoints, progress, pose, stamp,
                                     match, status, link, distance, heading, local_points, segment)
            cap = self.control.limit(self.control.reviewed_clear_speed_kmh, decision)
            detail = json.dumps(decision, allow_nan=False)
        except (AttributeError, IndexError, KeyError, TypeError, ValueError, ArithmeticError) as exc:
            cap = 0.
            decision = dict(reason=str(exc), phase='INPUT_FAULT', hold=True)
            detail = json.dumps(decision)
        now = self.clock.now().nanoseconds
        self.history.append(dict(stamp_ns=now, camera_stamp_ns=self.camera_stamp,
                                 link=decision.get('signal_route_link', link),
                                 line=decision.get('stop_line_id'), reason=decision.get('reason'),
                                 front_m=decision.get('front_distance_to_stopline_m'),
                                 state=decision.get('state'), evidence=decision.get('evidence_reason'),
                                 track=decision.get('selected_track_id')))
        envelope = dict(schema=1, source='traffic_light', published_stamp_ns=now,
                        active=True, cap_kmh=cap, hold=bool(decision['hold']),
                        state=decision['phase'], reason=decision.get('reason'),
                        current_link=link, camera_stamp_ns=self.camera_stamp)
        envelope['valid_until_ns'] = (now + 500_000_000 if cap == 0. else
                                      min(self.camera_stamp + 500_000_000, stamp + 600_000_000, self.speed_ns + 600_000_000))
        self.cap.publish(String(data=json.dumps(envelope, allow_nan=False)))
        self.state.publish(String(data=json.dumps(dict(envelope, decision=decision),
                                                  allow_nan=False)))
        self.gate.publish(String(data=detail))


def permission_details(proof, now):
    if not proof:
        return None
    key, distance, granted, source, green, track = proof
    return dict(key=key, front_m=distance, authorization_age_ms=(now-granted)/1e6,
                source_age_ms=(now-source)/1e6, confirmed_green=green, overhead_track=track)

"""ROS wrapper for path-aware pedestrian speed caps on the selected ABC path."""

import json
import math

import rclpy
from edgenode_behavior_msgs.msg import BehaviorPlan
from morai_ros2_msgs.msg import EgoVehicleStatus
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

from .person_distance_estimator_v3 import estimate_distance
from .person_distance_filter import PersonDistanceFilter
from .person_lateral_estimator import estimate_lateral
from .person_path_risk import PersonPathRiskTracker
from .person_postprocess import needs_ground_check
from .person_risk_zone import classify_zone
from .person_safety_manager import PersonSafetyManager
from .person_stop_decision import evaluate_stop
from .person_stopping_distance import calculate_stopping_distance


def edge_clipped_person_position_uncertain(box, confidence, image_width, distance_m):
    left, top, right, bottom = box
    # The box center is not a calibrated foot-point for a barely visible
    # strip at the frame edge. Keep near and stronger detections unchanged.
    return (distance_m >= 10. and confidence < .5
            and (left <= 1. or right >= image_width - 1.)
            and right - left <= 15.
            and right - left < .20 * (bottom - top))


class PersonSafetyNode(Node):
    def __init__(self):
        super().__init__('person_safety_node')
        for name, value in (
                ('detections_topic', '/perception/person/detections'),
                ('speed_cap_topic', '/pedestrian/speed_cap'),
                ('state_topic', '/pedestrian/state'),
                ('expected_frame_id', 'Camera-4'),
                ('expected_width', 1280), ('expected_height', 960),
                ('horizontal_fov_deg', 90.0), ('camera_offset_x_m', 1.85),
                ('input_timeout_sec', 0.5), ('plan_timeout_sec', 0.5),
                ('dynamic_overtaking_enabled', False)):
            self.declare_parameter(name, value)
        self.manager = PersonSafetyManager()
        self.distance_filter = PersonDistanceFilter(window_size=5)
        self.path_tracker = PersonPathRiskTracker()
        self.last_detection_stamp = -1
        self.previous_boxes = []
        self.speed = None
        self.speed_stamp = None
        self.pose = None
        self.pose_stamp = None
        self.selected = 'phase_a_normal'
        self.plans = {}
        self.last_diagnostics = {}
        self.cap_pub = self.create_publisher(
            String, self.get_parameter('speed_cap_topic').value, 10)
        self.state_pub = self.create_publisher(
            String, self.get_parameter('state_topic').value, 10)
        self.create_subscription(
            String, self.get_parameter('detections_topic').value,
            self.on_detections, qos_profile_sensor_data)
        self.create_subscription(
            EgoVehicleStatus, '/ego_vehicle_status', self.on_ego,
            qos_profile_sensor_data)
        self.create_subscription(
            Odometry, '/localization/odometry', self.on_odometry,
            qos_profile_sensor_data)
        self.create_subscription(
            BehaviorPlan, '/behavior/normal/plan',
            lambda message: self.on_plan('phase_a_normal', message), 10)
        self.create_subscription(
            BehaviorPlan, '/behavior/static/plan',
            lambda message: self.on_plan('phase_b_static', message), 10)
        dynamic_enabled = bool(
            self.get_parameter('dynamic_overtaking_enabled').value)
        if dynamic_enabled:
            self.create_subscription(
                BehaviorPlan, '/behavior/dynamic/plan',
                lambda message: self.on_plan('phase_d_dynamic', message), 10)
        selection_qos = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            String, ('/behavior/selected_motion_module' if dynamic_enabled
                     else '/behavior/selected_module'), self.on_selection,
            selection_qos)
        self.create_timer(0.1, self.publish_state)

    @staticmethod
    def stamp_ns(header):
        return header.stamp.sec * 10**9 + header.stamp.nanosec

    def on_ego(self, message):
        velocity = message.velocity
        if all(math.isfinite(value) for value in (velocity.x, velocity.y)):
            self.speed = math.hypot(velocity.x, velocity.y) * 3.6
            self.speed_stamp = self.stamp_ns(message.header)
        else:
            self.speed = self.speed_stamp = None

    def on_odometry(self, message):
        position = message.pose.pose.position
        orientation = message.pose.pose.orientation
        values = (position.x, position.y, orientation.x, orientation.y,
                  orientation.z, orientation.w)
        if not all(math.isfinite(value) for value in values):
            self.pose = self.pose_stamp = None
            return
        siny = 2.0 * (orientation.w*orientation.z
                     + orientation.x*orientation.y)
        cosy = 1.0 - 2.0 * (orientation.y**2 + orientation.z**2)
        self.pose = (position.x, position.y, math.atan2(siny, cosy))
        self.pose_stamp = self.stamp_ns(message.header)

    def on_plan(self, module, message):
        self.plans[module] = (message, self.get_clock().now().nanoseconds)

    def on_selection(self, message):
        try:
            selected = json.loads(message.data).get('selected_module')
        except (json.JSONDecodeError, AttributeError):
            return
        if selected in (
                'phase_a_normal', 'phase_b_static', 'phase_d_dynamic'):
            self.selected = selected

    def active_plan(self, now_ns):
        record = self.plans.get(self.selected)
        if record is None:
            return None, False
        message, receipt = record
        timeout = float(self.get_parameter('plan_timeout_sec').value) * 1e9
        if not 0 <= now_ns - receipt <= timeout:
            return None, False
        path = [(pose.pose.position.x, pose.pose.position.y)
                for pose in message.path.poses]
        finite_path = len(path) >= 2 and all(
            math.isfinite(value) for point in path for value in point)
        path_safe = (finite_path and bool(message.valid) and bool(message.active)
                     and not bool(message.common_stop)
                     and math.isfinite(float(message.target_speed_kmh))
                     and float(message.target_speed_kmh) > 0.05)
        return path if finite_path else None, path_safe

    def fresh_motion(self, now_ns):
        timeout = int(float(
            self.get_parameter('input_timeout_sec').value) * 1e9)
        return (self.speed is not None and self.speed_stamp is not None
                and self.pose is not None and self.pose_stamp is not None
                and 0 <= now_ns-self.speed_stamp <= timeout
                and 0 <= now_ns-self.pose_stamp <= timeout)

    def invalid(self, reason):
        self.distance_filter.reset()
        self.path_tracker.reset()
        self.manager.require_hold(reason)

    def on_detections(self, message):
        now_ns = self.get_clock().now().nanoseconds
        try:
            payload = json.loads(message.data)
        except (json.JSONDecodeError, TypeError):
            self.invalid('INVALID_DETECTION_MESSAGE')
            return
        stamp = payload.get('source_stamp_ns')
        if type(stamp) is not int or stamp <= 0:
            self.invalid('INVALID_DETECTION_TIMESTAMP')
            return
        if stamp == self.last_detection_stamp:
            return
        if stamp < self.last_detection_stamp:
            self.invalid('INVALID_DETECTION_SEQUENCE')
            return
        self.last_detection_stamp = stamp
        timeout = int(float(
            self.get_parameter('input_timeout_sec').value) * 1e9)
        expected_status = ('OK' if payload.get('detections') else 'NO_DETECTIONS')
        valid_payload = (
            payload.get('schema') == 1
            and payload.get('model_connected') is True
            and payload.get('full_frame_status') == 'EVALUATED'
            and payload.get('frame_id') == self.get_parameter(
                'expected_frame_id').value
            and payload.get('image_width') == self.get_parameter(
                'expected_width').value
            and payload.get('image_height') == self.get_parameter(
                'expected_height').value
            and isinstance(payload.get('detections'), list)
            and payload.get('status') == expected_status
            and 0 <= now_ns-stamp <= timeout)
        path, path_safe = self.active_plan(now_ns)
        if not valid_payload or not self.fresh_motion(now_ns) or path is None:
            self.invalid('INVALID_OR_STALE_INPUT')
            return
        people = []
        try:
            for detection in payload['detections']:
                if detection.get('class_id') != 0:
                    continue
                left, top, right, bottom = map(float, detection['box_xyxy'])
                confidence = float(detection['confidence'])
                if (not all(math.isfinite(value) for value in
                            (left, top, right, bottom, confidence))
                        or left >= right or top >= bottom
                        or not 0 <= confidence <= 1):
                    raise ValueError
                people.append((left, top, right, bottom, confidence,
                               detection.get('crop_confirmed')))
        except (KeyError, TypeError, ValueError):
            self.invalid('INVALID_PERSON_BOX')
            return

        observation = {'valid': True, 'person_count': len(people)}
        previous, self.previous_boxes = self.previous_boxes, people
        if not people:
            plan = self.plans[self.selected][0]
            observation['traffic_stop'] = (
                self.selected == 'phase_d_dynamic' and plan.valid and plan.active
                and not plan.common_stop and plan.target_speed_kmh == 0.
                and plan.control_state == 'D_SAFE_STOP'
                and plan.reason == 'D_PREDICTED_TRAFFIC_CONFLICT')
            self.path_tracker.reset()
            self.distance_filter.reset()
            filtered = self.distance_filter.update(
                {'status': 'NO_DETECTION'}, stamp/1e9)
            observation.update(
                clear_candidate=True, collision_risk=False, uncertain=False,
                status=filtered['status'], reason='NO_PERSON_OBSERVED')
            self.last_diagnostics = self.manager.update(
                observation, stamp, now_ns, path_safe)
            return

        estimated = []
        near = False
        far_or_uncertain = False
        edge_uncertain = False
        ground_uncertain = False
        for left, top, right, bottom, confidence, confirmed in people:
            result = estimate_distance(bottom-top)
            if result['status'] == 'NEAR_RANGE':
                near = True
            elif result['status'] != 'VALID_RANGE':
                far_or_uncertain = True
                continue
            if (confirmed is False and needs_ground_check(
                    (left, top, right, bottom), confidence,
                    payload['image_width'], payload['image_height']) and not any(
                    abs((left+right-a-c)/2) <= bottom-top
                    and abs(bottom-d) <= bottom-top
                    for a, _, c, d, *_ in previous)):
                # A single unsupported ground projection is uncertain.
                # Never use this observation to clear an existing hold.
                ground_uncertain = True
                continue
            if edge_clipped_person_position_uncertain(
                    (left, top, right, bottom), confidence,
                    payload['image_width'], result['decision_candidate_m']):
                edge_uncertain = True
                continue
            lateral = estimate_lateral(
                result['decision_candidate_m'], (left+right)/2.0,
                image_width=float(payload['image_width']),
                horizontal_fov_deg=float(self.get_parameter(
                    'horizontal_fov_deg').value),
                camera_offset_x=float(self.get_parameter(
                    'camera_offset_x_m').value))
            if lateral is not None:
                estimated.append({
                    'distance_m': result['decision_candidate_m'],
                    'image_lateral_m': lateral,
                    'confidence': confidence,
                    'box_xyxy': [left, top, right, bottom],
                })
        if near:
            observation.update(
                clear_candidate=False, collision_risk=True, uncertain=False,
                decision='HOLD_REQUIRED', reason='PERSON_TOO_CLOSE',
                evaluation_distance_m=0.1, stop_threshold_m=0.1,
                vehicle_speed_kmh=self.speed, status='NEAR_RANGE')
            self.last_diagnostics = self.manager.update(
                observation, stamp, now_ns, path_safe)
            return
        if not estimated:
            observation.update(
                clear_candidate=False, collision_risk=False, uncertain=True,
                status='FAR_OR_UNCERTAIN', reason=(
                    'GROUND_PROJECTION_UNCONFIRMED' if ground_uncertain else
                    'EDGE_CLIPPED_PERSON_MONITOR' if edge_uncertain
                    else 'FAR_PERSON_MONITOR' if far_or_uncertain
                    else 'PERSON_POSITION_UNCERTAIN'))
            self.last_diagnostics = self.manager.update(
                observation, stamp, now_ns, path_safe)
            return

        risk = self.path_tracker.evaluate(
            estimated, path, self.pose, self.speed, stamp)
        if risk is None:
            self.invalid('PERSON_PATH_ANALYSIS_FAILED')
            return
        collision = bool(risk['any_collision_risk'])
        if not collision:
            self.distance_filter.reset()
        evaluation_distance = min(
            risk['distance_m'], max(0.1, risk['path_along_m']))
        if collision:
            filtered = self.distance_filter.update({
                'status': 'VALID_RANGE',
                'decision_candidate_m': risk['distance_m'],
            }, stamp/1e9)
            if filtered['status'] != 'VALID_RANGE' or filtered['filtered_distance_m'] is None:
                self.invalid('PERSON_PATH_ANALYSIS_FAILED')
                return
            evaluation_distance = min(evaluation_distance, filtered['filtered_distance_m'])
        zone = classify_zone({
            'status': 'VALID_RANGE', 'position_status': 'ESTIMATED',
            'lateral_distance_m': risk['path_lateral_m'],
        })
        stopping = calculate_stopping_distance(max(self.speed, 3.0))
        decision = evaluate_stop({
            'analysis_status': 'CALCULATED',
            'test_stopping_distance_m': stopping['stopping_distance_m'],
            'risk_zone': zone,
            'filtered_distance_m': evaluation_distance,
            'decision_candidate_m': evaluation_distance,
        })
        observation.update({
            'clear_candidate': not (collision or edge_uncertain or ground_uncertain),
            'collision_risk': collision,
            'uncertain': (edge_uncertain or ground_uncertain) and not collision,
            'status': 'VALID_RANGE',
            'vehicle_speed_kmh': self.speed,
            'evaluation_distance_m': evaluation_distance,
            'risk_zone': zone,
            'path_along_m': risk['path_along_m'],
            'path_lateral_m': risk['path_lateral_m'],
            'path_lateral_velocity_mps': risk['path_lateral_velocity_mps'],
            'direction': risk['direction'],
            'decision': decision['decision'] if collision else 'PATH_CLEAR',
            'reason': (decision['reason'] if collision else
                       'GROUND_PROJECTION_UNCONFIRMED' if ground_uncertain else
                       'EDGE_CLIPPED_PERSON_MONITOR' if edge_uncertain else
                       'PERSON_OUTSIDE_PATH'),
            'stop_threshold_m': decision['stop_threshold_m'],
            'release_threshold_m': decision['release_threshold_m'],
            'confidence': risk['confidence'],
            'box_xyxy': risk['box_xyxy'],
        })
        self.last_diagnostics = self.manager.update(
            observation, stamp, now_ns, path_safe)

    def publish_state(self):
        now_ns = self.get_clock().now().nanoseconds
        state = self.manager.watchdog(now_ns)
        if self.last_diagnostics:
            state = {**self.last_diagnostics, **state}
        cap_frame = {
            'schema': 1,
            'source': 'pedestrian',
            'published_stamp_ns': now_ns,
            'active': bool(state['active']),
            'cap_kmh': state['cap_kmh'] if state['active'] else None,
            'state': state['state'],
            'reason': state['reason'],
        }
        self.cap_pub.publish(String(data=json.dumps(
            cap_frame, separators=(',', ':'), allow_nan=False)))
        state_frame = {**state, 'schema': 1, 'published_stamp_ns': now_ns}
        self.state_pub.publish(String(data=json.dumps(
            state_frame, separators=(',', ':'), allow_nan=False)))


def main(args=None):
    rclpy.init(args=args)
    node = PersonSafetyNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

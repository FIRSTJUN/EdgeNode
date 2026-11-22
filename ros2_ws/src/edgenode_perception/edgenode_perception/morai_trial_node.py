"""Read-only inputs, isolated trial outputs. Never publishes /ctrl_cmd."""
import json
import math
import time
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String, Float32, Bool
from .morai_trial import TrialPolicy, validate_stage_two


class MoraiTrialNode(Node):
    def __init__(self, node_name='pedestrian_morai_trial'):
        super().__init__(node_name)
        for key, default in [('enabled', False), ('stage', 1), ('input_timeout_s', .5), ('stage_one_record', '')]:
            self.declare_parameter(key, default)
        if self.get_parameter('stage').value not in (1, 2):
            raise ValueError('STAGE_3_BLOCKED: road/occupancy, perception and prior-stage evidence missing')
        if self.get_parameter('stage').value == 2 and not validate_stage_two(self.get_parameter('stage_one_record').value):
            raise ValueError('STAGE_2_BLOCKED: reviewed stationary stage-one log required')
        self.add_on_set_parameters_callback(self.validate_parameters)
        self.policy = TrialPolicy()
        self.data = {}
        self.times = {}
        self.emergency = True
        for key, kind, topic in [('diagnostic', String, '/perception/pedestrian_fusion_diagnostics'),
                                 ('path', Path, '/planning/local_path'),
                                 ('odom', Odometry, '/localization/odometry')]:
            self.create_subscription(kind, topic, lambda m, k=key: self.receive(k, m), 10)
        self.create_subscription(Bool, '/pedestrian_test/emergency_stop', self.estop, 10)
        self.status = self.create_publisher(String, '/pedestrian_test/status', 10)
        self.speed = self.create_publisher(Float32, '/pedestrian_test/target_speed', 10)
        self.output_path = self.create_publisher(Path, '/pedestrian_test/local_path', 10)
        self.reference_pub = self.create_publisher(Path, '/pedestrian_test/reference_path', 10)
        self.selected_pub = self.create_publisher(Path, '/pedestrian_test/selected_path', 10)
        self.previews = {s:self.create_publisher(Path, '/pedestrian_test/candidate_'+s, 10)
                         for s in ('left', 'right')}
        self.create_timer(.1, self.tick)

    def validate_parameters(self, parameters):
        locked = {'stage', 'stage_one_record'}
        return SetParametersResult(successful=not any(p.name in locked for p in parameters),
                                   reason='Stage/evidence are immutable; use separate trial launch')

    def receive(self, key, msg):
        self.data[key] = msg
        self.times[key] = time.monotonic()

    def estop(self, msg):
        # Latching; clearing requires restarting only this separate trial node.
        if msg.data:
            self.emergency = True

    def path_message(self, points, header):
        result = Path()
        result.header = header
        for i, (x, y) in enumerate(points):
            p = PoseStamped()
            p.header = header
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            a, b = points[max(0, i-1)], points[min(len(points)-1, i+1)]
            yaw = math.atan2(b[1]-a[1], b[0]-a[0])
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            result.poses.append(p)
        return result

    def tick(self):
        if not self.get_parameter('enabled').value:
            return
        now = time.monotonic()
        timeout = float(self.get_parameter('input_timeout_s').value)
        fresh = math.isfinite(timeout) and 0 < timeout <= .5 and all(
            k in self.times and 0 <= now-self.times[k] <= timeout for k in ('diagnostic', 'path', 'odom'))
        path_msg = self.data.get('path', Path())
        odom = self.data.get('odom', Odometry())
        try:
            diag = json.loads(self.data['diagnostic'].data, parse_constant=lambda v: (_ for _ in ()).throw(ValueError('NONFINITE_JSON: '+v))) if 'diagnostic' in self.data else {}
            ros_now = self.get_clock().now().nanoseconds*1e-9
            stamps = [path_msg.header.stamp, odom.header.stamp]
            fresh = fresh and all(0 <= ros_now-(s.sec+s.nanosec*1e-9) <= timeout for s in stamps)
            fresh = fresh and 0 <= ros_now-float(diag['stamp_s']) <= timeout
            fresh = fresh and bool(path_msg.header.frame_id) and path_msg.header.frame_id == odom.header.frame_id
            points = [(p.pose.position.x, p.pose.position.y) for p in path_msg.poses]
            pos = odom.pose.pose.position
            if not all(math.isfinite(v) for v in (pos.x, pos.y)):
                raise ValueError('INVALID_EGO')
            result = self.policy.evaluate(diag, points, (pos.x, pos.y), now, fresh, self.emergency)
            result['actual_vehicle_xy_m'] = [pos.x, pos.y]
            v = odom.twist.twist.linear
            result['ego_stopped_valid'] = bool(fresh and math.isfinite(v.x) and math.isfinite(v.y) and math.hypot(v.x, v.y) < .05)
        except Exception as exc:
            result = dict(state='STOP_HOLD', rejection_reasons=['INVALID_INPUT: '+str(exc)],
                          candidates={}, target_speed_kmh=0., actuation_enabled=False)
        result.update(mode='SHADOW_ONLY', stage=self.get_parameter('stage').value,
                      stamp_s=self.get_clock().now().nanoseconds*1e-9)
        for side, pub in self.previews.items():
            pub.publish(self.path_message(result['candidates'].get(side, {}).get('points', []), path_msg.header))
        self.reference_pub.publish(self.path_message(result.get('reference_points', []), path_msg.header))
        self.selected_pub.publish(self.path_message(result.get('selected_points', []), path_msg.header))
        if self.get_parameter('stage').value == 2:
            # Only a zero-speed request and EMPTY path: no steering preview reaches Control.
            self.speed.publish(Float32(data=0.))
            self.output_path.publish(Path())
        self.status.publish(String(data=json.dumps(result, allow_nan=False)))


def main(args=None):
    rclpy.init(args=args)
    node = MoraiTrialNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

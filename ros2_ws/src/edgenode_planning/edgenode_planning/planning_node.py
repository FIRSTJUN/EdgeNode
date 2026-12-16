import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import Float32, Float64, Int32, Int64, String
from std_srvs.srv import Trigger

from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.local_path_planner import LocalPathPlanner, TrackingPath
from edgenode_planning.map_matcher import MapMatcher
from edgenode_planning.speed_planner import SpeedPlanner, RouteSpeedProfile


def _finite_number(value):
    """Validate drive values without accepting booleans or overflowing ints."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


from .planning_fsm import PlanningFSM
from .school_zone_exit import SchoolZoneExit
from .school_zone_limit import SchoolZoneLimit
from .speed_sign_limit import SpeedSignLimit
from .signal_control import SignalControl
from .stop_line_geometry import stop_speed_cap


class PlanningNode(Node):
    """
    Match localization and publish global and local paths at 20 Hz.

    Current stage:
      - Perception is intentionally disconnected.
      - Localization odometry is the only pose input.
      - Global routes are fixed until the active waypoint list or goal changes.
      - Local paths start at a bounded, forward-only global-segment projection.
      - Local geometry supplies speed recommendations for preview diagnostics.
      - Driving requires explicit enablement, valid geometry and an optional trial lease.
      - Default target speed remains 0 km/h with enable_drive=false.

    Future flow:
      GPS + IMU
          ↓
         EKF
          ↓
      Current Pose
          ↓
         MGeo
          ↓
      Global / Local Path
          ↓
       Planning
          ↓
      target_error
      target_speed
          ↓
       Control
    """

    def __init__(self):
        super().__init__('planning_node')

        # Output topics
        self.declare_parameter(
            'target_error_topic',
            '/planning/target_error',
        )

        self.declare_parameter(
            'target_speed_topic',
            '/planning/target_speed',
        )

        self.declare_parameter(
            'state_topic',
            '/planning/state',
        )

        # Recommendation is independent of the drive enablement and hard limit.
        self.declare_parameter(
            'cruise_speed_kmh',
            1.0,
        )

        self.declare_parameters(
            namespace='',
            parameters=[
                ('localization_topic', '/localization/odometry'),
                ('current_link_topic', '/planning/current_link'),
                ('map_match_status_topic', '/planning/map_match_status'),
                ('map_match_distance_topic', '/planning/map_match_distance'),
                ('map_match_heading_diff_topic', '/planning/map_match_heading_diff'),
                ('global_path_topic', '/planning/global_path'),
                ('local_path_topic', '/planning/local_path'),
                ('local_path_length_m', 20.0),
                ('local_path_resample_spacing_m', 2.0),
                ('local_path_search_back', 3),
                ('local_path_search_forward', 10),
                ('local_path_index_topic', '/planning/local_path_index'),
                ('local_path_progress_topic', '/planning/local_path_progress_m'),
                ('enable_drive', False),
                ('max_drive_speed_kmh', 1.0),
                ('drive_duration_sec', 15.0),
                ('drive_status_topic', '/planning/drive_status'),
                ('fsm_state_topic', '/planning/fsm_state'),
                ('curve_speed_kmh', 0.7),
                ('sharp_curve_speed_kmh', 0.5),
                ('speed_preview_distance_m', 10.0),
                ('curve_curvature_threshold', 0.04),
                ('sharp_curvature_threshold', 0.10),
                ('speed_curvature_smoothing_window_m', 2.0),
                ('speed_curvature_persistence_m', 2.0),
                ('speed_curvature_hysteresis', 0.005),
                ('recommended_speed_topic', '/planning/recommended_speed'),
                ('speed_mode_topic', '/planning/speed_mode'),
                ('speed_curvature_topic', '/planning/speed_curvature'),
                ('speed_max_curvature_topic', '/planning/speed_max_curvature'),
                ('goal_node_id', 'A119BS010245'),
                # Humble infers Python [] as BYTE_ARRAY and YAML [] as NOT_SET.
                # Allow both and STRING_ARRAY; plan_route validates nonempty values.
                ('route_node_ids', [], ParameterDescriptor(dynamic_typing=True)),
                ('route_start_link_id', ''),
                ('route_link_occurrence', -1),
                ('global_path_frame_id', 'map'),
                ('mgeo_dir', '/workspace/local_data/kcity_mgeo'),
                ('map_match_search_radius_m', 6.0),
                ('map_match_max_distance_m', 4.0),
                ('map_match_max_heading_diff_deg', 80.0),
                ('map_match_heading_weight', 0.025),
                ('map_match_same_link_bonus', 0.4),
                ('map_match_connected_link_bonus', 0.7),
                ('map_match_unrelated_link_penalty', 1.0),
            ],
        )

        mgeo_dir = self.get_parameter('mgeo_dir').value
        self.map_matcher = MapMatcher(
            mgeo_dir=mgeo_dir,
            search_radius_m=self.get_parameter('map_match_search_radius_m').value,
            max_match_distance_m=self.get_parameter('map_match_max_distance_m').value,
            max_heading_diff_deg=self.get_parameter('map_match_max_heading_diff_deg').value,
            heading_weight=self.get_parameter('map_match_heading_weight').value,
            same_link_bonus=self.get_parameter('map_match_same_link_bonus').value,
            connected_link_bonus=self.get_parameter('map_match_connected_link_bonus').value,
            unrelated_link_penalty=self.get_parameter('map_match_unrelated_link_penalty').value,
        )
        self.dijkstra_planner = DijkstraPlanner(mgeo_dir=mgeo_dir)
        self.local_path_planner = LocalPathPlanner()
        self.speed_planner = SpeedPlanner(
            cruise_speed_kmh=self.get_parameter('cruise_speed_kmh').value,
            curve_speed_kmh=self.get_parameter('curve_speed_kmh').value,
            sharp_curve_speed_kmh=self.get_parameter('sharp_curve_speed_kmh').value,
            preview_distance_m=self.get_parameter('speed_preview_distance_m').value,
            curve_curvature_threshold=self.get_parameter('curve_curvature_threshold').value,
            sharp_curvature_threshold=self.get_parameter('sharp_curvature_threshold').value,
            curvature_smoothing_window_m=self.get_parameter('speed_curvature_smoothing_window_m').value,
            curvature_persistence_m=self.get_parameter('speed_curvature_persistence_m').value,
            curvature_hysteresis=self.get_parameter('speed_curvature_hysteresis').value,
        )
        self._previous_speed_mode = None
        self.declare_parameter(
            'trial_timer_enabled', True, ParameterDescriptor(read_only=True))
        self.trial_timer_enabled = self.get_parameter('trial_timer_enabled').value
        self.declare_parameter('camera_behaviors_enabled', False, ParameterDescriptor(read_only=True))
        self.declare_parameter('morai_camera_first_unreviewed', False, ParameterDescriptor(read_only=True))
        self.declare_parameter('morai_unprotected_right', False, ParameterDescriptor(read_only=True))
        self.declare_parameter('morai_small_signal_recovery', False, ParameterDescriptor(read_only=True))
        self.declare_parameter('traffic_light_associations_file', '', ParameterDescriptor(read_only=True))
        self.declare_parameter('traffic_light_hdmap_dir', '', ParameterDescriptor(read_only=True))
        self.declare_parameter('school_zone_exit_file', '', ParameterDescriptor(read_only=True))
        self.declare_parameter('speed_sign_enabled', False, ParameterDescriptor(read_only=True))
        self.declare_parameter('morai_speed_sign_distance_demo', False, ParameterDescriptor(read_only=True))
        self.declare_parameter('speed_sign_hold_distance_m', 100.0, ParameterDescriptor(read_only=True))
        self.declare_parameter('speed_sign_bindings_file', '', ParameterDescriptor(read_only=True))
        self.declare_parameter('morai_straight_speed_trial', False, ParameterDescriptor(read_only=True))
        self.declare_parameter('reviewed_clear_speed_kmh', 20.0, ParameterDescriptor(read_only=True))
        self.speed_sign = None
        self.camera_behaviors = self.get_parameter('camera_behaviors_enabled').value
        self.pose_stamp_ns = None
        self.camera_route_length_m = None
        self.camera_goal_latched = False
        self.camera_link_transitions = ()
        self.observed_speed_kmh = None
        self.straight_sign_trial = False
        if self.camera_behaviors:
            straight_trial = self.get_parameter('morai_straight_speed_trial').value
            self.straight_sign_trial = straight_trial and self.get_parameter('speed_sign_enabled').value
            self.school_zone = SchoolZoneLimit(30.0)
            self.school_exit = SchoolZoneExit(self.get_parameter('school_zone_exit_file').value,
                                              self.get_parameter('mgeo_dir').value)
            self.school_exit_client = self.create_client(Trigger, '/school_zone_manager/confirm_exit')
            self.school_exit_request = None
            self.signal_control = SignalControl(self.get_parameter('traffic_light_associations_file').value,
                mgeo_dir=self.get_parameter('mgeo_dir').value,
                boundary_dir=self.get_parameter('traffic_light_hdmap_dir').value,
                require_lamp_fusion=False, morai_straight_speed_trial=straight_trial,
                morai_straight_sign_trial=self.straight_sign_trial,
                reviewed_clear_speed_kmh=self.get_parameter('reviewed_clear_speed_kmh').value)
            gate = self.signal_control.gate
            gate.camera_first_unreviewed = (
                self.get_parameter('morai_camera_first_unreviewed').value
                and bool(getattr(gate, 'road_limits', None)))
            gate.morai_small_signal_recovery = (
                self.get_parameter('morai_small_signal_recovery').value
                and gate.camera_first_unreviewed
            )
            gate.morai_unprotected_right = (
                self.get_parameter('morai_unprotected_right').value
                and gate.camera_first_unreviewed)
            self.road_profile = None
            self.normal_road = (not straight_trial and not self.trial_timer_enabled
                                and self.signal_control.reviewed_clear_speed_kmh > 20.)
            self.signal_control.normal_road = self.normal_road
            if self.normal_road:
                from morai_ros2_msgs.msg import EgoVehicleStatus
                from rclpy.qos import qos_profile_sensor_data
                self.zone_pose = self.zone_jump = None
                self.zone_reset_until = 0
                self.zone_reset_pub = self.create_publisher(Int64, '/school_zone/relocated', 10)
                self.create_subscription(EgoVehicleStatus, '/ego_vehicle_status',
                                         self.check_zone_relocation, qos_profile_sensor_data)
            if straight_trial:
                from morai_ros2_msgs.msg import ObjectStatusList
                from rclpy.qos import qos_profile_sensor_data
                self.create_subscription(
                    ObjectStatusList, '/object_status',
                    lambda msg: self.signal_control.gate.observe_morai_objects(
                        msg, self.get_clock().now().nanoseconds, self.signal_control.trial_expected_signs),
                    qos_profile_sensor_data,
                )
            self.create_subscription(String, '/school_zone/state', self.observe_school_zone, 10)
            self.create_subscription(String, '/recognition/traffic_light/detections', self.observe_signal, 1)
            self.school_zone_pub = self.create_publisher(String, '/planning/school_zone_gate', 10)
            self.signal_gate_pub = self.create_publisher(String, '/planning/traffic_light_gate', 10)
            if self.get_parameter('speed_sign_enabled').value:
                hold_distance = None
                if self.get_parameter('morai_speed_sign_distance_demo').value:
                    hold_distance = self.get_parameter('speed_sign_hold_distance_m').value
                self.speed_sign = SpeedSignLimit(self.get_parameter('speed_sign_bindings_file').value,
                                                 self.get_parameter('mgeo_dir').value,
                                                 hold_distance_m=hold_distance)
                self.create_subscription(String, '/perception/sign_cone/detections',
                                         self.observe_speed_sign, 1)
                self.speed_sign_pub = self.create_publisher(String, '/planning/speed_sign_gate', 10)

        self._route_key = None
        self._route_result = None
        self._progress_index = None
        self._progress_arc_m = None
        self.latest_pose = None
        self._drive_was_enabled = False
        self._drive_session_start_ns = None
        self._drive_session_expired = False
        self._drive_session_duration_sec = None
        self._drive_last_time_ns = None
        self.fsm = PlanningFSM()
        self.target_error_pub = self.create_publisher(
            Float32,
            self.get_parameter('target_error_topic').value,
            10,
        )

        self.target_speed_pub = self.create_publisher(
            Float32,
            self.get_parameter('target_speed_topic').value,
            10,
        )

        self.state_pub = self.create_publisher(
            String,
            self.get_parameter('state_topic').value,
            10,
        )

        self.current_link_pub = self.create_publisher(
            String,
            self.get_parameter('current_link_topic').value,
            10,
        )
        self.map_match_status_pub = self.create_publisher(
            String,
            self.get_parameter('map_match_status_topic').value,
            10,
        )
        self.map_match_distance_pub = self.create_publisher(
            Float32,
            self.get_parameter('map_match_distance_topic').value,
            10,
        )
        self.map_match_heading_diff_pub = self.create_publisher(
            Float32,
            self.get_parameter('map_match_heading_diff_topic').value,
            10,
        )
        self.global_path_pub = self.create_publisher(
            Path,
            self.get_parameter('global_path_topic').value,
            10,
        )
        self.local_path_pub = self.create_publisher(
            Path,
            self.get_parameter('local_path_topic').value,
            10,
        )
        self.local_path_index_pub = self.create_publisher(
            Int32,
            self.get_parameter('local_path_index_topic').value,
            10,
        )
        self.local_path_progress_pub = self.create_publisher(
            Float64,
            self.get_parameter('local_path_progress_topic').value,
            10,
        )
        self.recommended_speed_pub = self.create_publisher(
            Float32,
            self.get_parameter('recommended_speed_topic').value,
            10,
        )
        self.speed_mode_pub = self.create_publisher(
            String,
            self.get_parameter('speed_mode_topic').value,
            10,
        )
        self.speed_curvature_pub = self.create_publisher(
            Float32,
            self.get_parameter('speed_curvature_topic').value,
            10,
        )
        self.speed_max_curvature_pub = self.create_publisher(
            Float32,
            self.get_parameter('speed_max_curvature_topic').value,
            10,
        )
        self.drive_status_pub = self.create_publisher(
            String,
            self.get_parameter('drive_status_topic').value,
            10,
        )
        self.fsm_state_pub = self.create_publisher(
            String,
            self.get_parameter('fsm_state_topic').value,
            10,
        )
        self.localization_sub = self.create_subscription(
            Odometry,
            self.get_parameter('localization_topic').value,
            self.localization_callback,
            10,
        )

        # Planning loop: 20 Hz
        self.create_timer(
            0.05,
            self.plan,
        )

        self.get_logger().info(
            f'Planning node ready - loaded {len(self.map_matcher.links)} MGeo links; '
            'waiting for localization (drive disabled by default)'
        )

    def check_zone_relocation(self, msg):
        # Use simulator truth, never a route change or a localization correction.
        xy = (msg.position.x, msg.position.y)
        speed = math.hypot(msg.velocity.x, msg.velocity.y)
        if (self.get_parameter('enable_drive').value or not all(map(math.isfinite, (*xy, speed)))
                or speed > .1):
            self.zone_pose = self.zone_jump = None
            return
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if self.zone_pose is None or math.dist(xy, self.zone_pose) < 2.:
            self.zone_pose, self.zone_jump = xy, None
            return
        if self.zone_jump is None or math.dist(xy, self.zone_jump[0]) > .25:
            self.zone_jump = xy, stamp
            return
        if stamp - self.zone_jump[1] < 100_000_000:
            return
        self.zone_pose, self.zone_jump = xy, None
        self.school_exit.clear_observations()
        self.zone_reset_until = self.get_clock().now().nanoseconds + 1_500_000_000
        self.zone_reset_pub.publish(Int64(data=stamp))
        self.get_logger().info('MORAI stopped relocation confirmed, resetting school-zone history')

    def observe_school_zone(self, msg):
        if (msg.data == "NORMAL" and self.get_clock().now().nanoseconds
                < getattr(self, "zone_reset_until", 0)):
            self.school_zone = SchoolZoneLimit(self.school_zone.speed_kmh)
            self.zone_reset_until = 0
        self.school_zone.observe(msg.data, self.get_clock().now().nanoseconds)

    def observe_speed_sign(self, msg):
        self.speed_sign.observe(msg.data)

    def observe_signal(self, msg):
        self.signal_control.observe_detection(msg.data, self.get_clock().now().nanoseconds)

    def localization_callback(self, msg):
        """Store the latest pose; map matching runs only in the planning timer."""
        position = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        self.latest_pose = (position.x, position.y, yaw)
        if getattr(self, 'camera_behaviors', False):
            self.pose_stamp_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            self.observed_speed_kmh = msg.twist.twist.linear.x * 3.6
            if -.01 < self.observed_speed_kmh < 0.:
                self.observed_speed_kmh = 0.0

    def plan(self):
        """Publish routes, recommendations and guarded, time-limited commands.

        Cache failures too, so an unreachable route does not trigger a search
        every tick. Match loss retains progress/cache but publishes no Path.
        An active route configuration change invalidates both immediately.
        """
        state_value = 'WAIT_FOR_LOCALIZATION'
        status_value = 'WAIT_FOR_LOCALIZATION'
        current_link = ''
        distance = float('nan')
        heading_diff = float('nan')
        recommended_speed = 0.0
        speed_mode = 'INVALID'
        speed_curvature = float('nan')
        speed_max_curvature = float('nan')
        local_result = None
        speed_result = None
        speed_valid = False
        route_node_ids = self.get_parameter('route_node_ids').value
        use_waypoints = (route_node_ids is not None
                         and not (isinstance(route_node_ids, (list, tuple))
                                  and len(route_node_ids) == 0))
        if use_waypoints:
            route_key = ('waypoints', tuple(route_node_ids)
                         if isinstance(route_node_ids, (list, tuple))
                         else repr(route_node_ids))
        else:
            goal_node_id = self.get_parameter('goal_node_id').value
            route_key = ('goal', goal_node_id)
        start_link = ''
        if getattr(self, 'camera_behaviors', False):
            start_link = self.get_parameter('route_start_link_id').value
            route_key = (*route_key, start_link)
        if route_key != self._route_key:
            if getattr(self, 'camera_behaviors', False):
                self.signal_control.gate.reset()
                self.camera_route_length_m = None
                self.camera_goal_latched = False
                self.camera_link_transitions = ()
            self._route_key = None
            self._route_result = None
            self._progress_index = None
            self._progress_arc_m = None
            self._previous_speed_mode = None

        now_ns = self.get_clock().now().nanoseconds
        enable_drive = self.get_parameter('enable_drive').value is True
        if not enable_drive:
            self._drive_was_enabled = False
            self._drive_session_start_ns = None
            self._drive_session_expired = False
            self._drive_session_duration_sec = None
            self._drive_last_time_ns = None
        else:
            if not self._drive_was_enabled:
                self._drive_session_start_ns = now_ns
                self._drive_session_expired = False
                self._drive_session_duration_sec = None
            elif now_ns < self._drive_last_time_ns:
                # A clock rewind must not extend or resurrect the drive lease.
                self._drive_session_expired = True
            self._drive_was_enabled = True
            self._drive_last_time_ns = now_ns

        if self.latest_pose is not None:
            x, y, yaw = self.latest_pose
            route_transition = route_merge = None
            if self._progress_arc_m is not None and getattr(self, 'camera_behaviors', False):
                route_transition = next((pair for station, pair in self.camera_link_transitions
                                         if -1. <= self._progress_arc_m - station <= 12.), None)
                route_merge = next((pair for station, pair in self.camera_link_transitions
                                    if -4. <= self._progress_arc_m - station <= 2.), None)
            if route_transition is None and route_merge is None:
                result = self.map_matcher.match(x, y, math.degrees(yaw))
            else:
                result = self.map_matcher.match(x, y, math.degrees(yaw),
                                                route_transition=route_transition, route_merge=route_merge)
            if result is None:
                state_value = 'MAP_MATCH_LOST'
                status_value = 'NO_MATCH'
            else:
                status_value = 'MATCHED'
                current_link = result['link_id']
                distance = result['distance']
                heading_diff = result['heading_diff']

                # Match fluctuations never change a fixed route. Only the
                # active waypoint list (or legacy goal) can invalidate it.
                if route_key != self._route_key:
                    if use_waypoints and (not start_link or current_link == start_link):
                        self._route_result = self.dijkstra_planner.plan_route(
                            current_link, route_node_ids,
                        )
                    elif not use_waypoints and goal_node_id:
                        self._route_result = self.dijkstra_planner.plan(
                            current_link, goal_node_id,
                        )
                    if getattr(self, 'camera_behaviors', False) and self._route_result:
                        points = self._route_result['points']
                        stations = [0.]
                        for a, b in zip(points, points[1:]):
                            stations.append(stations[-1] + math.dist(a[:2], b[:2]))
                        self.camera_route_length_m = stations[-1]
                        if getattr(self, 'normal_road', False):
                            self.road_profile = RouteSpeedProfile(points, stations, self.speed_planner)
                            self.tracking_path = TrackingPath(points, stations)
                        links = self._route_result['link_ids']
                        ranges = self._route_result.get('link_point_ranges', ())
                        self.camera_link_transitions = tuple(
                            (stations[last], (links[index], links[index + 1]))
                            for index, (_, last) in enumerate(ranges[:-1])
                        )
                    self._route_key = route_key
                    self._progress_index = None
                    self._progress_arc_m = None

                if self._route_result is None:
                    state_value = 'GLOBAL_PATH_NOT_FOUND'
                else:
                    state_value = 'GLOBAL_PATH_READY'
                    path = Path()
                    path.header.frame_id = self.get_parameter('global_path_frame_id').value
                    path.header.stamp = self.get_clock().now().to_msg()
                    # Keep the entire start link; trimming belongs to local planning.
                    for point in self._route_result['points']:
                        pose = PoseStamped()
                        pose.header = path.header
                        pose.pose.position.x = float(point[0])
                        pose.pose.position.y = float(point[1])
                        pose.pose.position.z = float(point[2])
                        pose.pose.orientation.w = 1.0
                        path.poses.append(pose)
                    self.global_path_pub.publish(path)

                    spacing = self.get_parameter('local_path_resample_spacing_m').value
                    if (getattr(self, 'camera_behaviors', False)
                            and self.camera_route_length_m is not None
                            and self._progress_arc_m is not None
                            and self.camera_route_length_m - self._progress_arc_m <= 6.):
                        # Keep enough samples for curvature estimation on
                        # the remaining surveyed segment near the goal.
                        spacing = min(spacing, .35)
                    local_result = self.local_path_planner.extract(
                        self._route_result['points'], x, y,
                        horizon_m=self.get_parameter('local_path_length_m').value,
                        previous_index=self._progress_index,
                        search_back=self.get_parameter('local_path_search_back').value,
                        search_forward=self.get_parameter('local_path_search_forward').value,
                        resample_spacing_m=spacing,
                        previous_arc_m=self._progress_arc_m,
                    )
                    if local_result is not None:
                        self._progress_index = local_result['nearest_index']
                        self._progress_arc_m = local_result['progress_arc_m']
                        active_local_points = local_result['points']
                        if (getattr(self, 'normal_road', False)
                                and self.camera_route_length_m - self._progress_arc_m > 2.):
                            active_local_points = self.tracking_path.segment(
                                self._progress_arc_m, self.get_parameter('local_path_length_m').value)

                        local_path = Path()
                        local_path.header = path.header

                        for point in active_local_points:
                            pose = PoseStamped()
                            pose.header = local_path.header
                            pose.pose.position.x = float(point[0])
                            pose.pose.position.y = float(point[1])
                            pose.pose.position.z = float(point[2])
                            pose.pose.orientation.w = 1.0
                            local_path.poses.append(pose)

                        self.local_path_pub.publish(local_path)

                        speed_result = self.speed_planner.plan(
                            active_local_points, previous_speed_mode=self._previous_speed_mode,
                        )
                        if (speed_result is not None
                                and _finite_number(speed_result['target_speed_kmh'])
                                and speed_result['target_speed_kmh'] >= 0):
                            speed_valid = True
                            recommended_speed = speed_result['target_speed_kmh']
                            speed_mode = speed_result['speed_mode']
                            speed_curvature = speed_result['representative_curvature']
                            speed_max_curvature = speed_result['max_curvature']
                            if getattr(self, 'road_profile', None) is not None:
                                recommended_speed, speed_curvature = self.road_profile.preview(
                                    self._progress_arc_m, self.speed_planner)
                                speed_mode = ('SHARP_CURVE' if speed_curvature >= self.speed_planner.sharp_curvature_threshold
                                              else 'CURVE' if speed_curvature >= self.speed_planner.curve_curvature_threshold
                                              else 'CRUISE')

        # Hysteresis belongs to speed classification only. Invalid planning
        # input or a route change must not carry a stale mode into recovery.
        self._previous_speed_mode = speed_mode if speed_valid else None

        target_error = Float32()
        target_error.data = 0.0

        target_speed = Float32()
        target_speed.data = 0.0
        requested_target_speed = 0.0
        drive_status = 'DISABLED'
        if enable_drive:
            max_speed = self.get_parameter('max_drive_speed_kmh').value
            duration = self.get_parameter('drive_duration_sec').value
            if (not _finite_number(max_speed) or max_speed <= 0
                    or not _finite_number(duration) or duration <= 0):
                drive_status = 'INVALID_CONFIG'
            else:
                # Live duration changes may shorten, but never extend a session.
                if self._drive_session_duration_sec is None:
                    self._drive_session_duration_sec = duration
                else:
                    self._drive_session_duration_sec = min(self._drive_session_duration_sec, duration)
                elapsed_sec = (now_ns - self._drive_session_start_ns) / 1e9
                if self._drive_session_expired or (
                        getattr(self, 'trial_timer_enabled', True)
                        and elapsed_sec >= self._drive_session_duration_sec):
                    # Expiry is latched until an observed false -> true edge.
                    self._drive_session_expired = True
                    drive_status = 'EXPIRED'
                elif (state_value == 'GLOBAL_PATH_READY' and status_value == 'MATCHED'
                      and local_result is not None and speed_result is not None
                      and speed_valid):
                    requested_target_speed = float(min(recommended_speed, max_speed))
                    drive_status = 'ACTIVE'
                else:
                    drive_status = 'NOT_READY'

        traffic = None
        goal_reached = False
        remaining_m = None
        goal_cap = None
        if getattr(self, 'camera_behaviors', False):
            traffic = self.signal_control.decision(route=self._route_result, progress=self._progress_arc_m,
                speed_kmh=self.observed_speed_kmh, speed_stamp=self.pose_stamp_ns, now=now_ns,
                heading_diff=heading_diff, waypoints=route_node_ids,
                ego_yaw=self.latest_pose[2] if self.latest_pose else None, camera_pose=self.latest_pose,
                local_points=active_local_points if local_result is not None else None,
                current_link=current_link, map_distance=distance,
                path_verified=(status_value == 'MATCHED' and local_result is not None
                               and state_value == 'GLOBAL_PATH_READY'))

            if (getattr(self, 'normal_road', False) and drive_status == 'ACTIVE'
                    and not traffic['hold'] and not traffic['binding_failure_reason']):
                crossing = traffic.get('intersection_crossing') or {}
                turn = None
                if crossing.get('movement') == 'left':
                    turn = (crossing['stop_arc_m'], crossing['exit_arc_m'])
                elif (traffic.get('movement') == 'left' and traffic['phase'] == 'GO_ON_GREEN'
                      and traffic.get('lamp_permissions', {}).get('left_turn_allowed')
                      and traffic.get('outgoing_end_arc_m') is not None):
                    turn = (traffic['stop_arc_m'], traffic['outgoing_end_arc_m'])
                elif (
                    crossing.get('movement') == 'right'
                    and crossing.get('unprotected_right') is True
                    and traffic.get('intersection_stage') == 'INTERSECTION_TRAVERSAL'
                ):
                    turn = (
                        crossing['stop_arc_m'],
                        crossing['exit_arc_m'],
                    )
                elif (
                    traffic.get('movement') == 'right'
                    and traffic.get('phase') == 'MORAI_RIGHT_ENTRY'
                    and traffic.get('right_turn_policy') == 'MORAI_UNPROTECTED_RIGHT'
                    and traffic.get('outgoing_end_arc_m') is not None
                ):
                    turn = (
                        traffic['stop_arc_m'],
                        traffic['outgoing_end_arc_m'],
                    )
                if turn:
                    recommended_speed, speed_curvature = self.road_profile.preview(
                        self._progress_arc_m, self.speed_planner, turn)
                    requested_target_speed = min(recommended_speed, max_speed)

            if local_result is not None and self.camera_route_length_m is not None:
                remaining_m = max(0., self.camera_route_length_m - self._progress_arc_m)
                if remaining_m <= 1.:
                    self.camera_goal_latched = True
                goal_cap = stop_speed_cap(max(0., remaining_m-.8))
                requested_target_speed = min(requested_target_speed, goal_cap)
            goal_reached = self.camera_goal_latched

        previous_fsm_state = self.fsm.state

        fsm_state_value = self.fsm.update(
            localization_ready=self.latest_pose is not None,
            map_match_ready=status_value == 'MATCHED',
            global_path_ready=state_value == 'GLOBAL_PATH_READY',
            local_path_ready=local_result is not None,
            speed_ready=speed_valid,
            drive_status=drive_status,
            # Obstacle avoidance is intentionally disconnected.
            obstacle_avoid_requested=False,
            traffic_stop_requested=bool(traffic and traffic['hold']),
            emergency_stop_requested=False,
            goal_reached=goal_reached,
        )

        if fsm_state_value != previous_fsm_state:
            self.get_logger().info(
                f'FSM transition: {previous_fsm_state} -> {fsm_state_value}'
            )

        # High-level FSM is the final motion gate.
        # Speed Planning may recommend a speed, but motion is permitted
        # only while the FSM is explicitly in DRIVING.
        if self.fsm.motion_allowed:
            target_speed.data = requested_target_speed
        else:
            target_speed.data = 0.0

        if traffic is not None:
            auto_exit_ready = self.school_exit.update(
                route=self._route_result, local=local_result, pose=self.latest_pose,
                stamp=self.pose_stamp_ns, now=now_ns, speed=self.observed_speed_kmh,
                link=current_link, state=self.school_zone.state,
                active=drive_status == 'ACTIVE' and self.school_zone.observed_ns is not None
                and 0 <= now_ns - self.school_zone.observed_ns <= 750_000_000)
            if self.school_exit_request is not None and self.school_exit_request.done():
                response = self.school_exit_request.result()
                if response is not None and response.success:
                    self.get_logger().info('Confirmed school-zone exit from reviewed route progress')
                    self.school_exit.clear_observations()
                    auto_exit_ready = False
                self.school_exit_request = None
            if auto_exit_ready and self.school_exit_request is None and self.school_exit_client.service_is_ready():
                self.school_exit_request = self.school_exit_client.call_async(Trigger.Request())
            target_before_zone = target_speed.data
            target_speed.data = self.school_zone.limit(target_speed.data, now_ns)
            self.school_zone_pub.publish(String(data=json.dumps(dict(
                planning_school_latch=self.school_zone.latched,
                observed_state=self.school_zone.state, speed_cap_kmh=self.school_zone.cap(now_ns),
                auto_exit_ready=auto_exit_ready, auto_exit_station_m=self.school_exit.station,
                target_before_school_zone_kmh=target_before_zone,
                target_after_school_zone_kmh=target_speed.data))))
            if self.speed_sign is not None:
                pose_fresh = self.pose_stamp_ns is not None and 0 <= now_ns - self.pose_stamp_ns <= 350_000_000
                self.speed_sign.update(self._route_result,
                    self._progress_arc_m if local_result is not None and pose_fresh else None,
                    current_link, distance, heading_diff, now_ns,
                    pose_stamp=self.pose_stamp_ns, speed_kmh=self.observed_speed_kmh,
                    release_allowed=(self.fsm.motion_allowed and traffic['phase'] == 'CLEARED'
                                     and not traffic['hold'] and not traffic['binding_failure_reason']))
                before_sign = target_speed.data
                target_speed.data = self.speed_sign.limit(before_sign)
                if getattr(self, 'straight_sign_trial', False) and self.speed_sign.last_confirmed is None:
                    target_speed.data = 0.
                self.speed_sign_pub.publish(String(data=json.dumps(dict(
                    self.speed_sign.diagnostics(), target_before_sign_kmh=before_sign,
                    target_after_sign_kmh=target_speed.data))))
            target_before_signal = target_speed.data
            target_speed.data = self.signal_control.limit(target_speed.data, traffic)
            sign_cap = self.speed_sign.limit(float('inf')) if self.speed_sign else None
            limits = dict(
                cruise=self.speed_planner.cruise_speed_kmh,
                maximum=self.get_parameter('max_drive_speed_kmh').value,
                curvature=recommended_speed if speed_valid else None,
                intersection=traffic.get('validation_limit_kmh') if self.normal_road else None,
                trial=None if self.normal_road else traffic.get('validation_limit_kmh'),
                left_approach=traffic.get('left_approach_cap_kmh'),
                signal=traffic.get('primary_signal_cap_kmh'),
                boundary=traffic.get('boundary_cap_kmh'),
                sign=sign_cap if _finite_number(sign_cap) else None,
                school=self.school_zone.cap(now_ns), goal=goal_cap)
            if drive_status != 'ACTIVE':
                sources = [drive_status]
            elif goal_reached:
                sources = ['GOAL_REACHED']
            elif traffic['hold']:
                sources = [traffic['reason']]
            elif not self.fsm.motion_allowed:
                sources = [fsm_state_value]
            else:
                sources = [name for name, value in limits.items()
                           if _finite_number(value) and abs(value-target_speed.data) < 1e-4]
                if 'cruise' in sources and 'curvature' in sources:
                    sources.remove('curvature')
                if 'cruise' in sources and traffic.get('road_limit_mode') == 'CLEAR_ROAD':
                    sources = [k for k in sources if k != 'intersection']
            self.signal_gate_pub.publish(String(data=json.dumps(dict(
                traffic, speed_limits_kmh=limits, limiting_sources=sources,
                school_state=self.school_zone.state, measured_speed_kmh=self.observed_speed_kmh,
                drive_status=drive_status, target_before_signal_kmh=target_before_signal,
                goal_remaining_m=remaining_m, goal_stop_latched=goal_reached,
                final_target_speed_kmh=target_speed.data))))

        state = String()
        state.data = state_value

        self.target_error_pub.publish(target_error)
        self.target_speed_pub.publish(target_speed)
        self.state_pub.publish(state)
        self.local_path_index_pub.publish(Int32(
            data=self._progress_index if local_result is not None else -1,
        ))
        self.local_path_progress_pub.publish(Float64(
            data=self._progress_arc_m if local_result is not None else float('nan'),
        ))
        self.fsm_state_pub.publish(String(data=fsm_state_value))
        self.current_link_pub.publish(String(data=current_link))
        self.map_match_status_pub.publish(String(data=status_value))
        self.map_match_distance_pub.publish(Float32(data=distance))
        self.map_match_heading_diff_pub.publish(Float32(data=heading_diff))
        self.recommended_speed_pub.publish(Float32(data=recommended_speed))
        self.speed_mode_pub.publish(String(data=speed_mode))
        self.speed_curvature_pub.publish(Float32(data=speed_curvature))
        self.speed_max_curvature_pub.publish(Float32(data=speed_max_curvature))
        self.drive_status_pub.publish(String(data=drive_status))


def main(args=None):
    rclpy.init(args=args)

    node = PlanningNode()

    try:
        rclpy.spin(node)

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

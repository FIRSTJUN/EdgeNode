import json
import math
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.parameter_service import ParameterService
from rclpy.clock import Clock, ClockType
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy

from geometry_msgs.msg import PoseArray, PoseStamped
from nav_msgs.msg import Odometry, Path
from morai_ros2_msgs.msg import EgoVehicleStatus
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import Float32, Float64, Int32, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

from edgenode_behavior_msgs.msg import BehaviorPlan
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.local_path_planner import LocalPathPlanner
from edgenode_planning.map_matcher import MapMatcher
from edgenode_planning.speed_planner import (SpeedPlanner,
    continued_sharp_curve_speed,release_limited_speed)
from edgenode_planning.speed_sign_limit import SpeedSignLimit
from edgenode_planning.school_zone_exit import SchoolZoneExit
from edgenode_planning.school_zone_limit import SchoolZoneLimit


def _finite_number(value):
    """Validate drive values without accepting booleans or overflowing ints."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


from .planning_fsm import PlanningFSM
from .lane_geometry import LaneNetwork
from .static_obstacle_planner import AvoidanceConfig, StaticObstaclePlanner
from .lattice_path import CostWeights, control_local_path, curvatures
from .avoidance_visualization import candidate_markers, candidate_state_marker, diagnostic, json_safe
from .sensor_readiness import SensorReadiness
from .return_search import ReturnSearch
from .entry_search import EntrySearch
from .s4_distance_safety import DistancePolicy, DistanceSafety, load_evidence
from .lane_geometry import arc
from .route_resume import mission_suffix, link_index_at_progress
from .morai_speed_safety import required_deceleration_distance
from .goal_approach import GoalApproach


# Only freshness/initial-pair gaps may suspend a maneuver temporarily. Invalid
# content, clock/replay/session faults and collision stops remain latched.
TRANSIENT_SENSOR_REASONS=frozenset((
    'SENSOR_STATUS_NEVER_RECEIVED','WAITING_FOR_INPUT','SENSOR_FRAME_UNPAIRED',
    'SENSOR_STATUS_TIMEOUT','SENSOR_STATUS_STALE','OBSTACLE_FRAME_TIMEOUT',
    'SENSOR_INPUT_TIMEOUT','SENSOR_SOURCE_STALE','INPUT_TIMEOUT','STALE_INPUT',
    'LOCALIZATION_UNAVAILABLE','PLANNING_LOCALIZATION_UNAVAILABLE',
    'PLANNING_LOCALIZATION_STALE','EGO_STATUS_STALE','IMU_UNAVAILABLE','SENSOR_IMU_UNAVAILABLE'))


class PlanningNode(Node):
    """
    Match localization and publish global and local paths at 20 Hz.

    Current stage:
      - Perception supplies map-frame grouped obstacle footprints for staged avoidance.
      - Localization odometry is the only pose input.
      - Global routes are fixed until the active waypoint list or goal changes.
      - Local paths start at a bounded, forward-only global-segment projection.
      - Local geometry supplies speed recommendations for preview diagnostics.
      - Driving requires explicit enablement, valid geometry and a finite lease.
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
        super().__init__('planning_node', start_parameter_services=False)
        # Keep parameter services responsive without making the existing
        # sensor and planning callbacks concurrent with one another.
        self._parameter_callback_group = MutuallyExclusiveCallbackGroup()
        default_group = self._default_callback_group
        try:
            self._default_callback_group = self._parameter_callback_group
            self._parameter_service = ParameterService(self)
        finally:
            self._default_callback_group = default_group

        # Output topics
        self.declare_parameter(
            'target_error_topic',
            '/planning/target_error',
        )

        self.declare_parameter(
            'target_speed_topic',
            '/planning/target_speed',
        )

        # Existing launches keep the legacy split topics.  The modular A/B/C
        # launch opts into a single atomic path/speed/state sample.
        self.declare_parameter('behavior_plan_topic', '')
        self.declare_parameter('behavior_module_id', 'phase_a_normal')

        # Optional behavior modules can contribute only a validated speed
        # ceiling. With the default false value this creates no subscription,
        # publisher or runtime work in the preserved ABC stack.
        self.declare_parameter(
            'external_speed_cap_enabled', False,
            ParameterDescriptor(read_only=True))
        self.declare_parameter(
            'external_speed_cap_topic', '/construction/speed_cap',
            ParameterDescriptor(read_only=True))
        self.declare_parameter(
            'external_speed_cap_source', 'construction',
            ParameterDescriptor(read_only=True))
        self.declare_parameter(
            'external_speed_cap_timeout_sec', 0.75,
            ParameterDescriptor(read_only=True))
        self.declare_parameter(
            'external_speed_cap_maximum_kmh', 30.0,
            ParameterDescriptor(read_only=True))
        self.speed_sign_limit = None
        self.external_speed_cap_pub = None
        if self.get_parameter('external_speed_cap_enabled').value:
            self.speed_sign_limit = SpeedSignLimit(
                self.get_parameter('external_speed_cap_source').value,
                self.get_parameter('external_speed_cap_timeout_sec').value,
                self.get_parameter('external_speed_cap_maximum_kmh').value)
            self.create_subscription(
                String, self.get_parameter('external_speed_cap_topic').value,
                self._observe_external_speed_cap, 1)
            self.external_speed_cap_pub = self.create_publisher(
                String, '/planning/external_speed_cap_gate', 10)

        self.declare_parameter(
            'school_zone_enabled', False,
            ParameterDescriptor(read_only=True))
        self.declare_parameter(
            'school_zone_state_topic', '/school_zone/state',
            ParameterDescriptor(read_only=True))
        self.declare_parameter(
            'school_zone_exit_file', '',
            ParameterDescriptor(read_only=True))
        self.school_zone_limit = None
        self.school_zone_exit = None
        self.school_zone_exit_client = None
        self.school_zone_exit_request = None
        self.school_zone_pub = None

        self.declare_parameter(
            'state_topic',
            '/planning/state',
        )

        # NORMAL uses one operator target for straights and ordinary curves.
        self.declare_parameter(
            'cruise_speed_kmh',
            60.0,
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
                ('drive_duration_sec', 15.0),
                ('drive_status_topic', '/planning/drive_status'),
                ('fsm_state_topic', '/planning/fsm_state'),
                ('sharp_curve_speed_kmh', 30.0),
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
                ('route_start_link_id', ''),
                ('route_link_occurrence', -1),
                # Humble infers Python [] as BYTE_ARRAY and YAML [] as NOT_SET.
                # Allow both and STRING_ARRAY; plan_route validates nonempty values.
                ('route_node_ids', [], ParameterDescriptor(dynamic_typing=True)),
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
        if self.get_parameter('school_zone_enabled').value:
            self.school_zone_limit = SchoolZoneLimit(30.0)
            self.school_zone_exit = SchoolZoneExit(
                self.get_parameter('school_zone_exit_file').value,
                mgeo_dir)
            self.school_zone_exit_client = self.create_client(
                Trigger, '/school_zone_manager/confirm_exit')
            self.create_subscription(
                String, self.get_parameter('school_zone_state_topic').value,
                self._observe_school_zone, 10)
            self.school_zone_pub = self.create_publisher(
                String, '/planning/school_zone_gate', 10)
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
        self.declare_parameter('goal_approach_enabled',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('goal_deceleration_mps2',1.5,ParameterDescriptor(read_only=True))
        self._goal_approach = (GoalApproach(self.get_parameter('goal_deceleration_mps2').value)
            if self.get_parameter('goal_approach_enabled').value else None)
        self._goal_state = {}
        self.goal_state_pub = self.create_publisher(String,'/planning/goal_state',10)
        self.declare_parameter('normal_occlusion_speed_enabled',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('normal_occlusion_sensor_forward_m',1.19,ParameterDescriptor(read_only=True))
        self._normal_occlusion_enabled=self.get_parameter('normal_occlusion_speed_enabled').value
        self._normal_occlusion_state={}
        self.speed_planner = SpeedPlanner(
            cruise_speed_kmh=self.get_parameter('cruise_speed_kmh').value,
            sharp_curve_speed_kmh=self.get_parameter('sharp_curve_speed_kmh').value,
            preview_distance_m=self.get_parameter('speed_preview_distance_m').value,
            curve_curvature_threshold=self.get_parameter('curve_curvature_threshold').value,
            sharp_curvature_threshold=self.get_parameter('sharp_curvature_threshold').value,
            curvature_smoothing_window_m=self.get_parameter('speed_curvature_smoothing_window_m').value,
            curvature_persistence_m=self.get_parameter('speed_curvature_persistence_m').value,
            curvature_hysteresis=self.get_parameter('speed_curvature_hysteresis').value,
        )
        for name, value in (('speed_anticipatory_enabled', False),
                ('speed_deceleration_mps2', 2.), ('speed_reaction_time_s', .6),
                ('speed_recovery_acceleration_mps2',0.)):
            self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
        self.speed_planner.anticipatory = self.get_parameter('speed_anticipatory_enabled').value
        self.speed_planner.braking_deceleration_mps2 = self.get_parameter('speed_deceleration_mps2').value
        self.speed_planner.reaction_time_s = self.get_parameter('speed_reaction_time_s').value
        self._speed_recovery_acceleration_mps2=float(self.get_parameter(
            'speed_recovery_acceleration_mps2').value)
        if (not math.isfinite(self._speed_recovery_acceleration_mps2) or
                self._speed_recovery_acceleration_mps2<0.):
            raise ValueError('speed recovery acceleration must be finite and nonnegative')
        self.declare_parameter('normal_physical_lateral_acceleration_mps2',0.,ParameterDescriptor(read_only=True))
        self.speed_planner.physical_lateral_acceleration_mps2=self.get_parameter(
            'normal_physical_lateral_acceleration_mps2').value
        self.declare_parameter('normal_tracking_lateral_acceleration_mps2',0.,ParameterDescriptor(read_only=True))
        self.speed_planner.tracking_lateral_acceleration_mps2=self.get_parameter(
            'normal_tracking_lateral_acceleration_mps2').value
        self.normal_speed_debug_pub=self.create_publisher(String,'/planning/normal_speed_debug',10)

        self.declare_parameter('obstacle_topic', '/planning/obstacles')
        self.declare_parameter('obstacle_points_per_cluster', 8, ParameterDescriptor(read_only=True))
        self.declare_parameter('avoidance_observation_timeout_sec', .6, ParameterDescriptor(read_only=True))
        for name, value in (
                ('s4_sensor_validation_enabled', False),
                ('s4_distance_validation_enabled', True),
                ('s4_sensor_status_topic', '/perception/lidar_status'),
                ('s4_sensor_timeout_sec', .6),
                ('s4_sensor_max_source_age_sec', .6),
                ('s4_sensor_future_tolerance_sec', .05)):
            self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
        self.declare_parameter('morai_transient_sensor_recovery',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('s4_atomic_sensor_frames',False,ParameterDescriptor(read_only=True))
        self.sensor_guard = None
        self._sensor_pause=None
        self._sensor_pause_offset_ns=0
        self._sensor_resume_validation=False
        if self.get_parameter('s4_sensor_validation_enabled').value:
            self.sensor_guard = SensorReadiness(
                self.get_parameter('s4_sensor_timeout_sec').value,
                self.get_parameter('s4_sensor_max_source_age_sec').value,
                self.get_parameter('s4_sensor_future_tolerance_sec').value,
                allow_transient_history=self.get_parameter('morai_transient_sensor_recovery').value)
        defaults = AvoidanceConfig()
        for name, value in defaults.__dict__.items():
            self.declare_parameter('avoidance_'+name, list(value) if isinstance(value, tuple) else value,
                                   ParameterDescriptor(read_only=True))
        values = {name:self.get_parameter('avoidance_'+name).value for name in defaults.__dict__}
        values['transition_lengths_m'] = tuple(values['transition_lengths_m'])
        values['entry_start_offsets_m'] = tuple(values['entry_start_offsets_m'])
        weights=CostWeights()
        for name,value in weights.__dict__.items():
            self.declare_parameter('avoidance_cost_'+name,value,ParameterDescriptor(read_only=True))
        self.declare_parameter('avoidance_require_explicit_permission',
            self.get_parameter('s4_sensor_validation_enabled').value,ParameterDescriptor(read_only=True))
        self.declare_parameter('morai_unmarked_junction_experiment',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('static_avoidance_method','lattice',ParameterDescriptor(read_only=True))
        method=self.get_parameter('static_avoidance_method').value
        if method not in ('lattice','lane_candidates'):raise ValueError('unknown static_avoidance_method')
        planner_type=StaticObstaclePlanner
        if method=='lane_candidates':
            from .lane_candidate_planner import LaneCandidatePlanner
            planner_type=LaneCandidatePlanner
        self.avoidance_planner = planner_type(LaneNetwork(self.dijkstra_planner,
            require_explicit_permission=self.get_parameter('avoidance_require_explicit_permission').value,
            morai_unmarked_junction_experiment=self.get_parameter('morai_unmarked_junction_experiment').value),
            config=AvoidanceConfig(**values),
            weights=CostWeights(**{name:self.get_parameter('avoidance_cost_'+name).value
                                   for name in weights.__dict__}))
        self.declare_parameter('vehicle_geometry_profile','sonata_nominal',ParameterDescriptor(read_only=True))
        geometry_profile = self.get_parameter('vehicle_geometry_profile').value
        if geometry_profile == 'morai_sonata_collision_envelope':
            from .vehicle_geometry import morai_sonata_collision_envelope
            self.avoidance_planner.body = morai_sonata_collision_envelope()
        elif geometry_profile != 'sonata_nominal':
            raise ValueError('unknown verified vehicle geometry profile')
        self.declare_parameter('avoidance_boundary_dir', '', ParameterDescriptor(read_only=True))
        boundary_dir = self.get_parameter('avoidance_boundary_dir').value
        self.declare_parameter('enable_traffic_light', False, ParameterDescriptor(read_only=True))
        self.declare_parameter('signal_catalog', '', ParameterDescriptor(read_only=True))
        self.signal_bridge = None
        if self.get_parameter('enable_traffic_light').value:
            from .signal_bridge import SignalBridge
            self.signal_bridge = SignalBridge(
                self, self.get_parameter('signal_catalog').value, mgeo_dir, boundary_dir)
        if boundary_dir:
            from .hdmap_boundaries import HDMapBoundaries
            self.avoidance_planner.network.boundaries = HDMapBoundaries(boundary_dir, mgeo_dir)
        self.declare_parameter('normal_merge_correction_enabled',False,ParameterDescriptor(read_only=True))
        self._normal_merge_correction=self.get_parameter('normal_merge_correction_enabled').value
        self.declare_parameter('normal_surveyed_center_correction_enabled',False,ParameterDescriptor(read_only=True))
        self._normal_surveyed_center=self.get_parameter('normal_surveyed_center_correction_enabled').value
        if self._normal_surveyed_center and not self._normal_merge_correction:
            raise ValueError('surveyed normal centering requires the verified route correction pipeline')
        if self._normal_merge_correction and not boundary_dir:
            raise ValueError('normal merge correction requires original surveyed boundaries')
        self.declare_parameter('morai_surface_offset_experiment',False,ParameterDescriptor(read_only=True))
        if self.get_parameter('morai_surface_offset_experiment').value:
            network=self.avoidance_planner.network
            if not self.avoidance_planner.config.integrated_strategy or not boundary_dir:
                raise ValueError('MORAI surface offsets require integrated selection and an original HD map')
            network.road_corridor=network.boundaries.road_surface_corridor(network)
        self.declare_parameter('surveyed_road_file','',ParameterDescriptor(read_only=True))
        self.declare_parameter('surveyed_road_sha256','',ParameterDescriptor(read_only=True))
        surveyed_file=self.get_parameter('surveyed_road_file').value
        if surveyed_file:
            from .surveyed_road_artifact import load_artifact
            self.avoidance_planner.network.road_corridor=load_artifact(surveyed_file,
                self.get_parameter('surveyed_road_sha256').value,self.avoidance_planner.network)
        if self._normal_surveyed_center:
            # Map-only geometry is immutable for the mission. Prepare before
            # subscriptions/timers run, while Control keeps the disarmed stop.
            # A suffix/relocation then reuses the per-link proof, rather than
            # blocking fresh sensor callbacks and parameter services for seconds.
            from .route_clearance import correct_route
            start=self.get_parameter('route_start_link_id').value
            waypoints=self.get_parameter('route_node_ids').value
            warm=self.dijkstra_planner.plan_route(start,waypoints) if start and waypoints else None
            if warm is None:raise ValueError('surveyed centering requires a valid fixed saved mission')
            correct_route(warm,self.avoidance_planner.network,self.avoidance_planner.body,surveyed_centering=True)
        self.distance_safety = None
        for name, value in DistancePolicy().__dict__.items():
            self.declare_parameter('s4_distance_' + name, value, ParameterDescriptor(read_only=True))
        for name in ('s4_observation_evidence_file', 's4_observation_evidence_approved_sha256',
                     's4_lidar_config_file', 's4_control_config_file'):
            self.declare_parameter(name, '', ParameterDescriptor(read_only=True))
        if self.sensor_guard is not None and self.get_parameter('s4_distance_validation_enabled').value:
            policy = DistancePolicy(**{name: self.get_parameter('s4_distance_' + name).value
                                       for name in DistancePolicy().__dict__})
            evidence, reason = load_evidence(
                self.get_parameter('s4_observation_evidence_file').value,
                self.get_parameter('s4_observation_evidence_approved_sha256').value,
                self.get_parameter('s4_lidar_config_file').value,
                self.get_parameter('s4_control_config_file').value,
                mgeo_dir, policy, self.avoidance_planner.config)
            self.distance_safety = DistanceSafety(policy, self.avoidance_planner.config,
                self.avoidance_planner.body, evidence, reason)
            self.s4_distance_state_pub = self.create_publisher(String, '/planning/s4_distance_state', 10)
        self._s4_distance_state = {}
        self.latest_obstacle_groups = []
        self.latest_obstacle_valid = True
        self.obstacle_received_ns = None
        self.obstacle_stamp_ns = None
        self.latest_speed_kmh = 0.
        self.latest_turn_curvature = 0.
        self.declare_parameter('avoidance_use_ego_status',False,ParameterDescriptor(read_only=True))
        self._use_ego_status=self.get_parameter('avoidance_use_ego_status').value
        self._ego_status_received_ns=None
        if self._use_ego_status:
            self.ego_status_sub=self.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',
                                                         self.ego_status_callback,1)
        self.latest_pose_stamp_ns = None
        self.latest_pose_received_ns = None
        self._validation_pending_stamp_ns = None
        self._validation_fresh_stamps = set()
        self.declare_parameter('avoidance_search_budget_sec',6.,ParameterDescriptor(read_only=True))
        search_budget=self.get_parameter('avoidance_search_budget_sec').value
        self._return_search = ReturnSearch(budget_s=search_budget)
        self._entry_search = EntrySearch(budget_s=search_budget)
        self._candidate_marker_ids = set()
        self._candidate_cache=None
        self._diagnostic_path_cache={}
        self.lane_candidates_pub=(self.create_publisher(String,'/planning/lane_candidates',1)
                                  if method=='lane_candidates' else None)
        self._lane_candidates_next_publish=0.
        self._traffic_model=None;self._traffic_session=None
        self.declare_parameter('traffic_tracking_diagnostics_enabled',True,ParameterDescriptor(read_only=True))
        if (self.avoidance_planner.config.integrated_strategy and
                self.get_parameter('traffic_tracking_diagnostics_enabled').value):
            from .obstacle_tracking import ObstacleTracking
            self._traffic_model=ObstacleTracking()
            self.traffic_tracks_pub=self.create_publisher(String,'/planning/traffic_tracks',1)
        self.avoidance_state_pub = self.create_publisher(String, '/planning/avoidance_state', 10)
        self.avoidance_stage_pub = self.create_publisher(String, '/planning/avoidance_stage', 10)
        self.avoidance_control_state_pub = self.create_publisher(
            String, '/planning/avoidance_control_state', 10)
        self.avoidance_debug_pub = self.create_publisher(String, '/planning/avoidance_debug', 10)
        self.candidate_pub = self.create_publisher(MarkerArray, '/planning/lattice_candidate_markers', 10)
        for name in ('runtime_cruise_speed','runtime_sharp_curve_speed'):
            setattr(self,name+'_pub',self.create_publisher(Float32,'/planning/'+name,10))
        self._avoidance_path_publishers = {name:self.create_publisher(Path, '/planning/'+name, 10)
            for name in ('original_lane_center','left_lane_center','right_lane_center',
                         'avoidance_selected_path','avoidance_return_path')}
        atomic_frames=self.sensor_guard is not None and (
            self.avoidance_planner.config.continuous_lane_follow or
            self.get_parameter('s4_atomic_sensor_frames').value)
        self._atomic_sensor_frames=atomic_frames
        self._sensor_inbox_frames=0
        self.obstacle_sub = None if atomic_frames else self.create_subscription(PoseArray,
            self.get_parameter('obstacle_topic').value, self.obstacle_callback,
            10 if self.avoidance_planner.config.continuous_lane_follow else 5 if self.sensor_guard else 10)
        if self.sensor_guard is not None:
            # These two streams identify the same frame by stamp and digest.
            # KEEP_LAST(1) can discard opposite halves during a planning tick,
            # leaving fresh inputs unmatched indefinitely. Callbacks only store
            # frames; retain the short pairing window and keep age checks.
            self.sensor_status_sub = self.create_subscription(String,
                '/perception/lidar_frame' if atomic_frames else self.get_parameter('s4_sensor_status_topic').value,
                self.sensor_frame_callback if atomic_frames else self.sensor_status_callback,
                1 if atomic_frames else 5)
            self.s4_sensor_state_pub = self.create_publisher(String, '/planning/s4_sensor_state', 10)
            self.sensor_watchdog_timer = self.create_timer(.05, self.sensor_watchdog,
                clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.reset_avoidance_service = self.create_service(Trigger, '/planning/reset_avoidance',
                                                          self.reset_avoidance)

        self._previous_speed_mode = None
        self._previous_planner_target_kmh = None
        self._speed_recovery_target_kmh=None
        self._speed_recovery_stamp_s=None
        self._mission_routing_enabled=True
        self._relocation=None;self._relocation_stamps=set();self._last_reset_event=None
        self._reset_history=[];self._route_error=''
        self._safety_history=[]
        self.declare_parameter('s4_control_horizon_m',20.,ParameterDescriptor(read_only=True))
        self._s4_control_horizon=self.get_parameter('s4_control_horizon_m').value
        self.declare_parameter('max_local_path_start_distance_m',3.5,ParameterDescriptor(read_only=True))
        self._max_local_path_start_distance=self.get_parameter('max_local_path_start_distance_m').value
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
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        # On S4 the full K-City mission Path is display/reference data, not a
        # control input.  Its large DDS serialization must not sit inside an
        # admitted sensor transaction and consume the source-age budget.  The
        # default mutually-exclusive group (and D's serialized replacement)
        # keeps these callbacks ordered between planning transactions.  The
        # TRANSIENT_LOCAL retains the unchanged display route for late RViz
        # subscribers without serializing thousands of poses every second.
        self._s4_global_path_guard = None
        self._s4_global_path_timer = None
        if self.sensor_guard is not None:
            self._s4_global_path_guard = self.create_guard_condition(
                self.publish_s4_global_path)
        self.local_path_pub = self.create_publisher(
            Path,
            self.get_parameter('local_path_topic').value,
            10,
        )
        behavior_topic = str(
            self.get_parameter('behavior_plan_topic').value).strip()
        self._behavior_plan_pub = (
            self.create_publisher(BehaviorPlan, behavior_topic, 10)
            if behavior_topic else None)
        self._behavior_generation = 0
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
            1 if self._atomic_sensor_frames or self.avoidance_planner.config.continuous_lane_follow else 10,
        )
        self.create_subscription(String,'/localization/reset_event',self.localization_reset_callback,
            QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.diagnostics_pub=self.create_publisher(String,'/planning/diagnostics',10)

        self.declare_parameter('planning_period_sec',.05,ParameterDescriptor(read_only=True))
        period=self.get_parameter('planning_period_sec').value
        if not _finite_number(period) or not 0<period<=.2:
            raise ValueError('planning_period_sec must be in (0, .2]')
        self.create_timer(
            period,
            self.plan,
        )

        self.get_logger().info(
            f'Planning node ready - loaded {len(self.map_matcher.links)} MGeo links; '
            'waiting for localization (drive disabled by default)'
        )

    def destroy_node(self):
        close=getattr(self.avoidance_planner,'close',None)
        if close is not None:close()
        self._entry_search.close()
        self._return_search.close()
        return super().destroy_node()

    def publish_s4_global_path(self):
        """Publish only the current cached route outside a source transaction."""
        cached = getattr(self, '_global_path_cache', None)
        route = getattr(self, '_route_result', None)
        if (cached is None or route is None or cached[0][0] != self._route_key
                or cached[0][1] != id(route)):
            return
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        published = getattr(self, '_global_path_published_ns', None)
        same_route = getattr(self, '_global_path_published_key', None) == cached[0]
        if same_route and published is not None:
            return
        cached[1].header.stamp = now.to_msg()
        self.global_path_pub.publish(cached[1])
        self._global_path_published_ns = now_ns
        self._global_path_published_key = cached[0]

    def reset_avoidance(self, request, response):
        response.success = self.get_parameter('enable_drive').value is not True
        guard = getattr(self, 'sensor_guard', None)
        if response.success and guard is not None and self.sensor_reason(self.get_clock().now().nanoseconds):
            response.success = False
            response.message = 'fresh paired S4 sensor data required before reset'
            return response
        if response.success and guard is not None and self.distance_reason(self.get_clock().now().nanoseconds):
            response.success = False
            response.message = 'validated S4 observation and stopping distance required before reset'
            return response
        if response.success:
            self._return_search.cancel()
            self._entry_search.cancel()
            self._sensor_pause=None
            self._sensor_pause_offset_ns=0
            self._sensor_resume_validation=False
            self.avoidance_planner.reset()
            self._validation_pending_stamp_ns=None
            self._validation_fresh_stamps.clear()
        response.message = 'reset complete' if response.success else 'disable drive before resetting avoidance'
        return response

    def obstacle_callback(self, msg):
        now = self.get_clock().now().nanoseconds
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        points = [(p.position.x,p.position.y) for p in msg.poses]
        guard = getattr(self, 'sensor_guard', None)
        if guard is not None:
            reason = (guard.observation(stamp, points, now) if msg.header.frame_id == 'map'
                      else 'INVALID_OBSTACLE_FRAME')
            if reason:
                guard.failure = reason
                self.stop_for_sensor(reason)
            return
        valid = (msg.header.frame_id == 'map' and len(points)%8 == 0
            and self.get_parameter('obstacle_points_per_cluster').value == 8
            and all(_finite_number(v) for p in points for v in p)
            and (self.obstacle_stamp_ns is None or stamp >= self.obstacle_stamp_ns))
        # Do not turn malformed/reordered observations into an apparent empty
        # free road. The planner retains previous obstacle solids on a miss.
        self.latest_obstacle_valid = valid
        if valid:
            self.latest_obstacle_groups = [points[i:i+8] for i in range(0,len(points),8)]
            self.obstacle_received_ns = now
            self.obstacle_stamp_ns = stamp

    def _sensor_hold_result(self):
        result=dict(self.avoidance_planner._result(),state='SENSOR_HOLD',blocked=True,
                    points=(),speed_cap_kmh=0.,reason='S4_SENSOR_'+self._sensor_pause['reason'])
        stop=Path();stop.header.frame_id='map';stop.header.stamp=self.get_clock().now().to_msg()
        self.local_path_pub.publish(stop);self.target_speed_pub.publish(Float32(data=0.))
        PlanningNode._publish_behavior_plan(self,
            stop, 0.0, 0.0, 'SENSOR_HOLD',
            'S4_SENSOR_'+self._sensor_pause['reason'], common_stop=True)
        return result

    def _sensor_recovery_timeout_ns(self):
        """Retain the two-second recovery window after a physical stop."""
        speed=(abs(float(self.latest_speed_kmh)) if
            _finite_number(self.latest_speed_kmh) else 0.)
        if speed<=.2:return 2_000_000_000
        rates=[]
        normal=getattr(getattr(self,'speed_planner',None),
            'braking_deceleration_mps2',None)
        avoidance=getattr(getattr(getattr(self,'avoidance_planner',None),
            'config',None),'deceleration_mps2',None)
        for value in (normal,avoidance):
            if _finite_number(value) and value>0.:rates.append(float(value))
        deceleration=min(rates,default=2.)
        stopping_ns=math.ceil(speed/3.6/deceleration*1e9)
        return 2_000_000_000+stopping_ns

    @staticmethod
    def _sensor_pause_expired(pause,steady_ns):
        return (steady_ns-pause['steady_started_ns']>
            pause.get('timeout_ns',2_000_000_000))

    def _finish_sensor_pause(self):
        pause=self._sensor_pause
        if pause is not None:
            # ROS elapsed time freezes the maneuver timer; steady elapsed time
            # below bounds recovery even with a paused simulator clock.
            self._sensor_pause_offset_ns+=max(0,self.get_clock().now().nanoseconds-pause['ros_started_ns'])
        self._sensor_pause=None

    def stop_for_sensor(self, reason):
        if reason not in TRANSIENT_SENSOR_REASONS or self.avoidance_planner.state=='BLOCKED':
            return self.stop_for_safety('S4_SENSOR_'+reason)
        now=self.get_clock().now().nanoseconds;steady=time.monotonic_ns()
        if self._sensor_pause is None:
            guard=self.sensor_guard
            frame=(guard.session_id,guard.matched[0]['frame_seq']) if guard.matched else None
            # Capture the gate's actual failure instant. The next callback can
            # already be fresh while the FSM still correctly reports HOLD.
            matched=guard.matched
            self._last_sensor_hold=dict(reason=reason,ros_ns=now,
                source_stamp_ns=matched[0]['source_stamp_ns'] if matched else None,
                source_age_sec=(now-matched[0]['source_stamp_ns'])/1e9 if matched else None,
                receipt_age_sec=(now-matched[2])/1e9 if matched else None,
                producer_age_sec=(now-matched[0]['frame_received_ns'])/1e9 if matched else None,
                status_callback_delay_sec=(now-guard.status['published_ns'])/1e9 if guard.status else None)
            self._sensor_pause=dict(reason=reason,ros_started_ns=now,steady_started_ns=steady,
                                    frame=frame,confirmed=0,good_since_ns=None,
                                    timeout_ns=(self._sensor_recovery_timeout_ns()
                                        if matched is not None else
                                        2_000_000_000),
                                    initial_speed_kmh=(float(self.latest_speed_kmh)
                                        if _finite_number(self.latest_speed_kmh)
                                        else None))
            self._validation_pending_stamp_ns=None;self._validation_fresh_stamps.clear()
        pause=self._sensor_pause
        pause.update(reason=reason,confirmed=0,good_since_ns=None)
        if self._sensor_pause_expired(pause,steady):
            return self.stop_for_safety('S4_SENSOR_RECOVERY_TIMEOUT')
        return self._sensor_hold_result()

    def _advance_sensor_recovery(self,now_ns):
        pause=self._sensor_pause
        if pause is None:return
        steady=time.monotonic_ns()
        if self._sensor_pause_expired(pause,steady):
            self.stop_for_safety('S4_SENSOR_RECOVERY_TIMEOUT');return
        guard=self.sensor_guard;frame=(guard.session_id,guard.matched[0]['frame_seq'])
        if frame!=pause['frame']:
            pause['frame']=frame;pause['confirmed']+=1
            if pause['good_since_ns'] is None:pause['good_since_ns']=steady
        stationary=_finite_number(self.latest_speed_kmh) and abs(self.latest_speed_kmh)<=.2
        if (pause['confirmed']>=3 and steady-pause['good_since_ns']>=250_000_000
                and stationary and self.avoidance_planner.state!='BLOCKED'):
            self._finish_sensor_pause()
            # Clearing the sensor hold alone never publishes motion. The normal
            # plan must revalidate geometry/controller on three fresh poses.
            self._sensor_resume_validation=True
            self._validation_pending_stamp_ns=self.latest_pose_stamp_ns
            self._validation_fresh_stamps.clear()

    def _stationary_route_edit(self):
        now=self.get_clock().now().nanoseconds
        guard=self.sensor_guard
        timeout=guard.timeout_ns if guard else int(self.get_parameter('avoidance_observation_timeout_sec').value*1e9)
        receipt=getattr(self,'latest_pose_received_ns',None)
        fresh=receipt is not None and 0<=now-receipt<=timeout
        if guard:
            stamp=self.latest_pose_stamp_ns
            fresh=fresh and getattr(self,'_s4_pose_valid',False) and stamp is not None and -guard.future_ns<=now-stamp<=guard.max_age_ns
        if getattr(self,'_use_ego_status',False):
            receipt=self._ego_status_received_ns
            fresh=fresh and receipt is not None and 0<=now-receipt<=timeout
        return (self.get_parameter('enable_drive').value is not True and fresh
                and _finite_number(self.latest_speed_kmh) and abs(self.latest_speed_kmh)<=.2)

    def stop_for_safety(self, reason):
        self._return_search.cancel()
        self._entry_search.cancel()
        self._finish_sensor_pause()
        self._sensor_resume_validation=False
        # A recovered producer must never clear an existing avoidance latch.
        if self.avoidance_planner.state != 'BLOCKED':
            result = self.avoidance_planner.stop(reason)
        else:
            result = self.avoidance_planner.stop(self.avoidance_planner.reason)
        stop = Path()
        stop.header.frame_id = 'map'
        stop.header.stamp = self.get_clock().now().to_msg()
        self.local_path_pub.publish(stop)
        self.target_speed_pub.publish(Float32(data=0.))
        block_reason = str(result.get('reason', reason))
        PlanningNode._publish_behavior_plan(self,
            stop, 0.0, 0.0, result.get('state', 'BLOCKED'),
            block_reason,
            common_stop=not PlanningNode._behavior_path_specific_stop(block_reason))
        self._validation_pending_stamp_ns = None
        self._validation_fresh_stamps.clear()
        return result

    def _publish_behavior_plan(
        self, path, target_speed_kmh, target_error, control_state, reason,
        *, common_stop=False, path_obstacle_detected=False,
    ):
        publisher = getattr(self, '_behavior_plan_pub', None)
        if publisher is None:
            return
        self._behavior_generation += 1
        message = BehaviorPlan()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.module_id = str(
            self.get_parameter('behavior_module_id').value)
        message.generation = self._behavior_generation
        message.active = (
            float(target_speed_kmh) > 0.05
            and path is not None and len(path.poses) >= 2)
        message.valid = True
        message.common_stop = bool(common_stop)
        message.path_obstacle_detected = bool(path_obstacle_detected)
        message.handoff_ready = False
        message.path = path if path is not None else Path()
        message.path.header.frame_id = 'map'
        message.path.header.stamp = message.header.stamp
        message.target_speed_kmh = float(target_speed_kmh)
        message.target_error = float(target_error)
        message.control_state = str(control_state)
        message.reason = str(reason or control_state)
        publisher.publish(message)

    @staticmethod
    def _behavior_path_specific_stop(reason):
        reason = str(reason)
        return (
            reason.startswith('NORMAL_')
            or reason in ('PLANNING_NOT_READY', 'WAIT_FRESH_VALIDATION'))

    def _observe_external_speed_cap(self, message):
        if self.speed_sign_limit is not None:
            self.speed_sign_limit.observe(
                message.data, self.get_clock().now().nanoseconds)

    def _observe_school_zone(self, message):
        if self.school_zone_limit is not None:
            self.school_zone_limit.observe(
                message.data, self.get_clock().now().nanoseconds)

    def sensor_status_callback(self, msg):
        guard = getattr(self, 'sensor_guard', None)
        if guard is not None:
            now = self.get_clock().now().nanoseconds
            reason = guard.receive(msg.data, now)
            if reason:
                self.stop_for_sensor(reason)
            self.refresh_sensor(now)

    def _coalesce_atomic_sensor_message(self, msg):
        """Prefer a complete newer DDS frame over delayed callback work."""
        if not getattr(self, '_atomic_sensor_frames', False):
            return msg
        sub = self.sensor_status_sub
        try:
            with sub.handle:
                taken = sub.handle.take_message(sub.msg_type, sub.raw)
        except Exception as error:
            self.get_logger().error(f'Atomic sensor inbox failed: {error}')
            self.stop_for_sensor('SENSOR_TRANSPORT_ERROR')
            return None
        if taken is None:
            return msg
        self._sensor_inbox_frames += 1
        return taken[0]

    def sensor_frame_callback(self,msg):
        msg = self._coalesce_atomic_sensor_message(msg)
        if msg is None:
            return
        PlanningNode.drain_atomic_vehicle_state(self)
        now=self.get_clock().now().nanoseconds
        reason=self.sensor_guard.frame(msg.data,now)
        if reason:self.stop_for_sensor(reason)
        self.refresh_sensor(now)
        if self._traffic_model is not None and not self.sensor_guard.reason(now):
            from .obstacle_tracking import observations_from_frame
            envelope=json.loads(msg.data);status=envelope['status']
            if self._traffic_session!=status['session_id']:
                self._traffic_model.reset();self._traffic_session=status['session_id']
            source=status['source_stamp_ns']
            if (status['state'].startswith('READY_') and
                    (self._traffic_model.source_ns is None or source>self._traffic_model.source_ns)):
                try:
                    tracks=self._traffic_model.update(source,observations_from_frame(envelope))
                    values=[dict(id=t.identifier,center_xy=t.state[:2].tolist(),
                        velocity_xy_mps=t.state[2:].tolist(),speed_mps=t.speed_mps,
                        velocity_sigma_mps=t.velocity_sigma,motion=t.motion,frames=t.frames,
                        motion_velocity_xy_mps=t.motion_velocity.tolist(),motion_sigma_mps=t.motion_sigma if math.isfinite(t.motion_sigma) else None,
                        age_s=(now-t.observed_ns)/1e9,observed_ns=t.observed_ns,
                        heading_rad=math.atan2(t.state[3],t.state[2]) if t.speed_mps>.1 else None)
                        for t in tracks]
                    result=dict(source='LIDAR_COMPONENT_ASSOCIATION',source_stamp_ns=source,
                                ready=True,tracks=values,driving_policy_enabled=False)
                    result['kinematics']=dict(ready=False,reason='EGO_KINEMATICS_UNAVAILABLE',tracks=[])
                    pose_stamp=getattr(self,'latest_pose_stamp_ns',None)
                    if (self.latest_pose is not None and pose_stamp is not None and
                            0<=now-pose_stamp<=600_000_000):
                        from .dynamic_traffic import longitudinal_kinematics
                        try:
                            guide=control_local_path(self._route_result['points'],self.latest_pose,80.)
                            result['kinematics']=longitudinal_kinematics(guide,self.latest_pose,
                                self.latest_speed_kmh,tracks,now_ns=now,source_ns=source)
                        except (ValueError,KeyError,TypeError):
                            pass
                except (ValueError,TypeError,KeyError):
                    self._traffic_model.reset()
                    result=dict(source='LIDAR_COMPONENT_ASSOCIATION',source_stamp_ns=source,
                                ready=False,reason='COMPONENT_METADATA_UNAVAILABLE',tracks=[],driving_policy_enabled=False)
                self.traffic_tracks_pub.publish(String(data=json.dumps(result,allow_nan=False)))

    def drain_atomic_sensor(self):
        """Admit a queued complete frame before timer admission, not after it.

        Humble's executor uses this same nonblocking take operation. Planning,
        watchdog and subscription share the default mutually exclusive group.
        Never take at the END of a plan: its geometry must be checked against
        the admitted frame, not merely given a newer freshness timestamp.
        """
        if not getattr(self,'_atomic_sensor_frames',False):return
        external=getattr(self,'_drain_external_atomic_sensor_inbox',None)
        if external is not None:return external()
        message=self._coalesce_atomic_sensor_message(None)
        if message is not None:
            self.sensor_frame_callback(message)

    def sensor_watchdog(self):
        self.drain_atomic_vehicle_state()
        self.drain_atomic_sensor()
        self.refresh_sensor(self.get_clock().now().nanoseconds)

    def drain_atomic_vehicle_state(self):
        PlanningNode.drain_atomic_pose(self)
        if not getattr(self,'_atomic_sensor_frames',False) or not getattr(self,'_use_ego_status',False):return
        sub=self.ego_status_sub
        try:
            with sub.handle:taken=sub.handle.take_message(sub.msg_type,sub.raw)
        except Exception as error:
            self.get_logger().error(f'Ego status inbox failed: {error}')
            self.stop_for_sensor('EGO_STATUS_TRANSPORT_ERROR');return
        if taken is not None:
            self._ego_inbox_frames=getattr(self,'_ego_inbox_frames',0)+1
            self.ego_status_callback(taken[0])

    def drain_atomic_pose(self):
        """Admit the queued source-stamped pose before timer safety checks.

        This shares the existing mutually exclusive executor and validates the
        original frame, sequence and timestamp through localization_callback.
        A missing message never refreshes the pose clock.
        """
        if not getattr(self,'_atomic_sensor_frames',False):return
        sub=self.localization_sub
        try:
            with sub.handle:taken=sub.handle.take_message(sub.msg_type,sub.raw)
        except Exception as error:
            self.get_logger().error(f'Localization inbox failed: {error}')
            self.stop_for_sensor('PLANNING_LOCALIZATION_TRANSPORT_ERROR');return
        if taken is not None:
            self._pose_inbox_frames=getattr(self,'_pose_inbox_frames',0)+1
            self.localization_callback(taken[0])

    def sensor_reason(self, now_ns):
        guard = getattr(self, 'sensor_guard', None)
        if guard is None:
            return ''
        reason = guard.reason(now_ns)
        if reason:
            return reason
        stamp = getattr(self, 'latest_pose_stamp_ns', None)
        if stamp is None or self.latest_pose is None:
            return 'PLANNING_LOCALIZATION_UNAVAILABLE'
        if not getattr(self, '_s4_pose_valid', False):
            return 'PLANNING_LOCALIZATION_INVALID'
        if not -guard.future_ns <= now_ns - stamp <= guard.max_age_ns:
            return 'PLANNING_LOCALIZATION_STALE'
        if getattr(self,'_use_ego_status',False):
            receipt=self._ego_status_received_ns
            if receipt is None or not 0<=now_ns-receipt<=guard.timeout_ns:
                return 'EGO_STATUS_STALE'
        return ''

    def refresh_sensor(self, now_ns):
        guard = getattr(self, 'sensor_guard', None)
        if guard is None:
            return
        reason = self.sensor_reason(now_ns)
        if reason:
            self.stop_for_sensor(reason)
        else:
            self.latest_obstacle_groups = guard.groups()
            self.latest_obstacle_valid = True
            self.obstacle_received_ns = guard.matched[2]
            self.obstacle_stamp_ns = guard.matched[0]['source_stamp_ns']
            self._advance_sensor_recovery(now_ns)
        self.s4_sensor_state_pub.publish(String(data=json.dumps(dict(
            enabled=True, ready=not reason, reason=reason,
            recovery_pending=self._sensor_pause is not None,
            recovery_frames=self._sensor_pause['confirmed'] if self._sensor_pause else 0,
            last_hold_event=getattr(self,'_last_sensor_hold',None),
            atomic_inbox_frames=getattr(self,'_sensor_inbox_frames',0),
            localization_inbox_frames=getattr(self,'_pose_inbox_frames',0),
            ego_status_inbox_frames=getattr(self,'_ego_inbox_frames',0),
            localization_source_age_sec=(now_ns-self.latest_pose_stamp_ns)/1e9 if self.latest_pose_stamp_ns else None,
            latched_reason=self.avoidance_planner.reason if self.avoidance_planner.state=='BLOCKED' else '',
            matched_source_age_sec=(now_ns-guard.matched[0]['source_stamp_ns'])/1e9 if guard.matched else None,
            matched_receipt_age_sec=(now_ns-guard.matched[2])/1e9 if guard.matched else None,
            matched_steady_age_sec=(time.monotonic_ns()-guard.matched[3])/1e9 if guard.matched else None,
            matched_producer_age_sec=(now_ns-guard.matched[0]['frame_received_ns'])/1e9 if guard.matched else None,
            latest_status_state=guard.status['state'] if guard.status else None,
            status_callback_delay_sec=(now_ns-guard.status['published_ns'])/1e9 if guard.status else None,
            session_id=guard.session_id,
            source_stamp_ns=guard.matched[0]['source_stamp_ns'] if guard.matched else None,
            latest_status_stamp_ns=guard.status['source_stamp_ns'] if guard.status else None))))

    def distance_reason(self, now_ns, *, elapsed_s=0., route_link_ids=()):
        safety = getattr(self, 'distance_safety', None)
        if safety is None:
            return ''
        guard = self.sensor_guard
        if self.sensor_reason(now_ns):
            return ''  # Sensor gate supplies the more specific first failure.
        age = max(0., (now_ns - guard.matched[0]['source_stamp_ns']) / 1e9,
                  (now_ns - self.latest_pose_stamp_ns) / 1e9)
        result = safety.evaluate(self.latest_speed_kmh, age, self.latest_turn_curvature, route_link_ids)
        result['planning_elapsed_s'] = elapsed_s
        if elapsed_s > safety.policy.planning_budget_s:
            result.update(ready=False, reason='PLANNING_BUDGET_EXCEEDED')
        self._s4_distance_state = result
        self.s4_distance_state_pub.publish(String(data=json.dumps(result, allow_nan=False)))
        return result['reason']

    def refresh_distance(self, started, route_link_ids=()):
        if getattr(self, 'distance_safety', None) is None:
            return None
        reason = self.distance_reason(self.get_clock().now().nanoseconds,
            elapsed_s=time.perf_counter() - started, route_link_ids=route_link_ids)
        if reason:
            return self.stop_for_safety('S4_DISTANCE_' + reason)
        return None

    def lane_candidate_visualization_allowed(self):
        """Return whether the optional lane-candidate diagnostic may run now.

        The default keeps the completed A/B/C behaviour unchanged.  A derived
        runtime may suppress this diagnostic while its control loop is armed;
        the view is not a Planning input or a motion permission.
        """
        return True

    def publish_avoidance(self, result):
        stamp = self.get_clock().now().to_msg()
        stage=result.get('stage',result['state'])
        state_key=(stage,result['state'],result.get('reason',''))
        if getattr(self,'_last_avoidance_state_key',None)!=state_key:
            overlay=f' [{state_key[1]}]' if state_key[1]!=stage else ''
            self.get_logger().info(f'S4 {stage}{overlay} {state_key[2]}')
            if state_key[2]=='NO_VALID_ADJACENT_LANE':
                self.get_logger().info('S4 entry context: '+json.dumps(result.get('entry_context',{})))
            history=getattr(self,'_safety_history',None)
            if history is not None and result['state']=='BLOCKED' and result.get('reason')!='PLANNING_NOT_READY':
                history.append(dict(stamp_ns=self.get_clock().now().nanoseconds,
                    reason=result.get('reason'),pose=getattr(self,'latest_pose',None),
                    entry_context=result.get('entry_context',{})))
                del history[:-20]
            self._last_avoidance_state_key=state_key
        self.avoidance_state_pub.publish(String(data=result['state']))
        self.avoidance_stage_pub.publish(String(data=stage))
        # Control consumes only this bounded interface.  The full diagnostic
        # can contain candidate paths and scene geometry; deserializing it in
        # Control's single-threaded executor would delay the 30 Hz command
        # timer and violate the unchanged 0.6 s actuator freshness contract.
        control_state=dict(
            selected_strategy=result.get('selected_strategy'),
            state=result['state'],
            blocked=bool(result.get('blocked',False)),
            phase_f_longitudinal_preparation=bool(
                result.get('phase_f_longitudinal_preparation') is True and
                result.get('state')=='NORMAL' and
                not result.get('blocked',False)),
            phase_f_preparation_target_kmh=result.get(
                'phase_f_preparation_target_kmh'),
            time_reacquisition=bool(
                result.get('selected_strategy')=='DYNAMIC_OVERTAKE' and
                result.get('state') in ('AVOID_ENTRY','AVOID_HOLD','RETURN') and
                not result.get('blocked',False) and
                isinstance(result.get('dynamic_debug'),dict) and
                isinstance(result['dynamic_debug'].get(
                    'tracking_reacquisition'),dict) and
                result['dynamic_debug']['tracking_reacquisition'].get(
                    'active') is True),
            kinematic_time_hold=result.get('kinematic_time_hold') is True,
            # A derived tracking/time gap may close longitudinal permission
            # while the original raw sensor and committed maneuver path stay
            # valid.  At road speed, dropping steering with the brake command
            # leaves that proved path before the vehicle can stop.  Control
            # may retain path steering only for this explicit non-blocked
            # fixed-path braking state. A source/watchdog, collision or path
            # fault publishes a blocked empty path and cannot set this flag.
            committed_path_braking_hold=bool(
                result.get('active') and
                result.get('state') in
                    ('AVOID_ENTRY','AVOID_HOLD','RETURN') and
                not result.get('blocked',False) and
                result.get('speed_cap_kmh')==0. and
                len(result.get('points',()))>=2))
        self.avoidance_control_state_pub.publish(String(
            data=json.dumps(control_state,allow_nan=False,separators=(',',':'))))
        full_diagnostics=self.lane_candidate_visualization_allowed()
        if full_diagnostics:
            debug=diagnostic(result);debug.setdefault('stage',stage)
        else:
            # Armed driving publishes a bounded operational summary. Candidate
            # paths, SceneMemory snapshots and nested collision geometry are
            # optional diagnostics; walking/serializing them in the serialized
            # planning group can prevent the sensor watchdog from renewing its
            # unchanged 0.6 s safety state.
            keys=('state','reason','blocked','active','speed_cap_kmh',
                'selected_strategy','selected_mode','selected_side','selected_lane',
                'boundary_contact_reason','boundary_check_mode',
                'detected_object_count','path_obstacle_count','remembered_object_count',
                'entry_commits','return_commits','natural_rejoins',
                'dynamic_completed',
                'validation_elapsed_ms','work_timing_ms','generated_transition_count',
                'candidate_lane_batches')
            debug={key:result[key] for key in keys if key in result}
            debug['stage']=stage
            candidates=result.get('candidates',())
            from collections import Counter
            debug['candidate_count']=len(candidates)
            debug['candidate_rejection_counts']=dict(Counter(
                candidate.rejection for candidate in candidates))
            dynamic=result.get('dynamic_debug')
            if isinstance(dynamic,dict):
                debug['dynamic_debug']={key:dynamic[key] for key in
                    ('decision','reason','proposal_rejected',
                     'geometry_preparation_pending',
                     'lateral_admission_deferred_for_safe_follow',
                     'prepared_geometry_rejections','final_rear_refresh',
                     'final_rear',
                     'current_parallel_reservation',
                     'admission_timing_ms','owner_regenerated_geometry',
                     'final_rear_available_source_reserve_s',
                     'final_rear_required_source_reserve_s',
                     'final_rear_measured_proof_budget_s')
                    if key in dynamic}
            debug=json_safe(debug)
        fingerprint=getattr(self.avoidance_planner,'_implementation_sha256',None)
        if fingerprint:
            debug.setdefault('implementation_sha256',fingerprint)
        self.avoidance_debug_pub.publish(String(data=json.dumps(
            debug,allow_nan=False,separators=(',',':'))))
        if not full_diagnostics:
            self.candidate_pub.publish(MarkerArray(markers=[
                candidate_state_marker(result,stamp)]))
            if not getattr(self,'_armed_diagnostics_suppressed',False):
                empty=Path();empty.header.frame_id='map';empty.header.stamp=stamp
                for publisher in self._avoidance_path_publishers.values():
                    publisher.publish(empty)
            self._armed_diagnostics_suppressed=True
            return
        self._armed_diagnostics_suppressed=False
        view=getattr(self.avoidance_planner,'lane_candidates_view',None)
        now=time.monotonic()
        if (view is not None and self.lane_candidates_pub is not None and self.latest_pose is not None and
                self.lane_candidate_visualization_allowed() and
                now>=self._lane_candidates_next_publish):
            self.lane_candidates_pub.publish(String(data=json.dumps(view(self.latest_pose),allow_nan=False)))
            self._lane_candidates_next_publish=now+.5
        key=id(result.get('candidates'))
        cache=getattr(self,'_candidate_cache',None)
        steady=time.monotonic()
        if cache is None or cache[0]!=key:
            visual_result=result
            config=getattr(getattr(self,'avoidance_planner',None),'config',None)
            if getattr(config,'continuous_lane_follow',False):
                from .avoidance_visualization import display_candidates
                visual_result=dict(result,candidates=display_candidates(result.get('candidates',())))
            markers,self._candidate_marker_ids = candidate_markers(visual_result,stamp,self._candidate_marker_ids)
            self._candidate_cache=(key,markers,result.get('candidates'))
            self._candidate_bulk_at=steady
        else:
            markers=cache[1]
            # A HOLD/recovery text change must not reconstruct hundreds of
            # fixed polylines or flood DDS/RViz at the sensor cadence. Refresh
            # geometry within its 2 s lifetime; publish state every cycle.
            state=candidate_state_marker(result,stamp)
            if steady-getattr(self,'_candidate_bulk_at',-math.inf)>=.5:
                markers.markers=[m for m in markers.markers if m.id!=0]+[state]
                for marker in markers.markers:marker.header.stamp=stamp
                self._candidate_bulk_at=steady
            else:markers=MarkerArray(markers=[state])
        self.candidate_pub.publish(markers)
        paths = {'original_lane_center':result.get('original_lane',()),
                 'left_lane_center':result.get('left_lane',()), 'right_lane_center':result.get('right_lane',()),
                 'avoidance_selected_path':result.get('points',()) if result.get('active') else (),
                 'avoidance_return_path':result.get('return_path',()) if not result.get('blocked') else ()}
        for name, points in paths.items():
            if not hasattr(self,'_diagnostic_path_cache'):self._diagnostic_path_cache={}
            cached=self._diagnostic_path_cache.get(name)
            if cached is None or cached[0] is not points:
                msg=Path();msg.header.frame_id='map'
                for point in points:
                    p=PoseStamped();p.header=msg.header
                    p.pose.position.x,p.pose.position.y,p.pose.position.z=map(float,point)
                    p.pose.orientation.w=1.;msg.poses.append(p)
                self._diagnostic_path_cache[name]=(points,msg)
            else:msg=cached[1]
            msg.header.stamp=stamp
            for p in msg.poses:p.header.stamp=stamp
            self._avoidance_path_publishers[name].publish(msg)

    def publish_planning_diagnostics(self, plan_started, speed_elapsed,
            occlusion_elapsed, local_result, recommended_speed, *,
            planning_elapsed_ms=None):
        """Publish the existing planning timing/state diagnostic payload."""
        if planning_elapsed_ms is None:
            planning_elapsed_ms=(time.monotonic()-plan_started)*1000.
        self.diagnostics_pub.publish(String(data=json.dumps(dict(
            planning_elapsed_ms=planning_elapsed_ms,
            normal_speed_elapsed_ms=speed_elapsed,
            normal_occlusion_elapsed_ms=occlusion_elapsed,
            local_path_length_m=local_result['path_length_m'] if local_result else 0.,
            nearest_path_distance_m=local_result['nearest_distance_m'] if local_result else None,
            s4_control_horizon_m=getattr(self,'_s4_control_horizon',None),
            route_error=getattr(self,'_route_error',''),
            normal_merge_corrections=self._route_result.get('normal_merge_corrections',[]) if self._route_result else [],
            normal_center_corrections=self._route_result.get('normal_center_corrections',[]) if self._route_result else [],
            normal_center_rejections=self._route_result.get('normal_center_rejections',[]) if self._route_result else [],
            normal_occlusion=getattr(self,'_normal_occlusion_state',{}),
            remaining_waypoints=self._route_result.get('remaining_waypoints') if self._route_result else None,
            configured_cruise_kmh=self.get_parameter('cruise_speed_kmh').value,
            recommended_speed_kmh=recommended_speed,
            reset_history=getattr(self,'_reset_history',[]),
            safety_history=getattr(self,'_safety_history',[]),
            deceleration_to_avoidance_m=required_deceleration_distance(
                max(0.,self.latest_speed_kmh),self.avoidance_planner.config.avoid_speed_kmh,
                deceleration_mps2=self.avoidance_planner.config.deceleration_mps2)
                if _finite_number(self.latest_speed_kmh) else None),allow_nan=False)))

    def ego_status_callback(self,msg):
        # MORAI native ROS2 front_steer_angle is right-positive degrees.
        # Stationary SIM measurement: command +.02 -> measured +.7 degrees.
        angle=math.radians(msg.front_steer_angle)/self.avoidance_planner.config.steering_sign
        self._ego_status_received_ns=self.get_clock().now().nanoseconds
        if not math.isfinite(angle) or abs(angle)>self.avoidance_planner.config.max_wheel_angle_rad+1e-6:
            self.latest_turn_curvature=math.nan
            self.stop_for_safety('INVALID_EGO_STEERING')
            return
        self.latest_turn_curvature=math.tan(angle)/self.avoidance_planner.config.wheelbase_m
        velocity=msg.velocity
        if not all(_finite_number(v) for v in (velocity.x,velocity.y,velocity.z)):
            self.latest_speed_kmh=math.nan;self.stop_for_safety('INVALID_EGO_SPEED');return
        speed=math.hypot(velocity.x,velocity.y,velocity.z)
        # Native MORAI velocity is vehicle-local; retain meaningful reverse.
        self.latest_speed_kmh=3.6*(-speed if velocity.x<-.02 else 0. if velocity.x<0. else speed)
        if getattr(self, 'signal_bridge', None) is not None:
            self.signal_bridge.speed = self.latest_speed_kmh
            self.signal_bridge.speed_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec

    def localization_reset_callback(self,msg):
        try:
            event=json.loads(msg.data)
            if event.get('schema_version')!=1 or event.get('state') not in ('PENDING','CONFIRMED','CANCELLED'):
                return
            key=(event['session_id'],event['seq'],event['state'])
            if key==self._last_reset_event:return
            age=(self.get_clock().now().nanoseconds-event['stamp_ns'])/1e9
            if not 0<=age<=2.:return
            if event['state']=='CONFIRMED' and (len(event.get('position_xy',()))!=2 or
                    not all(_finite_number(v) for v in event['position_xy'])):return
        except (ValueError,KeyError,TypeError):return
        self._last_reset_event=key;self._reset_history.append(event)
        self._reset_history=self._reset_history[-20:]
        self.set_parameters([Parameter('enable_drive',value=False)])
        self._return_search.cancel()
        self._entry_search.cancel()
        # A pose reset invalidates a maneuver, never an existing hard latch.
        if event['state']=='CONFIRMED' and self.avoidance_planner.state!='BLOCKED':self.avoidance_planner.reset()
        self._relocation=event;self._relocation_stamps.clear()
        self._validation_pending_stamp_ns=None;self._validation_fresh_stamps.clear()
        self._publish_relocalization_stop()
        if event['state']=='CONFIRMED':
            self._progress_index=None;self._progress_arc_m=None
            self._route_key=None;self._route_result=None;self._previous_speed_mode=None
            self._previous_planner_target_kmh=None
            self.map_matcher.previous_link_id=None
        self.get_logger().info('Planning relocation: '+json.dumps(event))

    def _publish_relocalization_stop(self):
        path=Path();path.header.frame_id='map';path.header.stamp=self.get_clock().now().to_msg()
        self.target_speed_pub.publish(Float32(data=0.));self.local_path_pub.publish(path)
        PlanningNode._publish_behavior_plan(self,
            path, 0.0, 0.0, 'RELOCALIZING', 'LOCALIZATION_RESET',
            common_stop=True)
        self.drive_status_pub.publish(String(data='DISABLED'))
        self.fsm_state_pub.publish(String(data='WAIT_FOR_LOCALIZATION'))
        self.state_pub.publish(String(data='RELOCALIZING'))
        self.publish_avoidance(dict(state='RELOCALIZING',stage='RELOCALIZING',blocked=True,
            points=(),active=False,reason='LOCALIZATION_RESET',reset_event=self._relocation))

    def _relocation_ready(self):
        event=self._relocation
        if event['state']=='PENDING' or self.latest_pose is None:return False
        now=self.get_clock().now().nanoseconds
        stamp=getattr(self,'latest_pose_stamp_ns',0)
        if stamp<=event['stamp_ns'] or not 0<=now-stamp<=600_000_000:return False
        if event['state']=='CONFIRMED' and math.dist(self.latest_pose[:2],event['position_xy'])>.75:return False
        if self.sensor_guard is not None and self.sensor_reason(now):return False
        if self.sensor_guard is not None and (self.sensor_guard.matched is None or
                self.sensor_guard.matched[0]['source_stamp_ns']<=event['stamp_ns']):return False
        self._relocation_stamps.add(stamp)
        return len(self._relocation_stamps)>=3

    def localization_callback(self, msg):
        """Store the latest pose; map matching runs only in the planning timer."""
        position = msg.pose.pose.position
        q = msg.pose.pose.orientation
        guard = getattr(self, 'sensor_guard', None)
        if guard is not None:
            source_stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            previous_stamp = getattr(self, 'latest_pose_stamp_ns', None)
            norm = math.hypot(q.x, q.y, q.z, q.w)
            now_ns = self.get_clock().now().nanoseconds
            self._s4_pose_valid = (msg.header.frame_id.lstrip('/') == 'map' and
                all(_finite_number(v) for v in (position.x, position.y, q.x, q.y, q.z, q.w)) and
                math.isclose(norm, 1., abs_tol=1e-3) and source_stamp > 0 and
                (previous_stamp is None or source_stamp > previous_stamp) and
                -guard.future_ns <= now_ns - source_stamp <= guard.max_age_ns)
            if not self._s4_pose_valid:
                self.stop_for_sensor('PLANNING_LOCALIZATION_INVALID')
                return
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        self.latest_pose = (position.x, position.y, yaw)
        self.latest_pose_stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        self.latest_pose_received_ns=self.get_clock().now().nanoseconds
        speed = msg.twist.twist.linear.x
        turn = msg.twist.twist.angular.z
        # EKF roundoff near rest is not reverse motion; meaningful reverse
        # velocity still reaches the planner's rejection unchanged.
        if not getattr(self,'_use_ego_status',False):
            self.latest_speed_kmh = (0. if -.001 <= speed < 0. else float(speed)*3.6) if _finite_number(speed) else math.nan
            self.latest_turn_curvature = (float(turn)/speed if _finite_number(speed)
                and _finite_number(turn) and abs(speed)>.05 else 0. if _finite_number(turn) and abs(turn)<.005 else math.nan)

    def plan(self):
        """Publish routes, recommendations and guarded, time-limited commands.

        Cache failures too, so an unreachable route does not trigger a search
        every tick. Match loss retains progress/cache but publishes no Path.
        An active route configuration change invalidates both immediately.
        """
        plan_started=time.monotonic()
        behavior_local_path=Path();behavior_local_path.header.frame_id='map'
        behavior_local_path.header.stamp=self.get_clock().now().to_msg()
        speed_elapsed=occlusion_elapsed=0.
        self._normal_occlusion_state={}
        PlanningNode.drain_atomic_vehicle_state(self)
        PlanningNode.drain_atomic_sensor(self)
        if getattr(self,'_relocation',None) is not None:
            if not self._relocation_ready():
                self._publish_relocalization_stop();return
            self._relocation=None
        # Whole timer duration includes route extraction, global path publication
        # and candidate search. Steady time also covers a paused ROS clock.
        s4_started = time.perf_counter() if getattr(self, 'distance_safety', None) else None
        PlanningNode.refresh_sensor(self, self.get_clock().now().nanoseconds)
        if s4_started is not None:
            self.refresh_distance(s4_started)
        for name in ('cruise_speed_kmh', 'sharp_curve_speed_kmh'):
            setattr(self.speed_planner, name, self.get_parameter(name).value)
        avoidance_result = None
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
        mission_start='';mission_occurrence=-1
        if getattr(self,'_mission_routing_enabled',False):
            mission_start=self.get_parameter('route_start_link_id').value
            mission_occurrence=self.get_parameter('route_link_occurrence').value
            if mission_start and use_waypoints:route_key=(*route_key,mission_start,mission_occurrence)
        if route_key != self._route_key:
            if self._route_key is not None and self.avoidance_planner.state!='NORMAL':
                # An operator may replace a mission while disarmed and parked.
                # Preserve genuine hard latches; never relabel them as a route fault.
                if self.avoidance_planner.state!='BLOCKED':
                    if self._stationary_route_edit():
                        self.avoidance_planner.reset()
                        self._sensor_resume_validation=False
                    else:
                        self.avoidance_planner.stop('ROUTE_CHANGED_DURING_AVOIDANCE')
            self._route_key = None
            self._route_result = None
            self._progress_index = None
            self._progress_arc_m = None
            self._previous_speed_mode = None
            self._previous_planner_target_kmh = None
            self._speed_recovery_target_kmh=None
            self._speed_recovery_stamp_s=None
            self._validation_pending_stamp_ns=None
            self._validation_fresh_stamps.clear()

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
            result = self.map_matcher.match(x, y, math.degrees(yaw))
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
                    if use_waypoints:
                        self._route_error=''
                        if mission_start:
                            try:
                                self._route_result=mission_suffix(self.dijkstra_planner,mission_start,
                                    route_node_ids,current_link,mission_occurrence)
                            except (ValueError,TypeError,KeyError,IndexError) as error:
                                self._route_result=None;self._route_error=str(error)
                                self.get_logger().warning('Mission resume rejected: '+str(error))
                        else:
                            self._route_result = self.dijkstra_planner.plan_route(current_link, route_node_ids)
                    else:
                        self._route_result = self.dijkstra_planner.plan(
                            current_link, goal_node_id,
                        )
                    if self._route_result is not None and getattr(self,'_normal_merge_correction',False):
                        from .route_clearance import correct_route
                        try:
                            self._route_result=correct_route(self._route_result,
                                self.avoidance_planner.network,self.avoidance_planner.body,
                                surveyed_centering=getattr(self,'_normal_surveyed_center',False))
                        except ValueError as error:
                            self._route_error=str(error)
                            self._route_result=None
                            self.get_logger().error('Normal merge correction rejected: '+str(error))
                    self._route_key = route_key
                    self._progress_index = None
                    self._progress_arc_m = None
                    if getattr(self,'_goal_approach',None) is not None:
                        self._goal_approach.reset()
                        self._goal_state = {}

                if self._route_result is None:
                    state_value = 'GLOBAL_PATH_NOT_FOUND'
                else:
                    state_value = 'GLOBAL_PATH_READY'
                    path = Path()
                    path.header.frame_id = self.get_parameter('global_path_frame_id').value
                    path.header.stamp = self.get_clock().now().to_msg()
                    # The route is fixed between editor/goal changes. Reuse its
                    # ROS message instead of allocating thousands of poses at
                    # every tick and starving the sensor callbacks.
                    key=(self._route_key,id(self._route_result),path.header.frame_id)
                    cached=getattr(self,'_global_path_cache',None)
                    cache_changed=cached is None or cached[0]!=key
                    if cache_changed:
                        global_path=Path();global_path.header=path.header
                        for point in self._route_result['points']:
                            pose=PoseStamped();pose.header=global_path.header
                            pose.pose.position.x=float(point[0])
                            pose.pose.position.y=float(point[1])
                            pose.pose.position.z=float(point[2])
                            pose.pose.orientation.w=1.
                            global_path.poses.append(pose)
                        self._global_path_cache=(key,global_path)
                    else:
                        global_path=cached[1]
                        # Pose headers share this header object from creation.
                        global_path.header.stamp=path.header.stamp
                    # A fixed full mission is display/reference data. Its ROS
                    # serialization can dominate the 10 Hz safety callback on
                    # K-City's long route even when Python poses are cached.
                    # S4 refreshes it at 1 Hz (immediately on route changes);
                    # local control paths and safety inputs keep their rate.
                    if getattr(self,'sensor_guard',None) is None:
                        self.global_path_pub.publish(global_path)
                        self._global_path_published_ns=now_ns
                    elif cache_changed:
                        # The guard runs after this mutually-exclusive plan
                        # callback. Periodic refresh is owned by the separate
                        # 1 Hz timer, so neither publish can expire an already
                        # admitted sensor transaction midway through safety.
                        self._s4_global_path_guard.trigger()

                    prepared=getattr(self,'_prepared_route',None)
                    if prepared is None or prepared[0] is not self._route_result:
                        self._prepared_route=(self._route_result,
                            self.local_path_planner.prepare(self._route_result['points']))
                    normal_reacquire=bool(getattr(self,'_normal_progress_reacquire_pending',False))
                    previous_index=(getattr(self,
                        '_normal_progress_reacquire_index',self._progress_index)
                        if normal_reacquire else self._progress_index)
                    previous_arc=(getattr(self,
                        '_normal_progress_reacquire_arc_m',self._progress_arc_m)
                        if normal_reacquire else self._progress_arc_m)
                    local_result = self.local_path_planner.extract(
                        self._prepared_route[1], x, y,
                        horizon_m=self.get_parameter('local_path_length_m').value,
                        previous_index=previous_index,
                        search_back=self.get_parameter('local_path_search_back').value,
                        search_forward=self.get_parameter('local_path_search_forward').value,
                        resample_spacing_m=self.get_parameter('local_path_resample_spacing_m').value,
                        previous_arc_m=previous_arc,
                    )
                    maximum_start_distance=getattr(
                        self,'_max_local_path_start_distance',math.inf)
                    if normal_reacquire:
                        # A verified avoidance return may roll normal progress
                        # back only inside the existing bounded search window.
                        # It must never attach to a nearby parallel occurrence
                        # of the full mission route.  Reuse the unchanged
                        # lateral acquisition contract for this handoff only.
                        maximum_start_distance=min(maximum_start_distance,
                            self.avoidance_planner.config.acquisition_lateral_m)
                    external_path_selected = bool(getattr(
                        self.avoidance_planner, 'external_path_selected', False))
                    if (local_result is not None and not external_path_selected
                            and self.avoidance_planner.state in ('NORMAL','DETECT')
                            and local_result['nearest_distance_m']>maximum_start_distance):
                        self.get_logger().warning('Local path is too far from Ego; relocation/replanning required',throttle_duration_sec=5.)
                        local_result=None;state_value='LOCAL_PATH_OUT_OF_RANGE'
                    if local_result is not None:
                        self._progress_index = local_result['nearest_index']
                        self._progress_arc_m = local_result['progress_arc_m']
                        # Use the just-matched pose before variable-duration
                        # obstacle planning changes the interval between checks.
                        if getattr(self, 'signal_bridge', None) is not None:
                            self.signal_bridge.publish(
                                self._route_result, self.dijkstra_planner.links_by_id, route_node_ids,
                                self._progress_arc_m, self.latest_pose, self.latest_pose_stamp_ns,
                                status_value, state_value, current_link, distance, heading_diff,
                                local_result['points'], local_result['progress_segment_index'])
                        if normal_reacquire:
                            self._normal_progress_reacquire_pending=False
                            self._normal_progress_reacquire_index=None
                            self._normal_progress_reacquire_arc_m=None
                        if getattr(self,'_goal_approach',None) is not None:
                            try:
                                self._goal_state = self._goal_approach.update(
                                    self._route_result['points'],
                                    max(0.,self._prepared_route[1].cumulative[-1]-self._progress_arc_m),
                                    (x,y,yaw),self.latest_speed_kmh,now_ns/1e9,armed=enable_drive)
                            except (ValueError,TypeError,OverflowError) as error:
                                self.stop_for_safety('INVALID_GOAL_APPROACH_INPUT')
                                self._goal_state=dict(phase='INVALID_INPUT',reached=False,
                                    speed_cap_kmh=0.,reason=str(error))
                        active_local_points = local_result['points']
                        hazard_points = active_local_points
                        s4_kwargs = {}
                        control_horizon = getattr(self,'_s4_control_horizon',self.get_parameter('local_path_length_m').value)
                        if s4_started is not None:
                            policy = self.distance_safety.policy
                            preview = self.local_path_planner.extract(
                                self._prepared_route[1], x, y, horizon_m=policy.preview_m,
                                previous_index=self._progress_index,
                                search_back=self.get_parameter('local_path_search_back').value,
                                search_forward=self.get_parameter('local_path_search_forward').value,
                                resample_spacing_m=self.get_parameter('local_path_resample_spacing_m').value,
                                previous_arc_m=self._progress_arc_m)
                            hazard_points = preview['points'] if preview else ()
                            self.refresh_distance(s4_started, self._route_result.get('link_ids', ()))
                            metrics = self._s4_distance_state
                            # An unpaired sensor frame already holds STOP with
                            # its bounded recovery timer; absent distance metrics
                            # must not relabel that first cause as a map fault.
                            if self._sensor_pause is None and (not hazard_points or arc(hazard_points)[-1] < metrics.get('stopping_required_m', math.inf)):
                                self.stop_for_safety('S4_DISTANCE_MAP_STOPPING_SUPPORT')
                            evidence = self.distance_safety.evidence
                            if evidence and hazard_points and metrics.get('stopping_required_m'):
                                corridor = control_local_path(hazard_points, (x, y, yaw), metrics['stopping_required_m'])
                                if max(map(abs, curvatures(corridor)), default=math.inf) > evidence.max_curvature:
                                    self.stop_for_safety('S4_DISTANCE_OBSERVATION_CURVATURE_SCOPE')
                            control_horizon = policy.control_horizon_m
                            s4_kwargs = dict(hazard_reference=hazard_points,
                                entry_reserve_m=metrics.get('entry_reserve_m', 0.),
                                stopping_required_m=metrics.get('stopping_required_m'),
                                entry_observation_m=self.distance_safety.evidence.forward_range_m
                                    if self.distance_safety.evidence else 0.,
                                observation_curvature_limit=self.distance_safety.evidence.max_curvature
                                    if self.distance_safety.evidence else 0.)

                        if getattr(self.avoidance_planner,'complete_offset_search',False):
                            s4_kwargs['route_waypoints']=tuple((identifier,tuple(
                                self.dijkstra_planner.nodes_by_id[identifier]['point']))
                                for identifier in (route_node_ids or ()))
                        receipt = self.obstacle_received_ns
                        observation_valid = self.latest_obstacle_valid and (receipt is None or
                            0 <= (now_ns-receipt)/1e9 <= self.get_parameter('avoidance_observation_timeout_sec').value)
                        pose_receipt=getattr(self,'latest_pose_received_ns',None)
                        if pose_receipt is not None:
                            observation_valid=observation_valid and 0 <= (now_ns-pose_receipt)/1e9 <= self.get_parameter('avoidance_observation_timeout_sec').value
                        if self._use_ego_status:
                            receipt=self._ego_status_received_ns
                            observation_valid=observation_valid and receipt is not None and 0 <= (now_ns-receipt)/1e9 <= self.get_parameter('avoidance_observation_timeout_sec').value
                        stamp=getattr(self,'latest_pose_stamp_ns',None)
                        validation_start=time.perf_counter()
                        validation_stop=False
                        control_points=None
                        try:
                            try:
                                validation_stop=enable_drive and self.avoidance_planner.needs_validation_stop(
                                    hazard_points,self.latest_obstacle_groups)
                            except (ValueError,TypeError,OverflowError):
                                # Unknown footprint extent must still reach the
                                # planner's latched rejection, not become a
                                # transient preprocessing exception/free road.
                                validation_stop=enable_drive
                            if validation_stop:
                                # Send STOP BEFORE lengthy validation, never
                                # leave the previous motion command live while
                                # searching a new maneuver/changed obstacle.
                                stop=Path();stop.header=path.header
                                self.local_path_pub.publish(stop)
                                self.target_speed_pub.publish(Float32(data=0.))
                            if self._sensor_pause is not None:
                                avoidance_result=self._sensor_hold_result()
                            else:
                                avoidance_result = self.avoidance_planner.plan(active_local_points,
                                    self.latest_obstacle_groups,(x,y,yaw),speed_kmh=self.latest_speed_kmh,
                                    actual_curvature=self.latest_turn_curvature,current_link_id=current_link,
                                    route_link_ids=self._route_result.get('link_ids',()),observation_valid=observation_valid,
                                    route_link_index=link_index_at_progress(self._route_result,self.dijkstra_planner,
                                        current_link,self._progress_arc_m) if mission_start else None,
                                    observation_stamp_ns=getattr(self,'obstacle_stamp_ns',None),
                                    motion_authorized=(not self.avoidance_planner.config.continuous_lane_follow or
                                        enable_drive and self._validation_pending_stamp_ns is None and
                                        not self._sensor_resume_validation and self._sensor_pause is None),
                                    control_horizon_m=control_horizon,now_sec=(now_ns-self._sensor_pause_offset_ns)/1e9,
                                    global_reference=self._route_result.get('points',active_local_points),
                                    return_search=self._return_search,entry_search=self._entry_search, **s4_kwargs)
                            if (not isinstance(avoidance_result,dict) or
                                    not isinstance(avoidance_result.get('blocked'),bool) or
                                    'points' not in avoidance_result or 'state' not in avoidance_result):
                                raise ValueError('missing avoidance result')
                            if avoidance_result.get('normal_progress_reacquire') is True:
                                # Preserve the current route occurrence and
                                # permit only the configured bounded rollback.
                                # Clearing both hints searched the whole 2.44 km
                                # route and could select a parallel lane after
                                # an otherwise valid static return.
                                prepared=self._prepared_route[1]
                                search_back=self.get_parameter(
                                    'local_path_search_back').value
                                current_index=max(0,min(int(self._progress_index),
                                    len(prepared.cumulative)-1))
                                anchor=max(0,current_index-search_back)
                                self._normal_progress_reacquire_index=anchor
                                self._normal_progress_reacquire_arc_m=\
                                    float(prepared.cumulative[anchor])
                                self._normal_progress_reacquire_pending=True
                            if not avoidance_result['blocked'] and avoidance_result.get('active'):
                                points=avoidance_result['points']
                                if (len(points)<2 or any(len(p)!=3 or not all(_finite_number(v) for v in p)
                                                       for p in points)):
                                    raise ValueError('invalid avoidance control geometry')
                                # Window extraction is part of validation:
                                # failure must latch STOP before any publish.
                                control_points=control_local_path(points,(x,y,yaw),
                                    control_horizon)
                        except Exception as error:
                            self.get_logger().error(f'Avoidance validation failed: {error}')
                            avoidance_result=self.avoidance_planner.stop('INVALID_AVOIDANCE_RESULT')
                        elapsed=time.perf_counter()-validation_start
                        avoidance_result['validation_elapsed_ms']=elapsed*1000.
                        if not avoidance_result['blocked'] and enable_drive and (avoidance_result.get('active') or self._sensor_resume_validation):
                            # A verified fixed path still receives body, motion
                            # and PP checks every cycle. CPU time over 50 ms is
                            # not a new path/hazard and must not restart the
                            # three-pose interlock. Actual stale inputs are
                            # rejected by the unchanged sensor gates below.
                            if validation_stop:
                                self._validation_pending_stamp_ns=stamp if stamp is not None else -1
                                self._validation_fresh_stamps.clear()
                            pending=self._validation_pending_stamp_ns
                            if pending is not None:
                                if stamp is not None and stamp>pending:
                                    self._validation_fresh_stamps.add(stamp)
                                if len(self._validation_fresh_stamps)<3:
                                    # A successful check on an old pose is not
                                    # permission to drive. Require three distinct
                                    # fresh odometry frames revalidated against
                                    # the fixed path/controller before release.
                                    avoidance_result=dict(avoidance_result,state='VALIDATING',points=(),
                                        blocked=True,reason='WAIT_FRESH_VALIDATION')
                                else:
                                    self._validation_pending_stamp_ns=None
                                    self._validation_fresh_stamps.clear()
                                    self._sensor_resume_validation=False
                        guard = getattr(self, 'sensor_guard', None)
                        sensor_reason = self.sensor_reason(self.get_clock().now().nanoseconds) if guard else ''
                        if sensor_reason:
                            avoidance_result = self.stop_for_sensor(sensor_reason)
                        if s4_started is not None:
                            distance_stop = self.refresh_distance(s4_started, self._route_result.get('link_ids', ()))
                            if distance_stop:
                                avoidance_result = distance_stop
                        active_local_points = avoidance_result['points']
                        if avoidance_result['blocked']:
                            active_local_points=()
                        elif control_points is not None:
                            active_local_points=control_points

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
                        behavior_local_path=local_path

                        speed_kwargs=dict(previous_speed_mode=self._previous_speed_mode)
                        if getattr(self.speed_planner,'anticipatory',False):
                            speed_kwargs['measured_speed_kmh']=self.latest_speed_kmh
                            speed_kwargs['measured_curvature']=self.latest_turn_curvature
                        speed_started=time.monotonic()
                        speed_result = self.speed_planner.plan(active_local_points,**speed_kwargs)
                        speed_elapsed=(time.monotonic()-speed_started)*1000.
                        if (speed_result is not None
                                and _finite_number(speed_result['target_speed_kmh'])
                                and speed_result['target_speed_kmh'] >= 0):
                            held_speed=continued_sharp_curve_speed(
                                speed_result['target_speed_kmh'],
                                speed_result.get('speed_mode'),
                                self._previous_speed_mode,
                                getattr(self,'_previous_planner_target_kmh',None),
                                self.speed_planner.sharp_curve_speed_kmh)
                            if held_speed is not None:
                                speed_result=dict(speed_result)
                                curve_floor_held=(held_speed<
                                    speed_result['target_speed_kmh']-1e-9)
                                speed_result['target_speed_kmh']=held_speed
                                speed_result['curve_floor_held']=curve_floor_held
                                if curve_floor_held:
                                    speed_result['constraint_speed_kmh']=held_speed
                                    speed_result['constraint_reason']='SHARP_CURVE_HOLD'
                                    speed_result['braking_constraint_distance_m']=0.
                                speed_valid = True
                                recommended_speed = held_speed
                                speed_mode = speed_result['speed_mode']
                                speed_curvature = speed_result['representative_curvature']
                                speed_max_curvature = speed_result['max_curvature']
                            if (getattr(self,'_normal_occlusion_enabled',False) and
                                    speed_valid and avoidance_result.get('state')=='NORMAL'):
                                from .normal_occlusion import (occlusion_limit,
                                    phase_a_normal_occlusion_state)
                                try:
                                    occlusion_started=time.monotonic()
                                    unified=phase_a_normal_occlusion_state(
                                        avoidance_result)
                                    if unified is not None:
                                        self._normal_occlusion_state=unified
                                    else:
                                        guard=getattr(self,'sensor_guard',None)
                                        matched=guard.matched if guard is not None else None
                                        age=max(0.,(now_ns-matched[0]['source_stamp_ns'])/1e9) if matched else .6
                                        self._normal_occlusion_state=occlusion_limit(active_local_points,
                                            self.latest_obstacle_groups,(x,y,yaw),self.avoidance_planner.body,
                                            deceleration_mps2=self.avoidance_planner.config.deceleration_mps2,
                                            source_age_s=age,
                                            tracking_margin_m=(self.avoidance_planner.config.tracking_limit_m+
                                                self.avoidance_planner.config.obstacle_margin_m),
                                            native_geometry=self.avoidance_planner.config.native_obstacle_geometry,
                                            sensor_forward_m=self.get_parameter('normal_occlusion_sensor_forward_m').value)
                                    occlusion_elapsed=(time.monotonic()-occlusion_started)*1000.
                                    visibility_cap=self._normal_occlusion_state['speed_cap_kmh']
                                    if visibility_cap is not None:recommended_speed=min(recommended_speed,visibility_cap)
                                except (ValueError,TypeError,OverflowError) as error:
                                    avoidance_result=self.stop_for_safety('INVALID_NORMAL_OCCLUSION_INPUT')
                                    self._normal_occlusion_state=dict(reason=str(error),speed_cap_kmh=0.)
                                    recommended_speed=0.
                            if speed_valid:
                                goal_cap = getattr(self,'_goal_state',{}).get('speed_cap_kmh')
                                if goal_cap is not None:
                                    recommended_speed = min(recommended_speed,goal_cap)

        if local_result is None:
            self.avoidance_planner.invalidate_observation()
        if avoidance_result is None:
            avoidance_result = dict(state='BLOCKED',points=(),blocked=True,reason='PLANNING_NOT_READY',active=False)
        # D/F stages a successful NORMAL path until its final source-age gate
        # and positive target publication.  Keep optional visualization and
        # avoidance diagnostics out of that critical interval: a DDS publish
        # scheduling point must not make an otherwise valid transaction expire
        # before its staged path/target commit.  STOP results, active maneuvers
        # and disarmed inspection retain their existing publication order.
        defer_normal_avoidance_publish = bool(
            enable_drive and getattr(self, '_d_normal_transaction', False)
            and not avoidance_result.get('blocked', True))
        avoidance_publish_completed = False
        if not defer_normal_avoidance_publish:
            PlanningNode.publish_avoidance(self, avoidance_result)
            avoidance_publish_completed = True

        # Hysteresis belongs to speed classification only. Invalid planning
        # input or a route change must not carry a stale mode into recovery.
        self._previous_speed_mode = speed_mode if speed_valid else None
        self._previous_planner_target_kmh=(
            float(speed_result['target_speed_kmh'])
            if speed_valid else None)

        target_error = Float32()
        target_error.data = 0.0

        target_speed = Float32()
        target_speed.data = 0.0
        requested_target_speed = 0.0
        drive_status = 'DISABLED'
        if enable_drive:
            duration = self.get_parameter('drive_duration_sec').value
            if not _finite_number(duration) or duration <= 0:
                drive_status = 'INVALID_CONFIG'
            else:
                # Live duration changes may shorten, but never extend a session.
                if self._drive_session_duration_sec is None:
                    self._drive_session_duration_sec = duration
                else:
                    self._drive_session_duration_sec = min(self._drive_session_duration_sec, duration)
                elapsed_sec = (now_ns - self._drive_session_start_ns) / 1e9
                if self._drive_session_expired or elapsed_sec >= self._drive_session_duration_sec:
                    # Expiry is latched until an observed false -> true edge.
                    self._drive_session_expired = True
                    drive_status = 'EXPIRED'
                elif (state_value == 'GLOBAL_PATH_READY' and status_value == 'MATCHED'
                      and local_result is not None and speed_result is not None
                      and speed_valid):
                    requested_target_speed = float(recommended_speed)
                    drive_status = 'ACTIVE'
                else:
                    drive_status = 'NOT_READY'

        guard = getattr(self, 'sensor_guard', None)
        sensor_reason = self.sensor_reason(self.get_clock().now().nanoseconds) if guard else ''
        if sensor_reason:
            avoidance_result = self.stop_for_sensor(sensor_reason)
            if defer_normal_avoidance_publish:
                # stop_for_sensor has already emitted zero speed and an empty
                # path. Preserve immediate STOP diagnostics instead of waiting
                # for the ordinary final output block below.
                PlanningNode.publish_avoidance(self, avoidance_result)
                avoidance_publish_completed = True
        if s4_started is not None:
            distance_stop = self.refresh_distance(s4_started,
                self._route_result.get('link_ids', ()) if self._route_result else ())
            if distance_stop:
                avoidance_result = distance_stop
                self.publish_avoidance(avoidance_result)
                avoidance_publish_completed = True
        if local_result is None and getattr(self, 'signal_bridge', None) is not None:
            self.signal_bridge.publish(
                self._route_result, self.dijkstra_planner.links_by_id, route_node_ids,
                self._progress_arc_m, self.latest_pose, self.latest_pose_stamp_ns,
                status_value, state_value, current_link, distance, heading_diff, None, None)
        previous_fsm_state = self.fsm.state

        fsm_state_value = self.fsm.update(
            localization_ready=self.latest_pose is not None,
            map_match_ready=status_value == 'MATCHED',
            global_path_ready=state_value == 'GLOBAL_PATH_READY',
            local_path_ready=local_result is not None,
            speed_ready=speed_valid,
            drive_status=drive_status,
            obstacle_avoid_requested=avoidance_result.get('active',False),
            traffic_stop_requested=False,
            emergency_stop_requested=avoidance_result['blocked'] and local_result is not None,
            goal_reached=getattr(self,'_goal_state',{}).get('reached',False),
        )

        if fsm_state_value != previous_fsm_state:
            self.get_logger().info(
                f'FSM transition: {previous_fsm_state} -> {fsm_state_value}'
            )

        # High-level FSM is the final motion gate.
        # Speed Planning may recommend a speed, but motion is permitted
        # only while the FSM is explicitly in DRIVING.
        if self.fsm.motion_allowed:
            cap = avoidance_result.get('speed_cap_kmh')
            target_speed.data = min(requested_target_speed,cap) if cap is not None else requested_target_speed
        else:
            target_speed.data = 0.0
        if self.speed_sign_limit is not None:
            before_external_cap = float(target_speed.data)
            target_speed.data = self.speed_sign_limit.limit(
                before_external_cap, now_ns)
            cap_diagnostics = self.speed_sign_limit.diagnostics(now_ns)
            cap_diagnostics.update(
                target_before_cap_kmh=before_external_cap,
                target_after_cap_kmh=float(target_speed.data))
            self.external_speed_cap_pub.publish(String(
                data=json.dumps(cap_diagnostics, separators=(',', ':'))))
        if self.school_zone_limit is not None:
            auto_exit_ready = self.school_zone_exit.update(
                route=self._route_result,
                local=local_result,
                pose=self.latest_pose,
                stamp=getattr(self, 'latest_pose_stamp_ns', None),
                now=now_ns,
                speed=getattr(self, 'latest_speed_kmh', None),
                link=current_link,
                state=self.school_zone_limit.state,
                active=(drive_status == 'ACTIVE'
                        and self.school_zone_limit.observed_ns is not None
                        and 0 <= now_ns-self.school_zone_limit.observed_ns
                        <= 750_000_000))
            request = self.school_zone_exit_request
            if request is not None and request.done():
                response = request.result()
                if response is not None and response.success:
                    self.school_zone_exit.clear_observations()
                    auto_exit_ready = False
                self.school_zone_exit_request = None
            if (auto_exit_ready and self.school_zone_exit_request is None
                    and self.school_zone_exit_client.service_is_ready()):
                self.school_zone_exit_request = (
                    self.school_zone_exit_client.call_async(Trigger.Request()))
            before_school_zone = float(target_speed.data)
            target_speed.data = self.school_zone_limit.limit(
                before_school_zone, now_ns)
            self.school_zone_pub.publish(String(data=json.dumps({
                'planning_school_latch': self.school_zone_limit.latched,
                'observed_state': self.school_zone_limit.state,
                'speed_cap_kmh': self.school_zone_limit.cap(now_ns),
                'map_exit_config_valid': self.school_zone_exit.boundary is not None,
                'auto_exit_ready': auto_exit_ready,
                'auto_exit_station_m': self.school_zone_exit.station,
                'target_before_school_zone_kmh': before_school_zone,
                'target_after_school_zone_kmh': float(target_speed.data),
            }, separators=(',', ':'))))
        raw_target_speed=float(target_speed.data)
        recovery_limited=False
        if not enable_drive:
            self._speed_recovery_target_kmh=None
            self._speed_recovery_stamp_s=None
        else:
            previous=getattr(self,'_speed_recovery_target_kmh',None)
            previous_stamp=getattr(self,'_speed_recovery_stamp_s',None)
            elapsed=(max(0.,plan_started-previous_stamp)
                if previous_stamp is not None else 0.)
            recovery_acceleration=getattr(
                self,'_speed_recovery_acceleration_mps2',0.)
            released=release_limited_speed(raw_target_speed,previous,elapsed,
                recovery_acceleration)
            if released is None:
                target_speed.data=0.
                self._speed_recovery_target_kmh=0.
            else:
                target_speed.data=float(released)
                self._speed_recovery_target_kmh=float(released)
                recovery_limited=released<raw_target_speed-1e-9
            self._speed_recovery_stamp_s=plan_started
        if isinstance(speed_result,dict):
            recovery_acceleration=getattr(
                self,'_speed_recovery_acceleration_mps2',0.)
            speed_result.update(
                composed_target_before_recovery_kmh=raw_target_speed,
                published_target_speed_kmh=float(target_speed.data),
                speed_recovery_limited=recovery_limited,
                speed_recovery_acceleration_mps2=
                    recovery_acceleration)

        defer_normal_control_extras = bool(
            defer_normal_avoidance_publish and not avoidance_publish_completed)
        has_planning_diagnostics = hasattr(self,'diagnostics_pub')
        defer_normal_diagnostics = bool(
            has_planning_diagnostics and defer_normal_control_extras)
        planning_elapsed_ms=(time.monotonic()-plan_started)*1000.
        if has_planning_diagnostics and not defer_normal_diagnostics:
            PlanningNode.publish_planning_diagnostics(self, plan_started, speed_elapsed,
                occlusion_elapsed, local_result, recommended_speed,
                planning_elapsed_ms=planning_elapsed_ms)

        state = String()
        state.data = state_value

        behavior_reason = str(avoidance_result.get('reason') or fsm_state_value)
        path_specific_stop = PlanningNode._behavior_path_specific_stop(
            behavior_reason)
        common_stop = target_speed.data <= 0.05 and (
            not enable_drive
            or drive_status in ('EXPIRED', 'INVALID_CONFIG')
            or self.latest_pose is None
            or bool(sensor_reason)
            or bool(getattr(self, '_goal_state', {}).get('reached', False))
            or (avoidance_result.get('blocked', False) and not path_specific_stop)
        )
        if not enable_drive:
            behavior_reason = 'DRIVE_DISABLED'
        elif drive_status == 'EXPIRED':
            behavior_reason = 'DRIVE_EXPIRED'
        elif drive_status == 'INVALID_CONFIG':
            behavior_reason = 'DRIVE_INVALID_CONFIG'
        elif sensor_reason:
            behavior_reason = 'S4_SENSOR_' + sensor_reason
        elif getattr(self, '_goal_state', {}).get('reached', False):
            behavior_reason = 'GOAL_REACHED'

        PlanningNode._publish_behavior_plan(self,
            behavior_local_path, target_speed.data, target_error.data,
            avoidance_result.get('state', fsm_state_value), behavior_reason,
            common_stop=common_stop,
            path_obstacle_detected=bool(
                avoidance_result.get('path_obstacle_count', 0) > 0))

        if not defer_normal_control_extras:
            self.target_error_pub.publish(target_error)
        self.target_speed_pub.publish(target_speed)
        if defer_normal_control_extras:
            self.target_error_pub.publish(target_error)
        if not avoidance_publish_completed:
            # For an armed NORMAL transaction, _GatedSpeed has now repeated
            # the unchanged freshness check, flushed the staged path and
            # published the positive target. Only diagnostics follow it.
            PlanningNode.publish_avoidance(self, avoidance_result)
            avoidance_publish_completed = True
        if defer_normal_diagnostics:
            PlanningNode.publish_planning_diagnostics(self, plan_started, speed_elapsed,
                occlusion_elapsed, local_result, recommended_speed,
                planning_elapsed_ms=planning_elapsed_ms)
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
        normal_debug=getattr(self,'normal_speed_debug_pub',None)
        if normal_debug is not None:
            normal_debug.publish(String(data=json.dumps(json_safe(speed_result or {}),allow_nan=False)))
        self.speed_curvature_pub.publish(Float32(data=speed_curvature))
        self.speed_max_curvature_pub.publish(Float32(data=speed_max_curvature))
        self.drive_status_pub.publish(String(data=drive_status))
        if hasattr(self,'goal_state_pub'):
            self.goal_state_pub.publish(String(data=json.dumps(getattr(self,'_goal_state',{}),allow_nan=False)))
        for topic,parameter in (('runtime_cruise_speed','cruise_speed_kmh'),
                ('runtime_sharp_curve_speed','sharp_curve_speed_kmh')):
            value=self.get_parameter(parameter).value
            getattr(self,topic+'_pub').publish(Float32(data=float(value) if _finite_number(value) else math.nan))


def main(args=None):
    rclpy.init(args=args)

    node = PlanningNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

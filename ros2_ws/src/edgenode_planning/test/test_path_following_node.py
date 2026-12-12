"""Check ROS message handling and zero commands without starting ROS nodes."""

import json
import math
from pathlib import Path as FilePath
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.time import Time
from std_msgs.msg import Float32, Float64, String

from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.local_path_planner import LocalPathPlanner
from edgenode_planning.map_matcher import MapMatcher
from edgenode_planning.planning_fsm import PlanningFSM
from edgenode_planning.planning_node import PlanningNode
from edgenode_planning.speed_planner import SpeedPlanner
from edgenode_planning.static_obstacle_planner import StaticObstaclePlanner


def speed_spy(**kwargs):
    planner = SpeedPlanner(**kwargs)
    planner.plan = Mock(wraps=planner.plan)
    return planner


class PlanningNodeTest(unittest.TestCase):
    def setUp(self):
        self.parameters = {
            'goal_node_id': 'goal_default',
            'route_node_ids': [],
            'global_path_frame_id': 'map',
            'local_path_length_m': 20.0,
            'local_path_resample_spacing_m': 2.0,
            'local_path_search_back': 3,
            'local_path_search_forward': 10,
            'cruise_speed_kmh': 1.0,
            'curve_speed_kmh': 0.7,
            'sharp_curve_speed_kmh': 0.5,
            'obstacle_points_per_cluster': 8,
            'enable_drive': False,
            'max_drive_speed_kmh': 1.0,
            'drive_duration_sec': 15.0,
            'avoidance_observation_timeout_sec': .6,
        }
        self.route = {'points': [[0, 1, 2], [3.5, 4.5, 5.5], [6, 7, 8]]}
        self.stamp = Time(seconds=123, nanoseconds=456).to_msg()
        self.node = SimpleNamespace(
            latest_pose=None,
            map_matcher=Mock(),
            dijkstra_planner=Mock(),
            local_path_planner=Mock(wraps=LocalPathPlanner()),
            speed_planner=speed_spy(),
            _route_key=None,
            _route_result=None,
            _progress_index=None,
            _progress_arc_m=None,
            _previous_speed_mode=None,
            fsm=PlanningFSM(),
            avoidance_planner=Mock(spec=StaticObstaclePlanner),
            latest_obstacle_groups=[], latest_obstacle_valid=True,
            obstacle_received_ns=None, obstacle_stamp_ns=None,
            latest_speed_kmh=0., latest_turn_curvature=0.,
            _use_ego_status=False,_sensor_pause=None,_sensor_pause_offset_ns=0,
            _sensor_resume_validation=False,_return_search=Mock(),
            _entry_search=Mock(),
            _validation_pending_stamp_ns=None,_validation_fresh_stamps=set(),
            _candidate_marker_ids=set(),
            lane_candidate_visualization_allowed=lambda:False,
            _avoidance_path_publishers={name:Mock() for name in ('original_lane_center','left_lane_center',
                'right_lane_center','avoidance_selected_path','avoidance_return_path')},
            candidate_pub=Mock(),
            latest_obstacles=[],
            _drive_was_enabled=False,
            _drive_session_start_ns=None,
            _drive_session_expired=False,
            _drive_session_duration_sec=None,
            _drive_last_time_ns=None,
            get_parameter=lambda name: SimpleNamespace(value=self.parameters[name]),
            get_clock=Mock(),
            get_logger=Mock(),
        )
        self.node.avoidance_planner.plan.side_effect = lambda reference,*args,**kwargs: dict(
            state='NORMAL',points=reference,blocked=False,reason='',active=False)
        self.node.avoidance_planner.config = SimpleNamespace(
            continuous_lane_follow=False, avoid_speed_kmh=20.,
            deceleration_mps2=4.,acquisition_lateral_m=.15)
        self.node.avoidance_planner.needs_validation_stop.return_value=False
        self.node.avoidance_planner.state='NORMAL'
        self.node.get_clock.return_value.now.return_value.to_msg.return_value = self.stamp
        self.node.get_clock.return_value.now.return_value.nanoseconds = 123_000_000_456
        self.node.dijkstra_planner.plan.return_value = self.route
        self.node.map_matcher.match.return_value = {
            'link_id': 'link_42', 'distance': 1.25, 'heading_diff': 12.5,
        }
        for name in (
            'target_error', 'target_speed', 'state', 'current_link',
            'map_match_status', 'map_match_distance', 'map_match_heading_diff',
            'global_path', 'local_path',
            'recommended_speed', 'speed_mode', 'speed_curvature', 'speed_max_curvature',
            'drive_status','fsm_state','local_path_index','local_path_progress',
            'avoidance_state','avoidance_stage','avoidance_debug',
            'avoidance_control_state','runtime_cruise_speed','runtime_curve_speed',
            'runtime_sharp_curve_speed','runtime_max_drive_speed',
        ):
            setattr(self.node, name + '_pub', Mock())


    def output(self, name):
        return getattr(self.node, name + '_pub').publish.call_args.args[0].data


    def assert_stopped(self):
        self.assertEqual(self.output('target_speed'), 0.0)
        self.assertEqual(self.output('target_error'), 0.0)


    def assert_invalid_speed_preview(self):
        self.assertEqual(self.output('recommended_speed'), 0.0)
        self.assertEqual(self.output('speed_mode'), 'INVALID')
        self.assertTrue(math.isnan(self.output('speed_curvature')))
        self.assertTrue(math.isnan(self.output('speed_max_curvature')))
        self.assert_stopped()


    def assert_speed_preview(self, speed, mode, curvature):
        self.assertEqual(self.output('recommended_speed'), speed)
        self.assertEqual(self.output('speed_mode'), mode)
        self.assertAlmostEqual(self.output('speed_curvature'), curvature)
        self.assertAlmostEqual(self.output('speed_max_curvature'), curvature)
        for name in ('recommended_speed', 'speed_curvature', 'speed_max_curvature'):
            self.assertIsInstance(getattr(self.node, name + '_pub').publish.call_args.args[0], Float32)
        self.assertIsInstance(self.node.speed_mode_pub.publish.call_args.args[0], String)
        self.assertFalse(self.parameters['enable_drive'])
        self.assertEqual(self.output('drive_status'), 'DISABLED')
        self.assert_stopped()


    def set_speed_route(self, points):
        self.node.dijkstra_planner.plan.return_value = {'points': points}
        self.node.latest_pose = (points[0][0], points[0][1], 0.0)


    def advance_time(self, seconds):
        now = self.node.get_clock.return_value.now.return_value
        now.nanoseconds += round(seconds * 1e9)
        now.to_msg.return_value = Time(nanoseconds=now.nanoseconds).to_msg()


    def enable_straight_drive(self):
        self.set_speed_route([[x, 0, 0] for x in range(31)])
        self.parameters['enable_drive'] = True
        PlanningNode.plan(self.node)


    def install_d_normal_output_gate(self, *, transaction=True):
        """Model D/F's real staged NORMAL publishers around the base plan."""
        from edgenode_dynamic_overtake.queued_source import NormalOutputs

        self.set_speed_route([[x, 0, 0] for x in range(31)])
        self.parameters['enable_drive'] = True
        self.node._d_normal_transaction = transaction
        self.node._d_transaction_path_published = False
        self.node.sensor_reason = lambda now: ''
        self.node._entry_search = Mock()
        self.node.avoidance_planner.config = SimpleNamespace(
            continuous_lane_follow=False, avoid_speed_kmh=20.,
            deceleration_mps2=4.)
        events = []
        raw_path = self.node.local_path_pub
        raw_speed = self.node.target_speed_pub
        raw_path.publish.side_effect = lambda value: events.append(('local_path', value))
        raw_speed.publish.side_effect = lambda value: events.append(('target_speed', value))
        self.node.target_error_pub.publish.side_effect = (
            lambda value: events.append(('target_error', value)))
        outputs = NormalOutputs(raw_path, raw_speed, self.node)
        self.node.local_path_pub = outputs.path
        self.node.target_speed_pub = outputs.speed
        for name in ('avoidance_state', 'avoidance_stage', 'avoidance_debug'):
            getattr(self.node, name + '_pub').publish.side_effect = (
                lambda value, topic=name: events.append((topic, value)))
        self.node.candidate_pub.publish.side_effect = (
            lambda value: events.append(('candidate_markers', value)))
        self.node.diagnostics_pub = Mock()
        self.node.diagnostics_pub.publish.side_effect = (
            lambda value: events.append(('planning_diagnostics', value)))
        for name, publisher in self.node._avoidance_path_publishers.items():
            publisher.publish.side_effect = (
                lambda value, topic=name: events.append((topic, value)))
        return outputs, events


    def test_armed_d_normal_commits_staged_path_and_positive_target_before_diagnostics(self):
        outputs, events = self.install_d_normal_output_gate()

        PlanningNode.plan(self.node)

        topics = [name for name, _ in events]
        self.assertEqual(topics[:3], ['local_path', 'target_speed', 'target_error'])
        self.assertGreater(events[1][1].data, 0.)
        self.assertGreater(topics.index('avoidance_debug'), topics.index('target_speed'))
        self.assertGreater(topics.index('candidate_markers'), topics.index('target_speed'))
        self.assertGreater(topics.index('planning_diagnostics'), topics.index('target_speed'))
        self.assertIsNone(outputs.pending)


    def test_armed_d_normal_without_planning_diagnostics_still_commits(self):
        outputs, events = self.install_d_normal_output_gate()
        del self.node.diagnostics_pub

        PlanningNode.plan(self.node)

        topics = [name for name, _ in events]
        self.assertEqual(topics[:3], ['local_path', 'target_speed', 'target_error'])
        self.assertGreater(topics.index('avoidance_debug'), topics.index('target_speed'))
        self.assertNotIn('planning_diagnostics', topics)
        self.assertIsNone(outputs.pending)


    def test_armed_d_normal_queued_stale_source_emits_no_precommit_debug_path_or_positive_speed(self):
        from edgenode_dynamic_overtake.deadline import PlanningTransactionDeferred

        outputs, events = self.install_d_normal_output_gate()
        def cancel(_):
            raise PlanningTransactionDeferred(
                'D_EXPIRED_NORMAL_CANCEL_FOR_QUEUED_ORIGINAL')
        self.node.sensor_reason = cancel

        with self.assertRaises(PlanningTransactionDeferred):
            PlanningNode.plan(self.node)
        # plan_with_deadline performs this same discard in its exception path.
        outputs.discard()

        self.assertEqual(events, [])
        self.assertIsNone(outputs.pending)
        for name in ('avoidance_state', 'avoidance_stage', 'avoidance_debug'):
            getattr(self.node, name + '_pub').publish.assert_not_called()
        self.node.target_error_pub.publish.assert_not_called()
        self.node.candidate_pub.publish.assert_not_called()
        self.node.diagnostics_pub.publish.assert_not_called()
        for publisher in self.node._avoidance_path_publishers.values():
            publisher.publish.assert_not_called()


    def test_armed_active_maneuver_keeps_path_diagnostics_before_target(self):
        _, events = self.install_d_normal_output_gate(transaction=False)

        PlanningNode.plan(self.node)

        topics = [name for name, _ in events]
        self.assertLess(topics.index('local_path'), topics.index('avoidance_debug'))
        self.assertLess(topics.index('avoidance_debug'), topics.index('target_speed'))
        self.assertLess(topics.index('planning_diagnostics'), topics.index('target_speed'))
        self.assertLess(topics.index('target_error'), topics.index('target_speed'))


    def assert_drive(self, status, speed=0.0):
        self.assertEqual(self.output('drive_status'), status)
        self.assertAlmostEqual(self.output('target_speed'), speed)
        self.assertEqual(self.output('target_error'), 0.0)


    def assert_path(self, expected_points, frame_id='map', stamp=None, topic='global_path'):
        path = getattr(self.node, topic + '_pub').publish.call_args.args[0]
        self.assertIsInstance(path, Path)
        self.assertEqual(path.header.frame_id, frame_id)
        self.assertEqual(path.header.stamp, self.stamp if stamp is None else stamp)
        self.assertEqual(len(path.poses), len(expected_points))
        self.assertGreater(len(path.poses), 0)
        for pose, point in zip(path.poses, expected_points):
            self.assertIsInstance(pose, PoseStamped)
            self.assertEqual(pose.header, path.header)
            p = pose.pose.position
            self.assertEqual([p.x, p.y, p.z], point)
            q = pose.pose.orientation
            self.assertEqual([q.x, q.y, q.z, q.w], [0.0, 0.0, 0.0, 1.0])


    def test_runtime_readback_20_replaces_cached_3_5_in_every_speed_mode(self):
        for curvature, expected_mode, parameter in (
                (0.0, 'NORMAL', 'cruise_speed_kmh'),
                (0.07, 'NORMAL', 'cruise_speed_kmh'),
                (0.15, 'SHARP_CURVE', 'sharp_curve_speed_kmh')):
            with self.subTest(mode=expected_mode):
                self.setUp()
                self.node.speed_planner = SpeedPlanner(
                    cruise_speed_kmh=3.5, curve_speed_kmh=3.5, sharp_curve_speed_kmh=3.5)
                self.parameters.update(cruise_speed_kmh=3.5, curve_speed_kmh=3.5,
                                       sharp_curve_speed_kmh=3.5, enable_drive=True,
                                       max_drive_speed_kmh=20.0)
                self.set_local_curvature(curvature or 1e-9)
                PlanningNode.plan(self.node)
                self.assertEqual(self.output('recommended_speed'), 3.5)
                self.assertEqual(self.output('target_speed'), 3.5)
                points = self.node.local_path_planner.extract.return_value['points']
                self.parameters.update(cruise_speed_kmh=20.0, curve_speed_kmh=20.0,
                                       sharp_curve_speed_kmh=20.0)
                # Reproduce the old failure before the next Planning cycle:
                # ROS readback is 20, while the cached planner still emits 3.5.
                self.assertEqual(self.node.get_parameter(parameter).value, 20.0)
                self.assertEqual(self.node.speed_planner.plan(points)['target_speed_kmh'], 3.5)
                PlanningNode.plan(self.node)
                self.assertEqual(getattr(self.node.speed_planner, parameter), 20.0)
                self.assertEqual(self.output('speed_mode'), expected_mode)
                self.assertEqual(self.output('recommended_speed'), 20.0)
                self.assertEqual(self.output('target_speed'), 20.0)
                for topic in ('runtime_cruise_speed', 'runtime_sharp_curve_speed'):
                    self.assertEqual(self.output(topic), 20.0)


    def test_wait_for_localization(self):
        PlanningNode.plan(self.node)
        self.node.map_matcher.match.assert_not_called()
        self.node.dijkstra_planner.plan.assert_not_called()
        self.node.global_path_pub.publish.assert_not_called()
        self.node.local_path_pub.publish.assert_not_called()
        self.node.local_path_planner.extract.assert_not_called()
        self.assertEqual(self.output('state'), 'WAIT_FOR_LOCALIZATION')
        self.assertEqual(self.output('map_match_status'), 'WAIT_FOR_LOCALIZATION')
        self.assertEqual(self.output('current_link'), '')
        self.assertTrue(math.isnan(self.output('map_match_distance')))
        self.assertTrue(math.isnan(self.output('map_match_heading_diff')))
        self.assert_stopped()

        self.assert_invalid_speed_preview()
        self.node.speed_planner.plan.assert_not_called()


    def test_callback_stores_only_latest_pose_with_enu_yaw(self):
        for degrees in [0.0, 90.0, -90.0, 179.0, -179.0]:
            with self.subTest(degrees=degrees):
                msg = Odometry()
                msg.pose.pose.position.x = 12.0
                msg.pose.pose.position.y = -3.0
                yaw = math.radians(degrees)
                msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
                msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
                PlanningNode.localization_callback(self.node, msg)
                self.assertEqual(self.node.latest_pose[:2], (12.0, -3.0))
                self.assertAlmostEqual(self.node.latest_pose[2], yaw)
        self.node.map_matcher.match.assert_not_called()
        self.node.dijkstra_planner.plan.assert_not_called()
        self.node.global_path_pub.publish.assert_not_called()
        self.node.target_speed_pub.publish.assert_not_called()


    def test_quaternion_with_roll_and_pitch(self):
        # Standard ROS quaternion (x, y, z, w) for roll=30, pitch=-20, yaw=70 deg.
        msg = Odometry()
        q = msg.pose.pose.orientation
        q.x = 0.30499790703769875
        q.y = 0.00879977431167487
        q.z = 0.5824308212572792
        q.w = 0.7534408929201135
        PlanningNode.localization_callback(self.node, msg)
        self.assertAlmostEqual(math.degrees(self.node.latest_pose[2]), 70.0)


    def test_match_success_publishes_actual_diagnostics_and_degrees(self):
        self.node.latest_pose = (12.0, -3.0, math.pi / 2.0)
        self.node.map_matcher.match.return_value = {
            'link_id': 'link_42', 'distance': 1.25, 'heading_diff': 12.5,
        }
        PlanningNode.plan(self.node)
        self.node.map_matcher.match.assert_called_once_with(12.0, -3.0, 90.0)
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')
        self.assertEqual(self.output('map_match_status'), 'MATCHED')
        self.assertEqual(self.output('current_link'), 'link_42')
        self.assertEqual(self.output('map_match_distance'), 1.25)
        self.assertEqual(self.output('map_match_heading_diff'), 12.5)
        self.node.dijkstra_planner.plan.assert_called_once_with('link_42', 'goal_default')
        self.node.global_path_pub.publish.assert_called_once()
        self.assert_path(self.route['points'])
        self.assert_stopped()


    def test_match_loss_clears_link_and_diagnostics_after_success(self):
        self.node.latest_pose = (12.0, -3.0, 0.0)
        self.node.map_matcher.match.return_value = {
            'link_id': 'link_42', 'distance': 1.25, 'heading_diff': 12.5,
        }
        PlanningNode.plan(self.node)
        self.node.map_matcher.match.return_value = None
        PlanningNode.plan(self.node)
        self.assertEqual(self.output('state'), 'MAP_MATCH_LOST')
        self.assertEqual(self.output('map_match_status'), 'NO_MATCH')
        self.assertEqual(self.output('current_link'), '')
        self.assertTrue(math.isnan(self.output('map_match_distance')))
        self.assertTrue(math.isnan(self.output('map_match_heading_diff')))
        self.node.dijkstra_planner.plan.assert_called_once()
        self.node.global_path_pub.publish.assert_called_once()
        self.assert_stopped()
        self.assert_invalid_speed_preview()


    def test_initial_match_failure_does_not_plan_or_publish_path(self):
        self.node.latest_pose = (12.0, -3.0, 0.0)
        self.node.map_matcher.match.return_value = None
        PlanningNode.plan(self.node)
        self.node.dijkstra_planner.plan.assert_not_called()
        self.node.global_path_pub.publish.assert_not_called()
        self.node.local_path_pub.publish.assert_not_called()
        self.node.local_path_planner.extract.assert_not_called()
        self.assertEqual(self.output('state'), 'MAP_MATCH_LOST')
        self.assertEqual(self.output('map_match_status'), 'NO_MATCH')
        self.assert_stopped()
        self.assert_invalid_speed_preview()
        self.node.speed_planner.plan.assert_not_called()


    def test_dijkstra_failure_preserves_matching_diagnostics_and_stops(self):
        self.node.latest_pose = (12.0, -3.0, 0.0)
        self.node.dijkstra_planner.plan.return_value = None
        PlanningNode.plan(self.node)
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_NOT_FOUND')
        self.assertEqual(self.output('map_match_status'), 'MATCHED')
        self.assertEqual(self.output('current_link'), 'link_42')
        self.assertEqual(self.output('map_match_distance'), 1.25)
        self.assertEqual(self.output('map_match_heading_diff'), 12.5)
        self.node.global_path_pub.publish.assert_not_called()
        self.node.local_path_pub.publish.assert_not_called()
        self.node.local_path_planner.extract.assert_not_called()
        self.assert_stopped()
        self.assert_invalid_speed_preview()
        self.node.speed_planner.plan.assert_not_called()


    def test_same_link_and_goal_reuse_route_while_publishing_each_tick(self):
        for x in (12.0, 13.0, 14.0):
            self.node.latest_pose = (x, -3.0, 0.0)
            PlanningNode.plan(self.node)
            self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')
            self.assert_path(self.route['points'])
            self.assert_stopped()
        self.node.dijkstra_planner.plan.assert_called_once_with('link_42', 'goal_default')
        self.assertEqual(self.node.map_matcher.match.call_count, 3)
        self.assertEqual(self.node.global_path_pub.publish.call_count, 3)


    def test_same_link_and_goal_cache_failed_search(self):
        self.node.latest_pose = (12.0, -3.0, 0.0)
        self.node.dijkstra_planner.plan.return_value = None
        for _ in range(3):
            PlanningNode.plan(self.node)
            self.assertEqual(self.output('state'), 'GLOBAL_PATH_NOT_FOUND')
            self.assert_stopped()
        self.node.dijkstra_planner.plan.assert_called_once()
        self.node.global_path_pub.publish.assert_not_called()
        self.node.local_path_pub.publish.assert_not_called()


    def assert_local_subdivision(self, vertices, length, frame_id='map', stamp=None):
        path = self.node.local_path_pub.publish.call_args.args[0]
        self.assertEqual(path.header.frame_id, frame_id)
        self.assertEqual(path.header.stamp, stamp or self.stamp)
        points = [[p.pose.position.x, p.pose.position.y, p.pose.position.z]
                  for p in path.poses]
        for actual, expected in zip(points[0], vertices[0]):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip(points[-1], vertices[-1]):
            self.assertAlmostEqual(actual, expected)
        for vertex in vertices[1:-1]:
            self.assertIn(vertex, points)
        distances = [math.dist(a[:2], b[:2]) for a, b in zip(points, points[1:])]
        self.assertTrue(all(0 < distance <= 2.0 + 1e-9 for distance in distances))
        self.assertAlmostEqual(sum(distances), length)
        for pose in path.poses:
            self.assertEqual(pose.header, path.header)


    def test_pose_changes_refresh_local_path_without_replanning_global_route(self):
        points = [[x, 0, x / 10.0] for x in range(0, 61, 5)]
        self.node.dijkstra_planner.plan.return_value = {'points': points}
        for x, expected in ((10.0, points[2:7]), (20.0, points[4:9]), (50.0, points[10:])):
            self.node.latest_pose = (x, 0.0, 0.0)
            PlanningNode.plan(self.node)
            self.assert_path(points)
            self.assert_local_subdivision(expected, expected[-1][0] - expected[0][0])
            self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')
            self.assert_stopped()
        self.node.dijkstra_planner.plan.assert_called_once_with('link_42', 'goal_default')
        self.assertEqual(self.node.local_path_planner.extract.call_args_list, [
            call(self.node._prepared_route[1], x, 0.0, horizon_m=20.0, previous_index=previous,
                 search_back=3, search_forward=10, resample_spacing_m=2.0,
                 previous_arc_m=arc)
            for x, previous, arc in ((10.0, None, None), (20.0, 2, 10.0), (50.0, 4, 20.0))
        ])
        self.assertEqual(self.node.local_path_pub.publish.call_count, 3)


    def test_local_horizon_change_applies_without_global_replanning(self):
        points = [[x, 0, 1] for x in range(0, 51, 5)]
        self.node.dijkstra_planner.plan.return_value = {'points': points}
        self.node.latest_pose = (10.0, 0.0, 0.0)
        PlanningNode.plan(self.node)
        self.assert_local_subdivision(points[2:7], 20.0)
        self.parameters['local_path_length_m'] = 8.0
        PlanningNode.plan(self.node)
        self.assert_local_subdivision([points[2], points[3], [18, 0, 1]], 8.0)
        self.node.dijkstra_planner.plan.assert_called_once()
        self.assert_stopped()


    def test_invalid_local_horizon_suppresses_local_publish_and_keeps_zero_commands(self):
        self.node.latest_pose = (12.0, -3.0, 0.0)
        self.parameters['local_path_length_m'] = 0.0
        PlanningNode.plan(self.node)
        self.node.global_path_pub.publish.assert_called_once()
        self.node.local_path_pub.publish.assert_not_called()
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')
        self.assert_stopped()
        self.assert_invalid_speed_preview()
        self.node.speed_planner.plan.assert_not_called()


    def test_straight_local_path_previews_cruise_but_target_speed_stays_zero(self):
        points = [[x, 0, x / 10.0] for x in range(31)]
        self.set_speed_route(points)
        PlanningNode.plan(self.node)
        self.assert_speed_preview(1.0, 'NORMAL', 0.0)
        self.assert_path(points)
        self.assert_path(points[:21], topic='local_path')
        self.node.speed_planner.plan.assert_called_once_with(points[:21], previous_speed_mode=None)
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')


    def test_gentle_local_curve_previews_curve_speed_but_stays_stopped(self):
        points = [[20 * math.sin(i * 0.1), 20 * (1 - math.cos(i * 0.1)), i]
                  for i in range(6)]
        self.set_speed_route(points)
        PlanningNode.plan(self.node)
        self.assert_speed_preview(1.0, 'NORMAL', 0.05)
        self.assert_path(points)
        self.assert_path(points, topic='local_path')


    def test_sharp_local_curve_previews_sharp_speed_but_stays_stopped(self):
        points = [[5 * math.sin(i * 0.1), 5 * (1 - math.cos(i * 0.1)), i]
                  for i in range(6)]
        self.set_speed_route(points)
        PlanningNode.plan(self.node)
        self.assert_speed_preview(0.5, 'SHARP_CURVE', 0.2)
        self.assert_path(points)
        self.assert_path(points, topic='local_path')


    def test_speed_planner_failure_clears_previous_recommendation_without_changing_paths(self):
        points = [[x, 0, 0] for x in range(21)]
        self.set_speed_route(points)
        PlanningNode.plan(self.node)
        self.assert_speed_preview(1.0, 'NORMAL', 0.0)
        self.node.speed_planner.plan.return_value = None
        PlanningNode.plan(self.node)
        self.assert_invalid_speed_preview()
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')
        self.assert_path(points)
        self.assert_path(points, topic='local_path')
        self.assertEqual(self.node.global_path_pub.publish.call_count, 2)
        self.assertEqual(self.node.local_path_pub.publish.call_count, 2)
        self.node.dijkstra_planner.plan.assert_called_once()


    def test_too_short_local_path_produces_invalid_speed_preview(self):
        self.set_speed_route([[0, 0, 1], [0.1, 0, 2]])
        PlanningNode.plan(self.node)
        self.assert_invalid_speed_preview()
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')
        self.node.global_path_pub.publish.assert_called_once()
        self.node.local_path_pub.publish.assert_called_once()
        self.node.speed_planner.plan.assert_called_once()


    def test_two_original_points_with_sufficient_length_have_valid_speed_preview(self):
        self.set_speed_route([[0, 0, 1], [5, 0, 2]])
        PlanningNode.plan(self.node)
        self.assert_speed_preview(1.0, 'NORMAL', 0.0)
        self.assert_local_subdivision([[0, 0, 1], [5, 0, 2]], 5.0)


    def test_sparse_segment_at_global_index_527_keeps_driving_ready(self):
        points = [[i * 0.5, 0, 0] for i in range(528)] + [[300, 0, 0], [350, 0, 0]]
        self.set_speed_route(points)
        self.node.latest_pose = (263.5, 0, 0)
        self.node.speed_planner = speed_spy(cruise_speed_kmh=50.0)
        self.parameters.update(enable_drive=True, max_drive_speed_kmh=50.0,
                               cruise_speed_kmh=50.0, curve_speed_kmh=25.0,
                               sharp_curve_speed_kmh=3.5)
        PlanningNode.plan(self.node)
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')
        self.assertEqual(self.output('fsm_state'), PlanningFSM.NORMAL_DRIVE)
        self.assertEqual(self.output('local_path_index'), 527)
        self.assertEqual(self.node._progress_index, 527)
        self.assert_drive('ACTIVE', 50.0)
        self.assertEqual(self.output('recommended_speed'), 50.0)
        self.assertEqual(self.output('speed_mode'), 'NORMAL')
        self.assertAlmostEqual(self.output('speed_curvature'), 0.0)
        self.assert_path(points)
        self.assert_local_subdivision([[263.5, 0, 0], [283.5, 0, 0]], 20.0)
        self.assertEqual(len(self.node.local_path_pub.publish.call_args.args[0].poses), 11)


    def test_invalid_resample_spacing_suppresses_local_path_and_stops(self):
        self.set_speed_route([[0, 0, 0], [30, 0, 0]])
        self.parameters['local_path_resample_spacing_m'] = 0.0
        PlanningNode.plan(self.node)
        self.node.global_path_pub.publish.assert_called_once()
        self.node.local_path_pub.publish.assert_not_called()
        self.assert_invalid_speed_preview()
        self.assert_stopped()


    def test_resample_spacing_change_applies_without_global_replanning(self):
        self.set_speed_route([[0, 0, 0], [30, 0, 0]])
        PlanningNode.plan(self.node)
        self.assertEqual(len(self.node.local_path_pub.publish.call_args.args[0].poses), 11)
        self.parameters['local_path_resample_spacing_m'] = 0.5
        PlanningNode.plan(self.node)
        self.assertEqual(len(self.node.local_path_pub.publish.call_args.args[0].poses), 41)
        self.assertEqual(self.output('local_path_index'), 0)
        self.node.dijkstra_planner.plan.assert_called_once()


    def test_arc_progress_moves_inside_sparse_segment_without_index_change(self):
        points = [[0, 0, 0], [85, 0, 0], [120, 0, 0]]
        self.set_speed_route(points)
        for x in (5.0, 25.0, 30.0):
            self.node.latest_pose = (x, 0.0, 0.0)
            PlanningNode.plan(self.node)
            self.assertEqual(self.output('local_path_index'), 0)
            self.assertAlmostEqual(self.node._progress_arc_m, x)
            self.assertAlmostEqual(self.output('local_path_progress'), x)
            self.assertIsInstance(self.node.local_path_progress_pub.publish.call_args.args[0], Float64)
            self.assert_local_subdivision([[x, 0, 0], [x + 20, 0, 0]], 20.0)
            self.assertEqual(self.output('speed_mode'), 'NORMAL')
        self.node.dijkstra_planner.plan.assert_called_once()


    def test_arc_progress_does_not_retreat_inside_sparse_segment_on_next_cycle(self):
        self.set_speed_route([[0, 0, 0], [85, 0, 0]])
        for x in (25.0, 24.8):
            self.node.latest_pose = (x, 0.0, 0.0)
            PlanningNode.plan(self.node)
            self.assertAlmostEqual(self.node._progress_arc_m, 25.0)
            self.assert_local_subdivision([[25, 0, 0], [45, 0, 0]], 20.0)
        self.assertEqual(self.node.local_path_planner.extract.call_args.kwargs['previous_arc_m'], 25.0)


    def test_verified_return_handoff_reacquires_normal_progress_from_measured_pose(self):
        points=[[float(x),0.,0.] for x in range(81)]
        self.set_speed_route(points);self.node.latest_pose=(25.,0.,0.)
        normal=lambda reference,*args,**kwargs:dict(
            state='NORMAL',points=reference,blocked=False,reason='',active=False)
        first=True
        def handoff(reference,*args,**kwargs):
            nonlocal first
            result=normal(reference)
            if first:result['normal_progress_reacquire']=True;first=False
            return result
        self.node.avoidance_planner.plan.side_effect=handoff
        PlanningNode.plan(self.node)
        self.assertTrue(self.node._normal_progress_reacquire_pending)
        self.node.latest_pose=(23.,0.,0.)
        PlanningNode.plan(self.node)
        self.assertAlmostEqual(self.node._progress_arc_m,23.)
        self.assertFalse(self.node._normal_progress_reacquire_pending)
        call_kwargs=self.node.local_path_planner.extract.call_args.kwargs
        self.assertEqual(call_kwargs['previous_index'],22)
        self.assertAlmostEqual(call_kwargs['previous_arc_m'],22.)


    def test_verified_return_handoff_rejects_parallel_route_reacquisition(self):
        points=[[float(x),0.,0.] for x in range(81)]
        self.set_speed_route(points);self.node.latest_pose=(25.,0.,0.)
        self.node.avoidance_planner.plan.side_effect=lambda reference,*args,**kwargs:dict(
            state='NORMAL',points=reference,blocked=False,reason='',active=False,
            normal_progress_reacquire=True)
        PlanningNode.plan(self.node)
        self.node.avoidance_planner.plan.side_effect=lambda reference,*args,**kwargs:dict(
            state='NORMAL',points=reference,blocked=False,reason='',active=False)
        self.node.local_path_planner.extract.return_value={
            'points':points[22:43],'nearest_index':22,'progress_arc_m':22.,
            'nearest_distance_m':3.475,'path_length_m':20.}
        PlanningNode.plan(self.node)
        self.assertTrue(self.node._normal_progress_reacquire_pending)
        self.assertEqual(self.output('state'),'LOCAL_PATH_OUT_OF_RANGE')
        self.assert_stopped()


    def test_external_path_selection_skips_normal_lateral_acquisition_gate(self):
        points=[[float(x),0.,0.] for x in range(81)]
        self.set_speed_route(points);self.parameters['enable_drive']=True
        self.node.latest_pose=(25.,3.475,0.)
        self.node.avoidance_planner.external_path_selected=True
        self.node.local_path_planner.extract.return_value={
            'points':points[22:43],'nearest_index':22,'progress_arc_m':22.,
            'nearest_distance_m':3.475,'path_length_m':20.}

        PlanningNode.plan(self.node)

        self.assertNotEqual(self.output('state'),'LOCAL_PATH_OUT_OF_RANGE')
        self.assertGreater(self.output('target_speed'),0.)


    def test_preview_refreshes_each_pose_cycle_using_cached_global_route(self):
        points = [[x, 0, 0] for x in range(31)]
        self.set_speed_route(points)
        for x in (0.0, 1.0, 2.0):
            self.node.latest_pose = (x, 0.0, 0.0)
            PlanningNode.plan(self.node)
            self.assert_speed_preview(1.0, 'NORMAL', 0.0)
        self.node.dijkstra_planner.plan.assert_called_once()
        self.assertEqual(self.node.speed_planner.plan.call_args_list, [
            call(points[:21], previous_speed_mode=None),
            call(points[1:22], previous_speed_mode='NORMAL'),
            call(points[2:23], previous_speed_mode='NORMAL'),
        ])
        for name in ('global_path', 'local_path', 'recommended_speed', 'speed_mode',
                     'speed_curvature', 'speed_max_curvature'):
            self.assertEqual(getattr(self.node, name + '_pub').publish.call_count, 3)


    def test_match_loss_and_failed_route_clear_valid_speed_preview(self):
        points = [[x, 0, 0] for x in range(21)]
        self.set_speed_route(points)
        PlanningNode.plan(self.node)
        self.assert_speed_preview(1.0, 'NORMAL', 0.0)
        match = self.node.map_matcher.match.return_value
        self.node.map_matcher.match.return_value = None
        PlanningNode.plan(self.node)
        self.assertEqual(self.output('state'), 'MAP_MATCH_LOST')
        self.assert_invalid_speed_preview()
        self.node.global_path_pub.publish.assert_called_once()
        self.node.local_path_pub.publish.assert_called_once()
        self.node.speed_planner.plan.assert_called_once()
        self.node.map_matcher.match.return_value = match
        self.parameters['goal_node_id'] = 'unreachable'
        self.node.dijkstra_planner.plan.return_value = None
        PlanningNode.plan(self.node)
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_NOT_FOUND')
        self.assert_invalid_speed_preview()
        self.node.global_path_pub.publish.assert_called_once()
        self.node.local_path_pub.publish.assert_called_once()
        self.node.speed_planner.plan.assert_called_once()


    def test_invalid_speed_parameters_fail_closed_with_paths_still_available(self):
        self.set_speed_route([[x, 0, 0] for x in range(21)])
        self.parameters['cruise_speed_kmh'] = -1.0
        self.node.speed_planner = SpeedPlanner(cruise_speed_kmh=-1.0)
        PlanningNode.plan(self.node)
        self.assert_invalid_speed_preview()
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')
        self.node.global_path_pub.publish.assert_called_once()
        self.node.local_path_pub.publish.assert_called_once()


    def test_speed_preview_uses_identical_numeric_list_from_local_extraction(self):
        points = [[x, 0, x] for x in range(31)]
        local_points = points[5:10]
        self.set_speed_route(points)
        self.node.local_path_planner.extract.return_value = {
            'points': local_points, 'nearest_index': 5, 'progress_arc_m': 5.0,
            'nearest_distance_m':0.0,'path_length_m':4.0,
        }
        PlanningNode.plan(self.node)
        self.assertIs(self.node.speed_planner.plan.call_args.args[0], local_points)
        self.assert_speed_preview(1.0, 'NORMAL', 0.0)
        self.assert_path(local_points, topic='local_path')


    def test_representative_and_maximum_curvature_publish_distinct_diagnostics(self):
        points = [[i * 0.25, 0, 0] for i in range(31)]
        points[15][1] = 1.0
        self.set_speed_route(points)
        PlanningNode.plan(self.node)
        self.assertEqual(self.output('speed_mode'), 'NORMAL')
        self.assertEqual(self.output('recommended_speed'), 1.0)
        self.assertEqual(self.output('speed_curvature'), 0.0)
        self.assertGreater(self.output('speed_max_curvature'), 0.10)
        self.assert_stopped()


    def test_drive_activation_straight_is_active_with_one_kmh_target(self):
        self.enable_straight_drive()
        self.assert_drive('ACTIVE', 1.0)
        self.assertEqual(self.output('recommended_speed'), 1.0)
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')
        self.assertEqual(self.node._drive_session_start_ns, 123_000_000_456)


    def test_drive_activation_gentle_curve_uses_normal_target(self):
        points = [[20 * math.sin(i * 0.1), 20 * (1 - math.cos(i * 0.1)), i]
                  for i in range(6)]
        self.set_speed_route(points)
        self.parameters['enable_drive'] = True
        PlanningNode.plan(self.node)
        self.assert_drive('ACTIVE', 1.0)
        self.assertEqual(self.output('speed_mode'), 'NORMAL')


    def test_drive_activation_sharp_curve_targets_point_five_kmh(self):
        points = [[5 * math.sin(i * 0.1), 5 * (1 - math.cos(i * 0.1)), i]
                  for i in range(6)]
        self.set_speed_route(points)
        self.parameters['enable_drive'] = True
        PlanningNode.plan(self.node)
        self.assert_drive('ACTIVE', 0.5)
        self.assertEqual(self.output('speed_mode'), 'SHARP_CURVE')


    def test_retired_drive_cap_cannot_override_operator_target(self):
        self.parameters['cruise_speed_kmh'] = 3.0
        self.node.speed_planner = SpeedPlanner(cruise_speed_kmh=3.0)
        self.enable_straight_drive()
        for limit in (1.0, 0.4):
            with self.subTest(limit=limit):
                self.parameters['max_drive_speed_kmh'] = limit
                PlanningNode.plan(self.node)
                self.assert_drive('ACTIVE', 3.0)
                self.assertEqual(self.output('recommended_speed'), 3.0)
                self.assertEqual(self.output('target_speed'), 3.0)


    def test_drive_map_match_loss_is_not_ready_and_recovers_with_same_session(self):
        self.enable_straight_drive()
        start = self.node._drive_session_start_ns
        match = self.node.map_matcher.match.return_value
        self.node.map_matcher.match.return_value = None
        self.advance_time(5.0)
        PlanningNode.plan(self.node)
        self.assert_drive('NOT_READY')
        self.assertEqual(self.output('state'), 'MAP_MATCH_LOST')
        self.assert_invalid_speed_preview()
        self.node.map_matcher.match.return_value = match
        self.advance_time(1.0)
        PlanningNode.plan(self.node)
        self.assert_drive('ACTIVE', 1.0)
        self.assertEqual(self.node._drive_session_start_ns, start)
        self.node.dijkstra_planner.plan.assert_called_once()


    def test_drive_without_localization_is_not_ready(self):
        self.parameters['enable_drive'] = True
        PlanningNode.plan(self.node)
        self.assert_drive('NOT_READY')
        self.assertEqual(self.output('state'), 'WAIT_FOR_LOCALIZATION')
        self.node.speed_planner.plan.assert_not_called()


    def test_drive_without_global_route_is_not_ready(self):
        self.enable_straight_drive()
        self.parameters['goal_node_id'] = 'unreachable'
        self.node.dijkstra_planner.plan.return_value = None
        PlanningNode.plan(self.node)
        self.assert_drive('NOT_READY')
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_NOT_FOUND')


    def test_drive_local_path_failure_is_not_ready(self):
        self.enable_straight_drive()
        self.parameters['local_path_length_m'] = 0.0
        PlanningNode.plan(self.node)
        self.assert_drive('NOT_READY')
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')
        self.node.speed_planner.plan.assert_called_once()


    def test_drive_speed_planner_none_is_not_ready(self):
        self.enable_straight_drive()
        self.node.speed_planner.plan.return_value = None
        PlanningNode.plan(self.node)
        self.assert_drive('NOT_READY')
        self.assert_invalid_speed_preview()
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')


    def test_drive_invalid_recommended_speed_is_not_ready_and_never_published_as_command(self):
        self.enable_straight_drive()
        valid = SpeedPlanner().plan([[x, 0, 0] for x in range(21)])
        for speed in (math.nan, math.inf, -math.inf, -1.0, None, True, 10 ** 400):
            with self.subTest(speed=speed):
                self.node.speed_planner.plan.return_value = {**valid, 'target_speed_kmh': speed}
                PlanningNode.plan(self.node)
                self.assert_drive('NOT_READY')
                self.assert_invalid_speed_preview()


    def test_drive_is_active_before_lease_and_expired_at_fifteen_seconds(self):
        self.enable_straight_drive()
        self.advance_time(14.999)
        PlanningNode.plan(self.node)
        self.assert_drive('ACTIVE', 1.0)
        self.advance_time(0.001)
        PlanningNode.plan(self.node)
        self.assert_drive('EXPIRED')
        self.assertEqual(self.output('recommended_speed'), 1.0)
        self.assertEqual(self.output('speed_mode'), 'NORMAL')


    def test_expired_drive_stays_expired_while_true_and_after_duration_increase(self):
        self.enable_straight_drive()
        start = self.node._drive_session_start_ns
        self.advance_time(15.0)
        PlanningNode.plan(self.node)
        self.assert_drive('EXPIRED')
        self.parameters['drive_duration_sec'] = 30.0
        for seconds in (1.0, 1.0, 20.0):
            self.advance_time(seconds)
            PlanningNode.plan(self.node)
            self.assert_drive('EXPIRED')
            self.assertEqual(self.node._drive_session_start_ns, start)


    def test_false_then_true_resets_and_starts_new_drive_session(self):
        self.enable_straight_drive()
        start = self.node._drive_session_start_ns
        self.advance_time(16.0)
        PlanningNode.plan(self.node)
        self.assert_drive('EXPIRED')
        self.parameters['enable_drive'] = False
        PlanningNode.plan(self.node)
        self.assert_drive('DISABLED')
        self.assertIsNone(self.node._drive_session_start_ns)
        self.assertFalse(self.node._drive_session_expired)
        self.assertIsNone(self.node._drive_session_duration_sec)
        self.assertEqual(self.output('recommended_speed'), 1.0)
        self.parameters['enable_drive'] = True
        PlanningNode.plan(self.node)
        self.assert_drive('ACTIVE', 1.0)
        self.assertEqual(self.node._drive_session_start_ns, start + 16_000_000_000)


    def test_disabling_active_drive_stops_immediately_and_keeps_preview(self):
        self.enable_straight_drive()
        self.parameters['enable_drive'] = False
        PlanningNode.plan(self.node)
        self.assert_drive('DISABLED')
        self.assertEqual(self.output('recommended_speed'), 1.0)
        self.assertEqual(self.output('speed_mode'), 'NORMAL')


    def test_live_duration_increase_does_not_extend_session_and_decrease_expires_it(self):
        self.enable_straight_drive()
        self.advance_time(5.0)
        self.parameters['drive_duration_sec'] = 30.0
        PlanningNode.plan(self.node)
        self.assert_drive('ACTIVE', 1.0)
        self.advance_time(10.0)
        PlanningNode.plan(self.node)
        self.assert_drive('EXPIRED')
        self.parameters['enable_drive'] = False
        PlanningNode.plan(self.node)
        self.parameters['enable_drive'] = True
        self.parameters['drive_duration_sec'] = 15.0
        PlanningNode.plan(self.node)
        self.advance_time(5.0)
        self.parameters['drive_duration_sec'] = 4.0
        PlanningNode.plan(self.node)
        self.assert_drive('EXPIRED')


    def test_invalid_drive_duration_fails_closed(self):
        self.enable_straight_drive()
        for name in ('drive_duration_sec',):
            for value in (0.0, -1.0, math.nan, math.inf, -math.inf,
                          None, 'bad', True, [], 10 ** 400):
                with self.subTest(name=name, value=value):
                    self.parameters['max_drive_speed_kmh'] = 1.0
                    self.parameters['drive_duration_sec'] = 15.0
                    self.parameters[name] = value
                    PlanningNode.plan(self.node)
                    self.assert_drive('INVALID_CONFIG')
                    self.assertEqual(self.output('recommended_speed'), 1.0)
                    self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')


    def test_drive_session_starts_at_enablement_even_while_not_ready(self):
        self.parameters['enable_drive'] = True
        PlanningNode.plan(self.node)
        self.assert_drive('NOT_READY')
        start = self.node._drive_session_start_ns
        self.advance_time(16.0)
        self.set_speed_route([[x, 0, 0] for x in range(21)])
        PlanningNode.plan(self.node)
        self.assert_drive('EXPIRED')
        self.assertEqual(self.node._drive_session_start_ns, start)


    def test_invalid_config_recovery_never_restarts_lease(self):
        self.parameters['enable_drive'] = True
        self.parameters['drive_duration_sec'] = -1.0
        PlanningNode.plan(self.node)
        self.assert_drive('INVALID_CONFIG')
        self.advance_time(16.0)
        self.parameters['drive_duration_sec'] = 15.0
        self.set_speed_route([[x, 0, 0] for x in range(21)])
        PlanningNode.plan(self.node)
        self.assert_drive('EXPIRED')


    def test_clock_rewind_expires_drive_until_false_then_true(self):
        self.enable_straight_drive()
        self.advance_time(5.0)
        PlanningNode.plan(self.node)
        self.assert_drive('ACTIVE', 1.0)
        # Rewind remains after the original start, but must still stop the lease.
        self.advance_time(-1.0)
        PlanningNode.plan(self.node)
        self.assert_drive('EXPIRED')
        self.advance_time(2.0)
        PlanningNode.plan(self.node)
        self.assert_drive('EXPIRED')


    def test_drive_session_start_at_ros_time_zero_is_valid(self):
        now = self.node.get_clock.return_value.now.return_value
        now.nanoseconds = 0
        now.to_msg.return_value = Time(nanoseconds=0).to_msg()
        self.enable_straight_drive()
        self.assert_drive('ACTIVE', 1.0)
        self.assertEqual(self.node._drive_session_start_ns, 0)
        self.advance_time(15.0)
        PlanningNode.plan(self.node)
        self.assert_drive('EXPIRED')


    def test_valid_zero_recommendation_does_not_invent_positive_speed(self):
        self.parameters['cruise_speed_kmh'] = 0.0
        self.node.speed_planner = SpeedPlanner(cruise_speed_kmh=0.0)
        self.enable_straight_drive()
        self.assert_drive('ACTIVE', 0.0)
        self.assertEqual(self.output('recommended_speed'), 0.0)


    def test_link_change_retains_fixed_route_and_progress(self):
        self.node.latest_pose = (12.0, -3.0, 0.0)
        PlanningNode.plan(self.node)
        self.node.map_matcher.match.return_value['link_id'] = 'link_43'
        next_points = [[3.5, 4.5, 5.5], [6, 7, 8]]
        self.node.dijkstra_planner.plan.return_value = {'points': next_points}
        PlanningNode.plan(self.node)
        self.assertEqual(self.node.dijkstra_planner.plan.call_args_list, [
            call('link_42', 'goal_default'),
        ])
        self.assert_path(self.route['points'])
        self.assertEqual(self.node._progress_index, 1)
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')
        self.assert_stopped()


    def test_goal_parameter_change_replans_on_next_tick(self):
        self.node.latest_pose = (12.0, -3.0, 0.0)
        PlanningNode.plan(self.node)
        self.parameters['goal_node_id'] = 'goal_updated'
        next_points = [[0, 1, 2], [9, 10, 11]]
        self.node.dijkstra_planner.plan.return_value = {'points': next_points}
        PlanningNode.plan(self.node)
        self.assertEqual(self.node.dijkstra_planner.plan.call_args_list, [
            call('link_42', 'goal_default'), call('link_42', 'goal_updated'),
        ])
        self.assert_path(next_points)
        self.assert_stopped()


    def test_failed_replan_stops_publishing_previous_successful_route(self):
        self.node.latest_pose = (12.0, -3.0, 0.0)
        PlanningNode.plan(self.node)
        self.node.global_path_pub.publish.reset_mock()
        self.node.local_path_pub.publish.reset_mock()
        self.parameters['goal_node_id'] = 'unreachable'
        self.node.dijkstra_planner.plan.return_value = None
        for _ in range(3):
            PlanningNode.plan(self.node)
            self.assertEqual(self.output('state'), 'GLOBAL_PATH_NOT_FOUND')
            self.assert_stopped()
        self.assertEqual(self.node.dijkstra_planner.plan.call_count, 2)
        self.node.global_path_pub.publish.assert_not_called()
        self.node.local_path_pub.publish.assert_not_called()

        self.parameters['goal_node_id'] = 'goal_default'
        self.node.dijkstra_planner.plan.return_value = self.route
        PlanningNode.plan(self.node)
        self.assertEqual(self.node.dijkstra_planner.plan.call_count, 3)
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')
        self.assert_path(self.route['points'])
        self.assert_stopped()


    def test_match_recovery_reuses_cache_only_after_matching_succeeds(self):
        self.node.latest_pose = (12.0, -3.0, 0.0)
        match = self.node.map_matcher.match.return_value
        PlanningNode.plan(self.node)
        self.node.map_matcher.match.return_value = None
        for _ in range(3):
            PlanningNode.plan(self.node)
            self.assertEqual(self.output('state'), 'MAP_MATCH_LOST')
            self.assert_stopped()
        self.node.global_path_pub.publish.assert_called_once()
        self.node.local_path_pub.publish.assert_called_once()
        self.node.local_path_planner.extract.assert_called_once()
        self.node.map_matcher.match.return_value = match
        PlanningNode.plan(self.node)
        self.node.dijkstra_planner.plan.assert_called_once()
        self.assertEqual(self.node.global_path_pub.publish.call_count, 2)
        self.assertEqual(self.node.local_path_pub.publish.call_count, 2)
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')
        self.assert_stopped()


    def test_goal_change_during_match_loss_is_used_on_recovery(self):
        self.node.latest_pose = (12.0, -3.0, 0.0)
        match = self.node.map_matcher.match.return_value
        PlanningNode.plan(self.node)
        self.node.map_matcher.match.return_value = None
        self.parameters['goal_node_id'] = 'goal_updated'
        PlanningNode.plan(self.node)
        self.node.dijkstra_planner.plan.assert_called_once()
        self.node.global_path_pub.publish.assert_called_once()
        self.node.map_matcher.match.return_value = match
        PlanningNode.plan(self.node)
        self.assertEqual(self.node.dijkstra_planner.plan.call_args_list, [
            call('link_42', 'goal_default'), call('link_42', 'goal_updated'),
        ])
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')
        self.assert_stopped()


    def test_path_frame_and_timestamp_refresh_without_replanning(self):
        self.node.latest_pose = (12.0, -3.0, 0.0)
        PlanningNode.plan(self.node)
        previous_path = self.node.global_path_pub.publish.call_args.args[0]
        self.parameters['global_path_frame_id'] = 'mgeo_map'
        next_stamp = Time(seconds=124).to_msg()
        self.node.get_clock.return_value.now.return_value.to_msg.return_value = next_stamp
        PlanningNode.plan(self.node)
        self.assert_path(self.route['points'], frame_id='mgeo_map', stamp=next_stamp)
        self.assert_local_subdivision([[4, 5, 6], self.route['points'][2]],
                                      math.hypot(2, 2),
                                      frame_id='mgeo_map', stamp=next_stamp)
        self.assertEqual(previous_path.header.frame_id, 'map')
        self.assertEqual(previous_path.header.stamp, self.stamp)
        self.node.dijkstra_planner.plan.assert_called_once()
        self.assert_stopped()

    def test_s4_global_path_callback_publishes_only_current_cached_route(self):
        message = Path()
        self.node._route_key = ('link_42', 'goal_default')
        self.node._route_result = self.route
        key = (self.node._route_key, id(self.node._route_result), 'map')
        self.node._global_path_cache = (key, message)
        PlanningNode.publish_s4_global_path(self.node)
        self.node.global_path_pub.publish.assert_called_once_with(message)
        self.assertEqual(message.header.stamp, self.stamp)
        self.assertEqual(self.node._global_path_published_ns,
            self.node.get_clock.return_value.now.return_value.nanoseconds)
        PlanningNode.publish_s4_global_path(self.node)
        self.node.global_path_pub.publish.assert_called_once_with(message)

        self.node.global_path_pub.publish.reset_mock()
        self.parameters['enable_drive'] = True
        self.node.get_clock.return_value.now.return_value.nanoseconds += 2_000_000_000
        PlanningNode.publish_s4_global_path(self.node)
        self.node.global_path_pub.publish.assert_not_called()

        self.parameters['enable_drive'] = False
        PlanningNode.publish_s4_global_path(self.node)
        self.node.global_path_pub.publish.assert_not_called()

        self.node.global_path_pub.publish.reset_mock()
        self.node._route_result = dict(self.node._route_result)
        PlanningNode.publish_s4_global_path(self.node)
        self.node.global_path_pub.publish.assert_not_called()

    def test_s4_global_path_callback_publishes_changed_route_while_armed(self):
        self.parameters['enable_drive'] = True
        self.node._global_path_published_key = (('old', 'goal'), 1, 'map')
        self.node._global_path_published_ns = 1
        self.node._route_key = ('link_42', 'goal_default')
        self.node._route_result = self.route
        message = Path()
        key = (self.node._route_key, id(self.node._route_result), 'map')
        self.node._global_path_cache = (key, message)

        PlanningNode.publish_s4_global_path(self.node)

        self.node.global_path_pub.publish.assert_called_once_with(message)
        self.assertEqual(self.node._global_path_published_key, key)


    def test_real_matcher_and_planner_publish_synthetic_route(self):
        with tempfile.TemporaryDirectory() as directory:
            nodes = [
                {'idx': 'A', 'point': [0, 0, 1]},
                {'idx': 'B', 'point': [10, 0, 2]},
                {'idx': 'C', 'point': [20, 0, 3]},
            ]
            links = [
                {'idx': 'AB', 'from_node_idx': 'A', 'to_node_idx': 'B',
                 'points': [[0, 0, 1], [10, 0, 2]], 'link_length': 10.0},
                {'idx': 'BC', 'from_node_idx': 'B', 'to_node_idx': 'C',
                 'points': [[10, 0, 2], [20, 0, 3]], 'link_length': 10.0},
            ]
            for filename, data in [('node_set.json', nodes), ('link_set.json', links)]:
                (FilePath(directory) / filename).write_text(json.dumps(data), encoding='utf-8')
            self.node.map_matcher = MapMatcher(directory)
            self.node.dijkstra_planner = Mock(wraps=DijkstraPlanner(directory))
            self.parameters['goal_node_id'] = 'C'
            self.node.latest_pose = (5.0, 0.0, 0.0)
            PlanningNode.plan(self.node)
            self.assertEqual(self.output('current_link'), 'AB')
            self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')
            self.assert_path([[0, 0, 1], [10, 0, 2], [20, 0, 3]])
            self.assert_stopped()

            self.node.latest_pose = (15.0, 0.0, 0.0)
            PlanningNode.plan(self.node)
            self.assertEqual(self.output('current_link'), 'BC')
            self.assert_path([[0, 0, 1], [10, 0, 2], [20, 0, 3]])
            self.assert_local_subdivision([[15, 0, 2.5], [20, 0, 3]], 5.0)
            self.assertEqual(self.node.dijkstra_planner.plan.call_args_list, [
                call('AB', 'C'),
            ])
            self.assert_stopped()


    def test_constructor_shares_map_and_creates_configured_path_publisher(self):
        # Mock ROS node infrastructure only; exercise the actual constructor.
        overrides = {
            'mgeo_dir': '/synthetic/map',
            'goal_node_id': 'custom_goal',
            'global_path_topic': '/custom/global_path',
            'local_path_topic': '/custom/local_path',
            'local_path_length_m': 12.0,
            'global_path_frame_id': 'custom_map',
            'enable_drive': False,
            'cruise_speed_kmh': 0.9,
            'curve_speed_kmh': 0.6,
            'sharp_curve_speed_kmh': 0.3,
            'speed_preview_distance_m': 5.0,
            'curve_curvature_threshold': 0.03,
            'sharp_curvature_threshold': 0.08,
            'speed_curvature_smoothing_window_m': 1.5,
            'speed_curvature_persistence_m': 2.5,
            'speed_curvature_hysteresis': 0.003,
            'recommended_speed_topic': '/custom/recommended_speed',
            'speed_mode_topic': '/custom/speed_mode',
            'speed_curvature_topic': '/custom/speed_curvature',
            'speed_max_curvature_topic': '/custom/speed_max_curvature',
            'drive_status_topic': '/custom/drive_status',
        }
        declared = {}

        def declare_parameter(name, value, *descriptor):
            declared[name] = value

        def declare_parameters(namespace, parameters):
            declared.update((item[0], item[1]) for item in parameters)

        publisher = Mock()
        timer = Mock()
        node_methods = {
            '__init__': Mock(return_value=None),
            'declare_parameter': Mock(side_effect=declare_parameter),
            'declare_parameters': Mock(side_effect=declare_parameters),
            'get_parameter': Mock(side_effect=lambda name: SimpleNamespace(
                value=overrides.get(name, declared[name]),
            )),
            'create_publisher': publisher,
            'create_subscription': Mock(),
            'create_service': Mock(),
            'create_timer': timer,
            'get_logger': Mock(),
        }
        with patch.multiple('edgenode_planning.planning_node.Node', **node_methods):
            with patch('edgenode_planning.planning_node.MapMatcher') as matcher:
                with patch('edgenode_planning.planning_node.DijkstraPlanner') as planner:
                    planner.return_value.links_by_id={}
                    planner.return_value.graph={}
                    node = PlanningNode()
                    matcher.assert_called_once()
                    self.assertEqual(matcher.call_args.kwargs['mgeo_dir'], '/synthetic/map')
                    planner.assert_called_once_with(mgeo_dir='/synthetic/map')
                    publisher.assert_any_call(Path, '/custom/global_path', 10)
                    publisher.assert_any_call(Path, '/custom/local_path', 10)
                    publisher.assert_any_call(Float32, '/custom/recommended_speed', 10)
                    publisher.assert_any_call(String, '/custom/speed_mode', 10)
                    publisher.assert_any_call(Float32, '/custom/speed_curvature', 10)
                    publisher.assert_any_call(Float32, '/custom/speed_max_curvature', 10)
                    publisher.assert_any_call(String, '/custom/drive_status', 10)
                    publisher.assert_any_call(Float64, '/planning/local_path_progress_m', 10)
                    timer.assert_called_once_with(0.05, node.plan)
                    self.assertEqual(declared['goal_node_id'], 'A119BS010245')
                    self.assertEqual(declared['route_node_ids'], [])
                    self.assertEqual(declared['local_path_search_back'], 3)
                    self.assertEqual(declared['local_path_search_forward'], 10)
                    self.assertIsNone(node._progress_index)
                    self.assertIsNone(node._progress_arc_m)
                    self.assertEqual(declared['global_path_topic'], '/planning/global_path')
                    self.assertEqual(declared['global_path_frame_id'], 'map')
                    self.assertEqual(declared['local_path_topic'], '/planning/local_path')
                    self.assertEqual(declared['local_path_length_m'], 20.0)
                    self.assertEqual(declared['local_path_resample_spacing_m'], 2.0)
                    self.assertIsInstance(node.avoidance_planner,StaticObstaclePlanner)
                    self.assertEqual(declared['avoidance_hold_duration_s'],3.)
                    self.assertIsInstance(node.local_path_planner, LocalPathPlanner)
                    self.assertIsInstance(node.speed_planner, SpeedPlanner)
                    self.assertFalse(declared['enable_drive'])
                    self.assertNotIn('max_drive_speed_kmh', declared)
                    self.assertEqual(declared['drive_duration_sec'], 15.0)
                    self.assertEqual(declared['drive_status_topic'], '/planning/drive_status')
                    self.assertFalse(node._drive_was_enabled)
                    self.assertIsNone(node._drive_session_start_ns)
                    self.assertFalse(node._drive_session_expired)
                    self.assertIsNone(node._drive_session_duration_sec)
                    self.assertIsNone(node._drive_last_time_ns)
                    self.assertEqual(declared['cruise_speed_kmh'], 60.0)
                    self.assertNotIn('curve_speed_kmh', declared)
                    self.assertEqual(declared['sharp_curve_speed_kmh'], 30.0)
                    self.assertEqual(declared['speed_preview_distance_m'], 10.0)
                    self.assertEqual(declared['curve_curvature_threshold'], 0.04)
                    self.assertEqual(declared['sharp_curvature_threshold'], 0.10)
                    self.assertEqual(declared['speed_curvature_smoothing_window_m'], 2.0)
                    self.assertEqual(declared['speed_curvature_persistence_m'], 2.0)
                    self.assertEqual(declared['speed_curvature_hysteresis'], 0.005)
                    self.assertEqual(node.speed_planner.curvature_smoothing_window_m, 1.5)
                    self.assertEqual(node.speed_planner.curvature_persistence_m, 2.5)
                    self.assertEqual(node.speed_planner.curvature_hysteresis, 0.003)
                    self.assertIsNone(node._previous_speed_mode)
                    for name in ('recommended_speed', 'speed_mode', 'speed_curvature', 'speed_max_curvature'):
                        self.assertEqual(declared[name + '_topic'], '/planning/' + name)
                    for name in ('cruise_speed_kmh', 'sharp_curve_speed_kmh',
                                 'curve_curvature_threshold', 'sharp_curvature_threshold'):
                        self.assertEqual(getattr(node.speed_planner, name), overrides[name])
                    self.assertEqual(node.speed_planner.preview_distance_m, 5.0)
                    self.assertIsNone(node._route_key)
                    self.assertIsNone(node._route_result)


    def use_waypoint_map(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        nodes = [{'idx': name} for name in ('A', 'B', 'C', 'D', 'E')]
        links = []
        for link_id, start, end, first, last in (
                ('AB', 'A', 'B', 0, 10), ('BC', 'B', 'C', 10, 20),
                ('CD', 'C', 'D', 20, 30)):
            links.append({
                'idx': link_id, 'from_node_idx': start, 'to_node_idx': end,
                'points': [[x, 0, 0] for x in range(first, last + 1)],
                'link_length': 10.0,
            })
        for filename, data in [('node_set.json', nodes), ('link_set.json', links)]:
            (FilePath(directory.name) / filename).write_text(json.dumps(data), encoding='utf-8')
        self.node.dijkstra_planner = Mock(wraps=DijkstraPlanner(directory.name))
        self.node.map_matcher.match.return_value['link_id'] = 'AB'
        self.parameters['route_node_ids'] = ['C', 'D']
        self.node.latest_pose = (2.0, 0.0, 0.0)


    def test_waypoint_route_ignores_link_fluctuations_and_legacy_goal_changes(self):
        self.use_waypoint_map()
        PlanningNode.plan(self.node)
        route = self.node._route_result
        self.assertEqual(route['link_ids'], ['AB', 'BC', 'CD'])
        for link in ('BC', 'CD', 'AB'):
            self.node.map_matcher.match.return_value['link_id'] = link
            self.parameters['goal_node_id'] = 'ignored_' + link
            PlanningNode.plan(self.node)
            self.assertIs(self.node._route_result, route)
            self.assert_path(route['points'])
        self.node.dijkstra_planner.plan_route.assert_called_once_with('AB', ['C', 'D'])
        self.node.dijkstra_planner.plan.assert_not_called()


    def test_waypoint_change_rebuilds_once_and_resets_progress(self):
        self.use_waypoint_map()
        self.node.latest_pose = (25.0, 0.0, 0.0)
        PlanningNode.plan(self.node)
        self.assertEqual(self.node._progress_index, 25)
        # In-place list mutation must be detected too. The new route is shorter.
        self.parameters['route_node_ids'][:] = ['C']
        self.node.latest_pose = (5.0, 0.0, 0.0)
        PlanningNode.plan(self.node)
        self.assertEqual(self.node._progress_index, 5)
        self.assertEqual(self.output('local_path_index'), 5)
        self.assertEqual(self.node._route_result['goal_node_id'], 'C')
        self.assertIsNone(self.node.local_path_planner.extract.call_args.kwargs['previous_index'])
        self.assertIsNone(self.node.local_path_planner.extract.call_args.kwargs['previous_arc_m'])
        self.assertAlmostEqual(self.node._progress_arc_m, 5.0)
        PlanningNode.plan(self.node)
        self.assertEqual(self.node.dijkstra_planner.plan_route.call_count, 2)


    def test_goal_change_resets_progress_and_can_initialize_in_middle(self):
        self.set_speed_route([[x, 0, 0] for x in range(100)])
        self.node.latest_pose = (70.0, 0.0, 0.0)
        PlanningNode.plan(self.node)
        self.assertEqual(self.node._progress_index, 70)
        self.parameters['goal_node_id'] = 'new_goal'
        self.set_speed_route([[x, 0, 0] for x in range(31)])
        self.node.latest_pose = (12.0, 0.0, 0.0)
        PlanningNode.plan(self.node)
        self.assertEqual(self.node._progress_index, 12)
        self.assertAlmostEqual(self.node._progress_arc_m, 12.0)
        self.assertIsNone(self.node.local_path_planner.extract.call_args.kwargs['previous_arc_m'])


    def test_progress_survives_match_loss_and_noise_without_full_reacquisition(self):
        self.set_speed_route([[x, 0, 0] for x in range(100)])
        self.node.latest_pose = (20.0, 0.0, 0.0)
        PlanningNode.plan(self.node)
        match = self.node.map_matcher.match.return_value
        self.node.map_matcher.match.return_value = None
        PlanningNode.plan(self.node)
        self.assertEqual(self.node._progress_index, 20)
        self.assertEqual(self.output('local_path_index'), -1)
        self.assertAlmostEqual(self.node._progress_arc_m, 20.0)
        self.assertTrue(math.isnan(self.output('local_path_progress')))
        self.node.map_matcher.match.return_value = match
        self.node.latest_pose = (19.2, 0.0, 0.0)
        PlanningNode.plan(self.node)
        self.assertEqual(self.node._progress_index, 20)
        self.node.latest_pose = (90.0, 0.0, 0.0)
        PlanningNode.plan(self.node)
        self.assertEqual(self.node._progress_index, 30)
        self.node.dijkstra_planner.plan.assert_called_once()


    def test_route_change_during_match_loss_discards_old_route_and_progress(self):
        self.use_waypoint_map()
        PlanningNode.plan(self.node)
        match = self.node.map_matcher.match.return_value
        self.node.map_matcher.match.return_value = None
        self.parameters['route_node_ids'] = ['C']
        PlanningNode.plan(self.node)
        self.assertIsNone(self.node._route_result)
        self.assertIsNone(self.node._progress_index)
        self.assertIsNone(self.node._progress_arc_m)
        self.node.map_matcher.match.return_value = match
        PlanningNode.plan(self.node)
        self.assertEqual(self.node.dijkstra_planner.plan_route.call_count, 2)
        self.assertEqual(self.node._route_result['goal_node_id'], 'C')


    def test_empty_waypoints_switch_back_to_legacy_goal_and_reset_progress(self):
        self.use_waypoint_map()
        PlanningNode.plan(self.node)
        self.parameters['route_node_ids'] = []
        self.parameters['goal_node_id'] = 'C'
        PlanningNode.plan(self.node)
        self.node.dijkstra_planner.plan.assert_called_once_with('AB', 'C')
        self.assertEqual(self.node._route_result['goal_node_id'], 'C')
        self.assertIsNone(self.node.local_path_planner.extract.call_args.kwargs['previous_index'])


    def test_yaml_empty_array_not_set_uses_legacy_goal(self):
        # Humble's YAML parser represents route_node_ids: [] as NOT_SET/None.
        self.parameters['route_node_ids'] = None
        self.node.latest_pose = (12.0, -3.0, 0.0)
        PlanningNode.plan(self.node)
        self.node.dijkstra_planner.plan.assert_called_once_with('link_42', 'goal_default')
        self.node.dijkstra_planner.plan_route.assert_not_called()
        self.assertEqual(self.output('state'), 'GLOBAL_PATH_READY')


    def test_invalid_or_unreachable_waypoint_stops_and_caches_failure(self):
        self.use_waypoint_map()
        self.parameters['enable_drive'] = True
        PlanningNode.plan(self.node)
        self.assert_drive('ACTIVE', 1.0)
        for waypoints in (['C', 'missing'], ['C', 'E'], ['C', 'B'], 'C', [1]):
            with self.subTest(waypoints=waypoints):
                self.parameters['route_node_ids'] = waypoints
                self.node.global_path_pub.publish.reset_mock()
                self.node.local_path_pub.publish.reset_mock()
                count = self.node.dijkstra_planner.plan_route.call_count
                for link in ('AB', 'BC', 'CD'):
                    self.node.map_matcher.match.return_value['link_id'] = link
                    PlanningNode.plan(self.node)
                    self.assertEqual(self.output('state'), 'GLOBAL_PATH_NOT_FOUND')
                    self.assert_drive('NOT_READY')
                    self.assertEqual(self.output('local_path_index'), -1)
                self.assertEqual(self.node.dijkstra_planner.plan_route.call_count, count + 1)
                self.node.global_path_pub.publish.assert_not_called()
                self.node.local_path_pub.publish.assert_not_called()


    def test_path_end_holds_last_index_and_stops_when_geometry_is_too_short(self):
        self.use_waypoint_map()
        self.parameters['enable_drive'] = True
        self.node.latest_pose = (30.0, 0.0, 0.0)
        for x in (30.0, 29.0, 31.0):
            self.node.latest_pose = (x, 0.0, 0.0)
            PlanningNode.plan(self.node)
            self.assertEqual(self.node._progress_index, 30)
            self.assert_path([[30, 0, 0]], topic='local_path')
            self.assert_drive('NOT_READY')


    def set_local_curvature(self, curvature):
        radius = 1.0 / curvature
        points = [[radius * math.sin(curvature * i * 0.5),
                   radius * (1.0 - math.cos(curvature * i * 0.5)), 0]
                  for i in range(26)]
        self.node.latest_pose = (0.0, 0.0, 0.0)
        self.node.local_path_planner.extract.return_value = {
            'points': points, 'nearest_index': 0, 'progress_arc_m': 0.0,
            'nearest_distance_m':0.0,'path_length_m':12.5,
        }


    def test_speed_mode_hysteresis_is_carried_between_planning_cycles(self):
        self.node.speed_planner = speed_spy(
            cruise_speed_kmh=10.0, curve_speed_kmh=5.0, sharp_curve_speed_kmh=3.5)
        self.parameters['enable_drive'] = True
        self.parameters.update(max_drive_speed_kmh=10.0, cruise_speed_kmh=10.0,
                               curve_speed_kmh=5.0, sharp_curve_speed_kmh=3.5)
        for curvature, mode, speed in (
                (0.0995, 'NORMAL', 10.0), (0.1005, 'SHARP_CURVE', 3.5),
                (0.0995, 'SHARP_CURVE', 3.5), (0.1005, 'SHARP_CURVE', 3.5),
                (0.096, 'SHARP_CURVE', 3.5), (0.094, 'NORMAL', 10.0)):
            self.set_local_curvature(curvature)
            PlanningNode.plan(self.node)
            self.assertEqual(self.output('speed_mode'), mode)
            self.assert_drive('ACTIVE', speed)
        self.assertEqual([c.kwargs['previous_speed_mode'] for c in self.node.speed_planner.plan.call_args_list],
                         [None, 'NORMAL', 'SHARP_CURVE', 'SHARP_CURVE', 'SHARP_CURVE', 'SHARP_CURVE'])
        self.node.dijkstra_planner.plan.assert_called_once()


    def test_continuous_sharp_mode_holds_thirty_after_floor_is_reached(self):
        self.set_speed_route([[float(x),0.,0.] for x in range(31)])
        self.parameters.update(enable_drive=True,max_drive_speed_kmh=60.,
            cruise_speed_kmh=60.,sharp_curve_speed_kmh=30.)
        self.node.speed_planner.sharp_curve_speed_kmh=30.
        def result(target,mode):
            return dict(target_speed_kmh=target,speed_mode=mode,
                representative_curvature=.04,max_curvature=.04,
                constraint_speed_kmh=target,
                braking_constraint_distance_m=10.,
                constraint_reason='SHARP_CURVE')
        self.node.speed_planner.plan.side_effect=[
            result(30.,'SHARP_CURVE'),
            result(45.,'SHARP_CURVE'),
            result(17.,'SHARP_CURVE'),
            result(45.,'SHARP_CURVE'),
            result(60.,'NORMAL'),
        ]
        expected=(30.,30.,17.,30.,60.)
        for target in expected:
            PlanningNode.plan(self.node)
            self.assert_drive('ACTIVE',target)
            self.assertEqual(self.output('recommended_speed'),target)
            self.assertEqual(self.node._previous_planner_target_kmh,target)


    def test_match_loss_resets_only_speed_hysteresis_and_recovers_without_replan(self):
        self.set_local_curvature(0.041)
        PlanningNode.plan(self.node)
        self.assertEqual(self.node._previous_speed_mode, 'NORMAL')
        match = self.node.map_matcher.match.return_value
        self.node.map_matcher.match.return_value = None
        PlanningNode.plan(self.node)
        self.assertIsNone(self.node._previous_speed_mode)
        self.assert_invalid_speed_preview()
        self.node.map_matcher.match.return_value = match
        self.set_local_curvature(0.039)
        PlanningNode.plan(self.node)
        self.assertEqual(self.output('speed_mode'), 'NORMAL')
        self.node.dijkstra_planner.plan.assert_called_once()


    def test_route_change_does_not_carry_old_curve_hysteresis(self):
        self.set_local_curvature(0.041)
        PlanningNode.plan(self.node)
        self.assertEqual(self.node._previous_speed_mode, 'NORMAL')
        self.parameters['goal_node_id'] = 'new_speed_test_goal'
        self.set_local_curvature(0.039)
        PlanningNode.plan(self.node)
        self.assertEqual(self.output('speed_mode'), 'NORMAL')
        self.assertEqual(self.node.dijkstra_planner.plan.call_count, 2)


    def test_invalid_speed_geometry_resets_hysteresis_before_recovery(self):
        self.set_local_curvature(0.041)
        PlanningNode.plan(self.node)
        self.node.local_path_planner.extract.return_value = {
            'points': [[0, 0, 0]], 'nearest_index': 0, 'progress_arc_m': 0.0,
            'nearest_distance_m':0.0,'path_length_m':0.0,
        }
        PlanningNode.plan(self.node)
        self.assertIsNone(self.node._previous_speed_mode)
        self.assert_invalid_speed_preview()
        self.set_local_curvature(0.039)
        PlanningNode.plan(self.node)
        self.assertEqual(self.output('speed_mode'), 'NORMAL')

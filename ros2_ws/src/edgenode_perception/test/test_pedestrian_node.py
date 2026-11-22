"""Run with ROS_DOMAIN_ID=173; no driving nodes or command publishers."""
import json
import math
import cv2
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CompressedImage
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, Float32
from unittest.mock import Mock
from edgenode_perception.pedestrian_node import PedestrianNode


@pytest.fixture
def node():
    rclpy.init()
    instance = PedestrianNode()
    # Inspect serialized ROS message without external subscriptions.
    instance.pub = Mock()
    try:
        yield instance
    finally:
        instance.destroy_node()
        rclpy.shutdown()


def configure(node, **values):
    node.set_parameters([Parameter(k, value=v) for k, v in values.items()])


def camera(node):
    msg = CompressedImage()
    msg.header.stamp = node.get_clock().now().to_msg()
    _, data = cv2.imencode('.jpg', np.zeros((100, 100, 3), dtype=np.uint8))
    msg.data = data.tobytes()
    node.camera(msg)
    return msg


def test_defaults_have_no_actuator_publishers(node):
    assert not node.p('calibration_verified') and not node.p('lidar_frame_verified')
    assert node.model is None
    pubs = node.get_publisher_names_and_types_by_node(node.get_name(), '/')
    assert all(topic not in ['/ctrl_cmd', '/planning/local_path', '/planning/target_speed'] for topic, _ in pubs)
    node.tick()
    report = json.loads(node.pub.publish.call_args.args[0].data)
    assert report['stop_hold'] and not report['actuation_enabled']
    assert all(not value['fresh'] for value in report['freshness'].values())


def test_camera_lidar_disagreement_and_unverified_calibration(node):
    msg = camera(node)
    node.boxes = [[0., 0., 100., 100.]]
    node.camera_error = ''
    obj = [dict(center=[0., 0., 10.])]
    stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
    assert node.associate(obj, stamp) == [False]
    configure(node, calibration_verified=True,
              base_to_optical_json=json.dumps(np.eye(4).tolist()),
              intrinsic_json=json.dumps([[100., 0., 50.], [0., 100., 50.], [0., 0., 1.]]))
    assert node.associate(obj, stamp) == [True]
    assert node.associate(obj, stamp+1.) == [False]
    assert node.associate(obj*2, stamp) == [False, False]
    node.boxes = []
    assert node.associate(obj, stamp) == [False]


def test_decode_failure_is_sensor_failure(node):
    msg = CompressedImage()
    msg.data = b'bad jpeg'
    node.camera(msg)
    assert 'camera' not in node.received
    assert node.camera_error


def test_cloud_and_ego_transform_and_source_staleness(node):
    configure(node, lidar_frame_verified=True)
    odom = Odometry()
    odom.header.stamp = node.get_clock().now().to_msg()
    odom.header.frame_id = 'map'
    odom.child_frame_id = 'base_link'
    odom.pose.pose.position.x = 100.
    odom.pose.pose.orientation.z = math.sin(math.pi/4)
    odom.pose.pose.orientation.w = math.cos(math.pi/4)
    node.save('odom', odom)
    points = [[8.+i*.01, 0., 0.] for i in range(10)]
    cloud = point_cloud2.create_cloud_xyz32(Header(frame_id='base_link', stamp=odom.header.stamp), points)
    node.lidar(cloud)
    assert not node.error
    assert len(node.tracks) == 1
    assert node.tracks[0].x == pytest.approx(100.)
    assert node.tracks[0].y > 8.
    cloud.header.frame_id = '/map'
    node.lidar(cloud)
    assert node.error == 'TF_LOOKUP_FAILED'
    node.tick()
    report = json.loads(node.pub.publish.call_args.args[0].data)
    assert not report['freshness']['lidar']['fresh'] and report['stop_hold']


def test_old_source_message_cannot_be_fresh(node):
    odom = Odometry()
    odom.header.frame_id = 'map'
    odom.child_frame_id = 'base_link'
    odom.header.stamp.sec = 1
    odom.pose.pose.orientation.w = 1.
    node.save('odom', odom)
    node.tick()
    result = json.loads(node.pub.publish.call_args.args[0].data)
    assert not result['freshness']['odom']['fresh']


def test_missing_odometry_is_unknown_not_a_stationary_vehicle(node):
    node.tick()
    report = json.loads(node.pub.publish.call_args.args[0].data)
    assert report['schema'] == 2
    assert report['vehicle_stopped'] is None
    assert not report['risk_valid'] and report['risk_evaluation_status'] == 'UNKNOWN'
    assert report['camera_model_connected'] is False
    assert report['confirmed_fresh_pedestrian_count'] == 0


def test_raw_lidar_rejection_is_visible_and_counts_packets(node):
    cloud = point_cloud2.create_cloud_xyz32(Header(frame_id='/map'), [[8., 0., 0.]])
    node.lidar(cloud)
    node.lidar(cloud)
    node.tick()
    report = json.loads(node.pub.publish.call_args.args[0].data)
    assert report['input_counts']['lidar'] == 2
    assert not report['freshness']['lidar']['fresh']
    assert report['fusion_status'] == 'LIDAR_REJECTED'


def test_fusion_reasons_distinguish_empty_ambiguous_and_unsynchronized(node):
    msg = camera(node)
    node.camera_error = ''
    t = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
    obj = [dict(center=[0., 0., 10.])]
    node.associate(obj, t)
    assert node.fusion_status == 'CALIBRATION_UNVERIFIED'
    configure(node, calibration_verified=True,
              base_to_optical_json=json.dumps(np.eye(4).tolist()),
              intrinsic_json=json.dumps([[100., 0., 50.], [0., 100., 50.], [0., 0., 1.]]))
    node.associate(obj, t+1.)
    assert node.fusion_status == 'CAMERA_LIDAR_UNSYNCHRONIZED'
    node.associate(obj, t)
    assert node.fusion_status == 'NO_CAMERA_PERSON'
    node.boxes = [[0., 0., 100., 100.]]
    node.associate(obj*2, t)
    assert node.fusion_status == 'UNMATCHED_OR_AMBIGUOUS'
    node.associate(obj, t)
    assert node.fusion_status == 'MATCHED'


def test_relative_velocity_and_radial_closing_speed(node):
    from edgenode_perception.pedestrian_logic import Track
    odom = Odometry()
    odom.header.stamp = node.get_clock().now().to_msg()
    odom.header.frame_id = 'map'
    odom.child_frame_id = 'base_link'
    odom.pose.pose.orientation.w = 1.
    odom.twist.twist.linear.x = 5.
    node.save('odom', odom)
    t = odom.header.stamp.sec+odom.header.stamp.nanosec*1e-9
    node.tracks = [Track(1, 10., 0., .4, t, vx=1., pedestrian=True, hits=3, uncertainty=.35)]
    node.tick()
    report = json.loads(node.pub.publish.call_args.args[0].data)
    track = report['tracks'][0]
    assert track['relative_velocity_mps'] == [-4., 0.]
    assert track['closing_speed_mps'] == 4.
    assert not track['velocity_valid']  # no fresh lidar: numbers are not validated measurements
    assert report['confirmed_fresh_pedestrian_count'] == 0


def test_latest_stamp_deltas_do_not_claim_calibration(node):
    camera(node)
    cloud = point_cloud2.create_cloud_xyz32(Header(frame_id='/map', stamp=node.inputs['camera'].header.stamp), [[8., 0., 0.]])
    node.lidar(cloud)
    node.tick()
    report = json.loads(node.pub.publish.call_args.args[0].data)
    assert report['sync']['camera_lidar']['within_tolerance']
    assert report['perception_error'] == 'TF_LOOKUP_FAILED'
    assert not report['risk_valid']


def test_missing_configured_model_still_outputs_diagnostic():
    rclpy.init(args=['--ros-args', '-p', 'camera_model_path:=/missing/pedestrian-test-weights.pt'])
    instance = PedestrianNode()
    instance.pub = Mock()
    try:
        instance.tick()
        report = json.loads(instance.pub.publish.call_args.args[0].data)
        assert report['camera_model_error'] == 'CAMERA_MODEL_FILE_MISSING'
        assert not report['camera_model_connected'] and report['stop_hold']
    finally:
        instance.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('external', [False, True])
def test_main_handles_interrupt_and_already_shutdown_context(external):
    from unittest.mock import patch
    from edgenode_perception import pedestrian_node as module
    instance = Mock()
    error = module.ExternalShutdownException() if external else KeyboardInterrupt()
    with patch.object(module.rclpy, 'init'), patch.object(module, 'PedestrianNode', return_value=instance), \
            patch.object(module.rclpy, 'spin', side_effect=error), patch.object(module.rclpy, 'try_shutdown') as shutdown:
        module.main()
    instance.destroy_node.assert_called_once()
    shutdown.assert_called_once()


def cloud_and_odom(node):
    odom = Odometry()
    odom.header.stamp = node.get_clock().now().to_msg()
    odom.header.frame_id = 'map'
    odom.child_frame_id = 'base_link'
    odom.pose.pose.orientation.w = 1.
    node.save('odom', odom)
    cloud = point_cloud2.create_cloud_xyz32(Header(frame_id='/lidar', stamp=odom.header.stamp),
                                           [[8.+i*.01, 2., -.8] for i in range(10)])
    return cloud, odom


def mounting_tf(cloud, dx=1.19):
    from geometry_msgs.msg import TransformStamped
    from tf2_msgs.msg import TFMessage
    t = TransformStamped()
    t.header.frame_id = '/base_link'
    t.child_frame_id = '/lidar'
    import copy
    t.header.stamp = copy.deepcopy(cloud.header.stamp)
    t.transform.translation.x = dx
    t.transform.translation.z = 1.11
    t.transform.rotation.w = 1.
    return TFMessage(transforms=[t])


def test_tf_transforms_real_frame_and_updates_success_freshness(node):
    cloud, _ = cloud_and_odom(node)
    node.ingest_tf(mounting_tf(cloud), False)
    node.lidar(cloud)
    node.tick()
    report = json.loads(node.pub.publish.call_args.args[0].data)
    assert report['input_counts']['lidar'] == report['valid_input_counts']['lidar'] == 1
    assert report['freshness']['lidar']['fresh']
    assert report['lidar_processing']['tf_status'] == 'EXACT_STAMP'
    assert report['lidar_processing']['tf_stamp_s'] == pytest.approx(cloud.header.stamp.sec+cloud.header.stamp.nanosec*1e-9)
    assert report['lidar_processing']['base_sample_xyz'][0] == pytest.approx([9.19, 2., .31])
    assert node.tracks and not any(t.pedestrian for t in node.tracks)
    assert not report['camera_model_connected'] and not report['actuation_enabled']


def test_delayed_tf_retry_without_counting_cloud_twice(node):
    cloud, _ = cloud_and_odom(node)
    node.lidar(cloud)
    assert node.pending_lidar is not None and node.error == 'TF_LOOKUP_FAILED'
    node.ingest_tf(mounting_tf(cloud), False)
    node.tick()
    report = json.loads(node.pub.publish.call_args.args[0].data)
    assert node.pending_lidar is None and not node.error
    assert report['valid_input_counts']['lidar'] == report['input_counts']['lidar'] == 1
    assert report['freshness']['lidar']['raw_receive_age_s'] is not None


def test_tf_extrapolation_no_latest_transform_fallback(node):
    cloud, _ = cloud_and_odom(node)
    tf = mounting_tf(cloud)
    tf.transforms[0].header.stamp.sec -= 1
    node.ingest_tf(tf, False)
    node.lidar(cloud)
    assert node.error == 'TF_EXTRAPOLATION'
    assert not node.valid_input_counts.get('lidar', 0)
    assert 'extrapolation' in node.lidar_processing['tf_error'].lower()


def test_invalid_tf_not_ingested(node):
    cloud, _ = cloud_and_odom(node)
    tf = mounting_tf(cloud)
    tf.transforms[0].transform.translation.x = float('nan')
    node.ingest_tf(tf, False)
    assert node.tf_ingest_counts == dict(accepted=0, rejected=1)
    node.lidar(cloud)
    assert node.error == 'TF_LOOKUP_FAILED'


def test_stale_or_zero_cloud_does_not_refresh_lidar(node):
    cloud, _ = cloud_and_odom(node)
    cloud.header.stamp.sec -= 2
    node.lidar(cloud)
    assert node.error == 'LIDAR_STALE_OR_FUTURE_STAMP'
    assert node.lidar_rejected_count == 1
    cloud.header.stamp.sec = 0
    cloud.header.stamp.nanosec = 0
    node.lidar(cloud)
    assert node.error == 'INVALID_LIDAR_STAMP'
    assert node.lidar_rejected_count == 2


def test_last_success_age_preserved_but_new_error_invalidates_freshness(node):
    cloud, _ = cloud_and_odom(node)
    node.ingest_tf(mounting_tf(cloud), False)
    node.lidar(cloud)
    cloud.header.frame_id = '/unknown_sensor'
    node.lidar(cloud)
    node.tick()
    report = json.loads(node.pub.publish.call_args.args[0].data)
    assert report['freshness']['lidar']['receive_age_s'] is not None
    assert not report['freshness']['lidar']['fresh']
    assert report['valid_input_counts']['lidar'] == 1
    assert report['input_counts']['lidar'] == 2
    assert report['stop_hold'] and not report['risk_valid']


def test_dynamic_tf_arrival_resolves_pending_before_next_cloud(node):
    import copy
    cloud, _ = cloud_and_odom(node)
    tf = mounting_tf(cloud)
    # Build a definitely earlier TF without aliasing or timestamp underflow.
    t = cloud.header.stamp.sec*1000000000+cloud.header.stamp.nanosec-1000000
    tf.transforms[0].header.stamp.sec, tf.transforms[0].header.stamp.nanosec = divmod(t, 1000000000)
    node.ingest_tf(tf, False)
    node.lidar(cloud)
    assert node.error == 'TF_EXTRAPOLATION'
    newer = mounting_tf(cloud)
    before = copy.deepcopy(newer)
    node.ingest_tf(newer, False)
    assert node.pending_lidar is None and not node.error
    assert node.valid_input_counts['lidar'] == 1 and node.lidar_rejected_count == 0
    assert newer == before  # normalization is local and does not mutate input TF


def test_verified_parameter_cannot_bypass_missing_tf(node):
    configure(node, lidar_frame_verified=True)
    cloud, _ = cloud_and_odom(node)
    node.lidar(cloud)
    assert node.error == 'TF_LOOKUP_FAILED'
    assert not node.valid_input_counts.get('lidar', 0)


def test_mounting_translation_is_read_from_tf_not_hardcoded(node):
    cloud, _ = cloud_and_odom(node)
    node.ingest_tf(mounting_tf(cloud, dx=-.5), False)
    node.lidar(cloud)
    assert not node.error
    assert node.lidar_processing['base_sample_xyz'][0] == pytest.approx([7.5, 2., .31])

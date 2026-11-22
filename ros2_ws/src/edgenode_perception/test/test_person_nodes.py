import concurrent.futures
import json
import math
import time
from unittest.mock import Mock, patch
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage, CameraInfo
from std_msgs.msg import String
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from edgenode_perception.person_detector_node import PersonDetectorNode
from edgenode_perception.pedestrian_fusion_node import PedestrianFusionNode
from test_person_fusion import calibration, payload


@pytest.fixture
def detector():
    rclpy.init()
    node=PersonDetectorNode();node.pub=Mock();node.debug=Mock()
    try:yield node
    finally:node.destroy_node();rclpy.shutdown()


@pytest.fixture
def fusion():
    rclpy.init()
    node=PedestrianFusionNode();node.pub=Mock()
    try:yield node
    finally:node.destroy_node();rclpy.shutdown()


def test_missing_model_has_explicit_error_and_no_command_publishers(detector):
    detector.tick()
    report=json.loads(detector.pub.publish.call_args.args[0].data)
    assert report['status']=='MODEL_UNAVAILABLE' and 'PERSON_MODEL_FILE_MISSING' in report['error']
    assert not report['actuation_enabled'] and not report['model_connected']
    pubs=detector.get_publisher_names_and_types_by_node(detector.get_name(),'/')
    assert all(t not in ('/ctrl_cmd','/planning/local_path','/planning/target_speed') for t,_ in pubs)


def test_inference_hang_does_not_block_heartbeat(detector):
    detector.model=Mock()
    detector.future=concurrent.futures.Future()
    detector.tick()
    report=json.loads(detector.pub.publish.call_args.args[0].data)
    assert report['status']=='STALE_OR_MISSING_IMAGE' and report['inference_pending']
    assert not detector.future.done()


def test_empty_person_detection_and_sensor_outage_are_different(detector):
    detector.model=Mock()
    detector.latest=dict(source_stamp_ns=detector.get_clock().now().nanoseconds,
                         receive_monotonic=time.monotonic(),status='NO_DETECTIONS',detections=[],image_size=[640,480],frame_id='Camera-1')
    detector.tick()
    assert json.loads(detector.pub.publish.call_args.args[0].data)['status']=='NO_DETECTIONS'
    detector.latest['source_stamp_ns']-=1000000000
    detector.tick()
    assert json.loads(detector.pub.publish.call_args.args[0].data)['status']=='STALE_OR_MISSING_IMAGE'


def configure_fusion(node, verified):
    from edgenode_perception.validation_evidence import blocked_report
    node.validation=blocked_report('SYNTHETIC_FIXTURE_ONLY')
    if verified:
        for value in node.validation['checks'].values():value.update(status='VERIFIED',reason='SYNTHETIC_FIXTURE_ONLY')
        node.validation.update(kinematics_ready=True,risk_ready=True)
    node.calibration=calibration();node.calibration['verified']=verified
    node.set_parameters([Parameter('calibration_verified',value=verified)])
    p=payload();p['source_stamp_ns']=node.get_clock().now().nanoseconds
    node.person_callback(String(data=json.dumps(p)))
    tf=[]
    for parent,child in [('map','base_link'),('base_link','Camera-1')]:
        t=TransformStamped();t.header.frame_id=parent;t.child_frame_id=child;t.transform.rotation.w=1.;tf.append(t)
    node.ingest_tf(TFMessage(transforms=tf),True)
    node.ground_detail=dict(status='PLANE_ESTIMATED')
    return p['source_stamp_ns']*1e-9


def test_unverified_projection_is_candidate_only(fusion):
    stamp=configure_fusion(fusion,False)
    labels=fusion.associate([dict(center=[10,0,0],size=[.5,.5,1.8],radius=.35)],stamp)
    assert labels==[False] and fusion.fusion_status=='CALIBRATION_UNVERIFIED'
    assert len(fusion.fusion_candidates)==1 and not fusion.fusion_candidates[0]['confirmed']


def test_verified_synthetic_pair_can_confirm_and_async_pair_is_rejected(fusion):
    stamp=configure_fusion(fusion,True)
    obj=[dict(center=[10,0,0],size=[.5,.5,1.8],radius=.35)]
    assert fusion.associate(obj,stamp)==[True] and fusion.fusion_status=='MATCHED'
    assert fusion.associate(obj,stamp-.2)==[False]
    assert fusion.fusion_status=='CAMERA_LIDAR_UNSYNCHRONIZED'


def test_zero_camerainfo_and_unverified_fusion_stays_unknown(fusion):
    assert fusion.get_name()=='pedestrian_fusion_shadow_node'
    fusion.camera_info(CameraInfo())
    fusion.tick()
    report=json.loads(fusion.pub.publish.call_args.args[0].data)
    assert report['camera_info_received_count']==1 and not report['camera_info_numeric_valid']
    assert report['camera_info_status']=='INVALID_ZERO_INTRINSICS'
    assert report['risk_evaluation_status']=='UNKNOWN' and not report['risk_valid']
    assert not report['actuation_enabled']


def test_invalid_detector_payload_and_image_resolution_rejected(fusion):
    fusion.person_callback(String(data='{broken'))
    assert fusion.person_error
    stamp=configure_fusion(fusion,True)
    fusion.calibration['image_width']=1280
    assert fusion.associate([],stamp)==[]
    assert fusion.fusion_status=='CALIBRATION_IMAGE_OR_FRAME_MISMATCH'


def test_buffered_pair_uses_original_cloud_receipt_and_historical_odometry(fusion):
    from nav_msgs.msg import Odometry
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
    from unittest.mock import patch
    now_ns=fusion.get_clock().now().nanoseconds
    old_ns=now_ns-180000000
    old=Odometry();old.header.frame_id='map';old.child_frame_id='base_link';old.pose.pose.orientation.w=1.
    old.header.stamp.sec,old.header.stamp.nanosec=divmod(old_ns,1000000000)
    fusion.save('odom',old)
    recent=Odometry();recent.header.frame_id='map';recent.child_frame_id='base_link';recent.pose.pose.orientation.w=1.
    recent.header.stamp.sec,recent.header.stamp.nanosec=divmod(now_ns,1000000000)
    fusion.save('odom',recent)
    cloud=point_cloud2.create_cloud_xyz32(Header(frame_id='base_link',stamp=old.header.stamp),[[10.,0.,1.]]*5)
    fusion.lidar(cloud)
    assert fusion.input_counts['lidar']==1 and not fusion.valid_input_counts.get('lidar')
    p=payload();p['source_stamp_ns']=old_ns+10000000
    # Calibration remains unverified; processing must nevertheless use the historical pose.
    with patch.object(fusion,'extract_objects',return_value=[]):
        fusion.person_callback(String(data=json.dumps(p)))
    assert fusion.valid_input_counts['lidar']==1
    assert fusion.paired_clouds==1 and fusion.last_paired_camera_ns==p['source_stamp_ns']
    assert fusion.inputs['odom'] is recent
    assert fusion.inputs['lidar'].header.stamp==old.header.stamp
    assert fusion.received['lidar'] <= time.monotonic()


def test_first_confirmed_track_does_not_claim_valid_ttc(fusion):
    from nav_msgs.msg import Odometry, Path
    from geometry_msgs.msg import PoseStamped
    from edgenode_perception.pedestrian_logic import Track
    t=configure_fusion(fusion,True)
    fusion.fusion_status='MATCHED'
    fusion.tracks=[Track(1,10.,0.,.35,t,pedestrian=True,hits=1)]
    odom=Odometry();odom.pose.pose.orientation.w=1.
    path=Path()
    for x in (0.,20.):
        p=PoseStamped();p.pose.position.x=x;path.poses.append(p)
    report=dict(risk_valid=True,risk_evaluation_status='VALID',tracks=[dict(id=1,measurement_valid=True)])
    result=fusion.enrich_diagnostics(report,odom,path,t,{})
    assert result['pedestrian_risk_evaluation_status']=='UNKNOWN'
    assert result['risk_evaluation_status']=='UNKNOWN' and not result['risk_valid']
    assert result['risk'] is None and result['ttc_method']=='RELATIVE_TRANSLATION_EXPANDED_FOOTPRINT'


@pytest.mark.parametrize('module_name,class_name', [
    ('person_detector_node','PersonDetectorNode'),('pedestrian_fusion_node','PedestrianFusionNode')])
@pytest.mark.parametrize('context_active',[False,True])
def test_shutdown_race_only_ignored_after_ros_context_closes(module_name,class_name,context_active):
    import importlib
    module=importlib.import_module('edgenode_perception.'+module_name)
    instance=Mock()
    with patch.object(module.rclpy,'init'),patch.object(module,class_name,return_value=instance), \
         patch.object(module.rclpy,'spin',side_effect=RuntimeError('conversion failed')), \
         patch.object(module.rclpy,'ok',return_value=context_active),patch.object(module.rclpy,'try_shutdown'):
        if context_active:
            with pytest.raises(RuntimeError):module.main()
            instance.get_logger().error.assert_called_once()
        else:
            module.main()
    instance.destroy_node.assert_called_once()


def test_detector_reports_raw_and_suppressed_person_boxes(detector):
    from types import SimpleNamespace
    import cv2
    def tensor(data):return SimpleNamespace(cpu=lambda:SimpleNamespace(tolist=lambda:data))
    boxes=SimpleNamespace(xyxy=tensor([[10.,10.,20.,30.],[10.1,10.,20.1,30.]]),conf=tensor([.8,.6]),cls=tensor([0.,0.]))
    detector.model=SimpleNamespace(names={0:'person'},model=SimpleNamespace(end2end=True),predict=lambda *a,**k:[SimpleNamespace(boxes=boxes)])
    message=CompressedImage();message.header.stamp=detector.get_clock().now().to_msg();message.header.frame_id='Camera-1'
    _,raw=cv2.imencode('.jpg',np.zeros((40,40,3),np.uint8));message.data=raw.tobytes()
    result,_=detector.infer(message,time.monotonic())
    assert len(result['raw_detections'])==2 and len(result['detections'])==1
    assert result['suppressed_duplicates'][0]['iou']>.9 and result['model_end2end']


def test_calibration_flags_alone_do_not_authorize_fusion_or_risk(fusion):
    from edgenode_perception.validation_evidence import blocked_report
    stamp=configure_fusion(fusion,True)
    fusion.validation=blocked_report()
    assert fusion.associate([dict(center=[10,0,0],size=[.5,.5,1.8],radius=.35)],stamp)==[False]
    fusion.tick()
    report=json.loads(fusion.pub.publish.call_args.args[0].data)
    assert report['risk_evaluation_status']=='UNKNOWN' and report['risk'] is None
    assert 'DISTANCE_UNVERIFIED' in report['validation_blockers']
    assert report['calibration_sources']['camera_info']['received'] is False
    assert report['calibration_sources']['projection_configuration']['intrinsic']==fusion.calibration['intrinsic']


def test_distance_or_velocity_evidence_required_even_with_valid_calibration(fusion):
    from nav_msgs.msg import Odometry,Path
    from geometry_msgs.msg import PoseStamped
    from edgenode_perception.pedestrian_logic import Track
    now=configure_fusion(fusion,True);fusion.fusion_status='MATCHED'
    fusion.validation['checks']['distance']=dict(status='UNVERIFIED',reason='NO_COMMON_REFERENCE_POINT')
    fusion.validation.update(kinematics_ready=False,risk_ready=False)
    fusion.tracks=[Track(1,10.,0.,.35,now,pedestrian=True,hits=5,uncertainty=.35)]
    odom=Odometry();odom.pose.pose.orientation.w=1.;odom.twist.twist.linear.x=5.
    path=Path()
    for x in (0.,20.):
        p=PoseStamped();p.pose.position.x=x;path.poses.append(p)
    report=dict(risk_valid=True,risk_evaluation_status='VALID',tracks=[dict(id=1,measurement_valid=True)])
    result=fusion.enrich_diagnostics(report,odom,path,now,{})
    assert result['risk'] is None and result['risk_evaluation_status']=='UNKNOWN'
    assert result['tracks'][0]['pedestrian_risk']['ttc_s'] is None
    assert not result['tracks'][0]['distance_accuracy_validated']


def test_unvalidated_ttc_exposes_candidate_only_after_kinematic_evidence(fusion):
    from nav_msgs.msg import Odometry,Path
    from geometry_msgs.msg import PoseStamped
    from edgenode_perception.pedestrian_logic import Track
    now=configure_fusion(fusion,True);fusion.fusion_status='MATCHED'
    fusion.validation['checks']['ttc']=dict(status='UNVERIFIED',reason='NO_MEASURED_TTC_REFERENCE')
    fusion.validation['risk_ready']=False
    fusion.tracks=[Track(1,10.,0.,.35,now,pedestrian=True,hits=5,uncertainty=.35)]
    odom=Odometry();odom.pose.pose.orientation.w=1.;odom.twist.twist.linear.x=5.
    path=Path()
    for x in (0.,20.):
        p=PoseStamped();p.pose.position.x=x;path.poses.append(p)
    report=dict(risk_valid=True,risk_evaluation_status='VALID',tracks=[dict(id=1,measurement_valid=True)])
    result=fusion.enrich_diagnostics(report,odom,path,now,{})
    risk=result['tracks'][0]['pedestrian_risk']
    assert risk['status']=='UNKNOWN' and risk['ttc_s'] is None and risk['ttc_candidate_s']>0
    assert result['risk'] is None and not result['risk_valid']


def test_detector_retains_selected_camera_class_metadata(detector):
    from types import SimpleNamespace
    import cv2

    def tensor(data):
        return SimpleNamespace(cpu=lambda:SimpleNamespace(tolist=lambda:data))

    rectangles=SimpleNamespace(xyxy=tensor([[10.,10.,20.,30.]]),conf=tensor([.8]),cls=tensor([2.]))
    predictor=Mock(return_value=[SimpleNamespace(boxes=rectangles)])
    detector.model=SimpleNamespace(names={0:'person',2:'car'},model=SimpleNamespace(end2end=True),
                                    predict=predictor)
    detector.set_parameters([Parameter('class_ids',value=[2])])
    message=CompressedImage()
    message.header.stamp=detector.get_clock().now().to_msg()
    message.header.frame_id='Camera-1'
    _,raw=cv2.imencode('.jpg',np.zeros((40,40,3),np.uint8))
    message.data=raw.tobytes()
    result,_=detector.infer(message,time.monotonic())
    assert result['detections'][0]['class_name']=='car'
    assert result['detections'][0]['class_id']==2
    assert predictor.call_args.kwargs['classes']==[2]


def test_comparison_roi_restores_original_pixels_and_retains_full_frame(detector):
    from types import SimpleNamespace
    import cv2

    def tensor(data):
        return SimpleNamespace(cpu=lambda:SimpleNamespace(tolist=lambda:data))

    boxes=SimpleNamespace(xyxy=tensor([[1.,2.,11.,12.]]),conf=tensor([.8]),cls=tensor([0.]))
    predictor=Mock(return_value=[SimpleNamespace(boxes=boxes)])
    detector.model=SimpleNamespace(names={0:'person'},model=SimpleNamespace(end2end=True),predict=predictor)
    detector.set_parameters([Parameter('comparison_roi_xyxy',value=[10,10,30,30])])
    message=CompressedImage()
    message.header.stamp=detector.get_clock().now().to_msg()
    message.header.frame_id='Camera-1'
    _,raw=cv2.imencode('.jpg',np.zeros((40,40,3),np.uint8))
    message.data=raw.tobytes()
    report,_=detector.infer(message,time.monotonic())
    assert report['full_frame_raw_detections'][0]['box_xyxy']==[1.,2.,11.,12.]
    assert report['comparison_roi_raw_detections'][0]['box_xyxy']==[11.,12.,21.,22.]
    assert predictor.call_count==2
    assert report['image_size']==[40,40]


def test_periodic_full_frame_never_relabels_old_boxes_as_current(detector):
    from types import SimpleNamespace
    import cv2

    def tensor(data):
        return SimpleNamespace(cpu=lambda:SimpleNamespace(tolist=lambda:data))

    boxes=SimpleNamespace(xyxy=tensor([[1.,2.,11.,12.]]),conf=tensor([.8]),cls=tensor([0.]))
    predictor=Mock(return_value=[SimpleNamespace(boxes=boxes)])
    detector.model=SimpleNamespace(names={0:'person'},model=SimpleNamespace(end2end=True),predict=predictor)
    detector.set_parameters([Parameter('comparison_roi_xyxy',value=[10,10,30,30]),
                             Parameter('full_frame_interval_s',value=.5)])
    message=CompressedImage()
    message.header.stamp.sec=100
    message.header.frame_id='Camera-1'
    _,raw=cv2.imencode('.jpg',np.zeros((40,40,3),np.uint8))
    message.data=raw.tobytes()
    first,_=detector.infer(message,time.monotonic())
    assert first['full_frame_status']=='EVALUATED'
    message.header.stamp.nanosec=100_000_000
    second,_=detector.infer(message,time.monotonic())
    assert predictor.call_count==3
    assert second['full_frame_status']=='NOT_RUN_THIS_FRAME'
    assert second['full_frame_raw_detections']==[]
    assert second['evaluated_regions_px']==[[10,10,30,30]]
    assert second['source_stamp_ns']==100_100_000_000
    assert all(d['detector_view']=='COMPARISON_ROI' for d in second['detections'])

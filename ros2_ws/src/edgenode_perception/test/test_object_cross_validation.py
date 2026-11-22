import numpy as np
import pytest

from edgenode_perception.object_cross_validation import associate_voxels


def inputs():
    spatial=dict(stamp_s=100.,frame_id='base_link',tf_status='EXACT_STAMP',
                 voxel_size_m=1.,occupied_voxels=[[0,0,2],[10,10,2],[0,0,-2]])
    box=dict(class_id=2,class_name='car',confidence=.7,box_xyxy=[10,10,90,90])
    camera=dict(source_stamp_ns=100_000_000_000,status='OK',model_connected=True,
                image_size=[100,100],detections=[box])
    intrinsic=np.array([[100.,0,50],[0,100,50],[0,0,1]])
    return spatial,camera,intrinsic


def test_projection_candidate_preserves_unobserved_and_never_verifies_identity():
    spatial,camera,k=inputs()
    report=associate_voxels(spatial,camera,np.eye(4),k,now_s=100.1)
    assert report['counts']['MATCH_CANDIDATE']==1
    assert report['counts']['UNOBSERVED']==2
    assert not report['object_identity_verified']
    assert report['execution_status']=='EXECUTION_NOT_AUTHORIZED'


def test_empty_camera_detections_retain_lidar_only():
    spatial,camera,k=inputs()
    camera.update(status='NO_DETECTIONS',detections=[])
    report=associate_voxels(spatial,camera,np.eye(4),k,now_s=100.1)
    assert report['counts']['LIDAR_ONLY']==1
    assert report['observation_coverage']=='UNKNOWN'


def test_overlapping_camera_boxes_are_ambiguous():
    spatial,camera,k=inputs()
    camera['detections']*=2
    report=associate_voxels(spatial,camera,np.eye(4),k,now_s=100.1)
    assert report['counts']['AMBIGUOUS']==1
    assert all(box['status']=='AMBIGUOUS' for box in report['camera_associations'])


@pytest.mark.parametrize('change,now,reason',[
    ({'source_stamp_ns':99_900_000_000},100.1,'SENSOR_TIME_SKEW'),
    ({},100.6,'INPUT_STALE_OR_FUTURE'),
    ({'status':'STALE_OR_MISSING_IMAGE'},100.1,'CAMERA_DETECTOR_NOT_READY')])
def test_expiry_and_time_skew_cannot_create_candidates(change,now,reason):
    spatial,camera,k=inputs()
    camera.update(change)
    report=associate_voxels(spatial,camera,np.eye(4),k,now_s=now)
    assert report['status']=='UNOBSERVED'
    assert report['reason']==reason


def test_camera_only_retained_when_there_are_no_voxels():
    spatial,camera,k=inputs()
    spatial['occupied_voxels']=[]
    report=associate_voxels(spatial,camera,np.eye(4),k,now_s=100.1)
    assert report['camera_associations'][0]['status']=='CAMERA_ONLY'


def test_live_adapter_uses_exact_two_time_tf_and_diagnostic_publishers_only():
    import json
    import time
    from unittest.mock import Mock

    import rclpy
    from geometry_msgs.msg import TransformStamped

    from edgenode_perception.object_cross_validation_node import ObjectCrossValidation

    rclpy.init()
    node=ObjectCrossValidation()
    try:
        publishers=node.get_publisher_names_and_types_by_node(node.get_name(),'/')
        assert all(topic not in ('/ctrl_cmd','/planning/local_path','/planning/target_speed')
                   for topic,_ in publishers)
        node.pub=Mock()
        now=node.get_clock().now().nanoseconds
        spatial,camera,k=inputs()
        spatial['stamp_s']=(now-30_000_000)*1e-9
        camera.update(source_stamp_ns=now-20_000_000,frame_id='Camera-1')
        node.configuration=dict(camera_frame='Camera-1',image_width=100,image_height=100,
            distortion=[0.,0.,0.],optical_from_camera=np.eye(3).tolist(),intrinsic=k.tolist())
        node.lidar.append(({'spatial_occupancy':spatial},time.monotonic()))
        node.camera.append((camera,time.monotonic()))
        tf=TransformStamped()
        tf.header.frame_id='Camera-1'
        tf.child_frame_id='base_link'
        tf.transform.rotation.w=1.
        node.buffer=Mock()
        node.buffer.lookup_transform_full.return_value=tf
        node.tick()
        report=json.loads(node.pub.publish.call_args.args[0].data)
        assert report['status']=='CANDIDATE_ASSOCIATIONS'
        assert not report['calibration_verified']
        call=node.buffer.lookup_transform_full.call_args.args
        assert call[1].nanoseconds==camera['source_stamp_ns']
        # The packet stores seconds as float, not integer nanoseconds. Compare
        # the representable source timestamp, without a flaky Unix-epoch ULP
        # tolerance. This still rejects a latest-time TF substitution.
        from rclpy.time import Time
        assert call[3].nanoseconds == Time(seconds=spatial['stamp_s']).nanoseconds
        assert call[4]=='map'
        node.buffer.lookup_transform.assert_not_called()
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_source_pair_buffer_matches_capture_time_after_slow_inference():
    from edgenode_perception.object_cross_validation import select_source_pair

    camera=dict(source_stamp_ns=100_000_000_000,status='OK')
    old=({'spatial_occupancy':{'stamp_s':100.01}},10.)
    latest=({'spatial_occupancy':{'stamp_s':100.20}},10.2)
    lidar,image=select_source_pair([old,latest],[(camera,10.2)],now_s=100.25,receipt_now=10.25)
    assert lidar[0] is old[0] and lidar[1] == old[1] and image[0] is camera
    with pytest.raises(ValueError,match='NO_FRESH'):
        select_source_pair([old,latest],[(camera,10.2)],now_s=100.6,receipt_now=10.6)
    shifted=dict(camera,source_stamp_ns=99_900_000_000)
    with pytest.raises(ValueError,match='WITHIN_50MS'):
        select_source_pair([old,latest],[(shifted,10.2)],now_s=100.25,receipt_now=10.25)


def test_pairing_prefers_source_order_when_messages_arrive_out_of_order():
    from edgenode_perception.object_cross_validation import select_source_pair

    older=({'spatial_occupancy':{'stamp_s':100.01}},10.2)
    newest=({'spatial_occupancy':{'stamp_s':100.03}},10.1)
    camera=dict(source_stamp_ns=100_030_000_000,status='OK')
    lidar,_=select_source_pair([newest,older],[(camera,10.1)],now_s=100.1,receipt_now=10.3)
    assert lidar[0] is newest[0]


def test_region_not_inferred_on_this_image_is_unobserved():
    spatial,camera,k=inputs()
    camera.update(detections=[],status='NO_DETECTIONS',evaluated_regions_px=[[0,0,20,20]])
    report=associate_voxels(spatial,camera,np.eye(4),k,now_s=100.1)
    assert report['counts']['UNOBSERVED']==3
    assert report['counts']['LIDAR_ONLY']==0

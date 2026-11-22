"""Exercise ROS consumer time/frame/TF gates without publishing driving outputs."""
import json
from types import SimpleNamespace
import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped, PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import String
from edgenode_perception.lane_path_alignment_node import LanePathAlignmentNode
from test_lane_bev import bev


@pytest.fixture
def context():
    rclpy.init(); node=LanePathAlignmentNode(); b=bev(); node.projector=b
    stamp=node.get_clock().now().to_msg(); seconds=stamp.sec+stamp.nanosec*1e-9
    path=Path(); path.header.frame_id='map'; path.header.stamp=stamp
    for x in (0.,20.):
        pose=PoseStamped(); pose.pose.position.x=x; path.poses.append(pose)
    node.path=path
    r=dict(fresh=True,source_stamp_s=seconds,bev_status='VALID',calibration_verified=True,
        bev={'calibration_sha256':b.fingerprint},image_size=[640,480],image_frame_id='test_camera',
        roi_diagnostics={'polygon_px':[[0,0],[639,0],[639,479],[0,479]]},
        lane_reference=dict(state='OBSERVED_PAIR',center_source='OBSERVED_PAIR',
            reference_candidates=[dict(side=x,status='ELIGIBLE') for x in ('left','right')]))
    for side,y in [('left',2.),('right',-1.)]:
        x=np.linspace(3,10,12)
        uv,valid=b.ground_to_image(np.column_stack((x,np.full(len(x),y),x*0)),(640,480),'test_camera')
        assert valid.all(); r[side]=dict(observed=True,points_px=uv.tolist())
    queries=[]
    def lookup(target,source,query):
        queries.append((target,source,query.nanoseconds))
        tf=TransformStamped(); tf.transform.rotation.w=1.
        if source=='test_optical':
            # Optical-to-base rotation from the analytic camera fixture.
            tf.transform.rotation.x=-.5; tf.transform.rotation.y=.5
            tf.transform.rotation.z=-.5; tf.transform.rotation.w=.5
            tf.transform.translation.z=1.5
        return tf
    node.buffer=SimpleNamespace(lookup_transform=lookup)
    yield node,r,queries
    node.destroy_node(); rclpy.shutdown()


def test_timestamped_tf_success_and_timeout_clears_cache(context):
    node,r,queries=context; node.receive(String(data=json.dumps(r)))
    assert node.last['status']=='VALID'
    assert np.allclose(node.last['lateral_offset_m'],.5)
    assert len(queries)==2 and all(q[2]==round(r['source_stamp_s']*1e9) for q in queries)
    node.last_stamp-=2.; node.heartbeat(); assert node.last is None


def test_integer_image_stamp_is_preserved_for_both_transforms(context):
    node,r,queries=context
    exact=round(r['source_stamp_s']*1e9)+17
    r.update(source_stamp_ns=exact,source_stamp_s=exact/1e9)
    node.receive(String(data=json.dumps(r)))
    assert node.last['status']=='VALID'
    assert all(q[2]==exact for q in queries)
    assert node.last['tf_query_stamp_ns']==exact


def test_disagreeing_nanoseconds_cannot_authorize_transform(context):
    node,r,queries=context;r['source_stamp_ns']=round(r['source_stamp_s']*1e9)+10**9
    node.receive(String(data=json.dumps(r)))
    assert node.last['status']=='UNKNOWN' and queries==[]


def test_cached_metric_result_is_removed_when_path_becomes_invalid(context):
    node,r,queries=context;node.receive(String(data=json.dumps(r)))
    assert node.last['status']=='VALID'
    node.path.header.frame_id='odom';node.heartbeat()
    assert node.last is None


@pytest.mark.parametrize('failure',['stale','path_frame','path_time','optical_tf','missing_tf','calibration'])
def test_consumer_fail_closed(context,failure):
    node,r,queries=context
    if failure=='stale':r['source_stamp_s']-=2
    if failure=='path_frame':node.path.header.frame_id='odom'
    if failure=='path_time':node.path.header.stamp.sec-=2
    if failure=='calibration':r['bev']['calibration_sha256']='wrong'
    if failure=='optical_tf':
        node.buffer=SimpleNamespace(lookup_transform=lambda *a:TransformStamped())
    if failure=='missing_tf':
        def unavailable(*args):raise ValueError('TF_UNAVAILABLE')
        node.buffer=SimpleNamespace(lookup_transform=unavailable)
    node.receive(String(data=json.dumps(r)))
    if node.last is not None:
        assert node.last['status']=='UNKNOWN'
        assert node.last['lane_center_map_m']==[] and node.last['lateral_offset_m']==[]

"""Synthetic geometry/contracts only; no live qualification."""
import json
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
import pytest
from edgenode_perception.lane_occupancy import OccupancyMeasurements, lane_states
from edgenode_perception.lane_maneuver_shadow_node import LaneManeuverShadowNode
from edgenode_perception.lane_maneuver_shadow import LaneManeuverPolicy
from lane_maneuver_fixtures import frame
from edgenode_perception.apf_planning_policy import PlanningManeuverPolicy
from test_apf_planning_policy import scene
from lane_maneuver_fixtures import actor


def cloud():
    ground=np.array([[x,y,-.35] for x in np.arange(3,30,.3) for y in np.arange(-8,8,.3)])
    car=np.array([[x,y,z] for x in np.arange(10,14,.25) for y in np.arange(3,5,.25) for z in np.arange(0,1.5,.25)])
    return np.r_[ground,car]


def test_nonperson_object_measured_but_empty_space_never_certified():
    p=OccupancyMeasurements();r=p.process(cloud(), [100.,200.,0.],100.)
    assert r['objects_base'] and max(o['size'][0] for o in r['objects_base'])>3
    assert r['tracks'] and r['tracks'][0]['observed_map_xy_m'][0]>109
    assert r['coverage_polygon_m']==[] and r['prediction_horizon_s']==0
    assert not r['ground_plane']['verified']
    assert all(not t['measurement_valid'] and not t['velocity_valid'] for t in r['tracks'])
    assert r['observed_ground_cells_base']
    assert all(l['status']=='UNKNOWN' for l in lane_states(None,[0,0,0],[]).values())


def test_ground_failure_and_nonfinite_fail_closed():
    p=OccupancyMeasurements()
    with pytest.raises(ValueError,match='GROUND_UNKNOWN'):p.process(np.zeros((3,3)),[0,0,0],1)
    with pytest.raises(ValueError,match='NONFINITE'):p.process([[float('nan'),0,0]],[0,0,0],1)


def test_unverified_live_packet_is_observable_but_cannot_approve():
    n=SimpleNamespace(counts={},data={},received={},errors={})
    msg=SimpleNamespace(data=json.dumps(dict(provenance='REAL_SENSOR_UNVERIFIED',verified=False,
        stamp_s=100,frame_id='map',tracks=[],coverage_polygon_m=[])))
    LaneManeuverShadowNode.receive(n,'occupancy',msg)
    assert 'occupancy' in n.data and 'occupancy' not in n.errors
    f=frame();f['occupancy']=n.data['occupancy']
    assert 'OCCUPANCY_UNVERIFIED' in LaneManeuverPolicy().gates(f)
    msg.data=json.dumps(dict(provenance='REAL_SENSOR_UNVERIFIED',verified=True))
    LaneManeuverShadowNode.receive(n,'occupancy',msg)
    assert 'occupancy' not in n.data


def test_approval_waits_for_measured_stop():
    p=PlanningManeuverPolicy();f=scene(tracks=[actor(30)]);f['speed_mps']=.5
    assert p.evaluate(f)['state']=='AVOIDANCE_CHECK'
    r=p.evaluate(f)
    assert r['state']=='AVOIDANCE_CHECK' and 'WAITING_FOR_MEASURED_STOP' in r['rejection_reasons']
    f['speed_mps']=0
    assert p.evaluate(f)['state']=='LANE_CHANGE_OUT'


def test_unknown_occupancy_latches_stop_even_with_no_detector_boxes():
    p=PlanningManeuverPolicy();f=scene();f['occupancy']['verified']=False
    assert p.evaluate(f)['state']=='STOP'
    assert p.evaluate(scene(101))['state']=='STOP'


def test_humble_structured_pointcloud_conversion():
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
    from edgenode_perception.lane_occupancy_node import xyz_points
    msg=point_cloud2.create_cloud_xyz32(Header(frame_id='lidar'),[[1.,2.,3.],[4.,5.,6.]])
    np.testing.assert_allclose(xyz_points(msg),[[1,2,3],[4,5,6]])


@pytest.mark.parametrize('count', [64, 65])
def test_obstacle_budget_counts_every_component_before_tracking(count):
    road = cloud()
    road = road[road[:, 2] < 0]
    returns = np.array([[x, y, .5] for x in range(4, 17) for y in range(-2, 3)])[:count]
    occupancy = OccupancyMeasurements()
    points = np.r_[road, returns]
    if count == 65:
        with pytest.raises(ValueError, match='^OCCUPANCY_OBSTACLE_BUDGET$'):
            occupancy.process(points, [0., 0., 0.], 100.)
        assert not occupancy.audit['tracking_attempted']
        assert occupancy.tracker.last_stamp is None
    else:
        result = occupancy.process(points, [0., 0., 0.], 100.)
        assert len(result['tracks']) == 64
        assert all(t['measurement_stamp_s'] == 100. and not t['measurement_valid'] for t in result['tracks'])
    assert occupancy.audit['object_count'] == count
    assert occupancy.audit['singleton_components'] == count
    assert occupancy.audit['exact_duplicate_geometries'] == 0


def test_plane_only_path_keeps_the_same_plane_and_support():
    from edgenode_perception.person_fusion import ground_clusters

    _, original = ground_clusters(cloud())
    discarded, plane = ground_clusters(cloud(), include_objects=False)
    assert discarded == []
    assert plane == original


def test_scan_rejected_by_obstacle_budget_does_not_hold_next_scan():
    from collections import deque
    from edgenode_perception.lane_occupancy_node import LaneOccupancyNode

    def message(nanosec):
        return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=100, nanosec=nanosec)))

    first, second = message(0), message(50_000_000)
    node = SimpleNamespace(latest=first, processed=None, budget_rejected_scan=None, scan_stamps=deque(),
                           get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100_100_000_000)))
    LaneOccupancyNode.cloud(node, second)
    assert node.latest is first
    node.budget_rejected_scan = first
    LaneOccupancyNode.cloud(node, second)
    assert node.latest is second


def test_overflow_keeps_all_occupied_voxels_and_serializes():
    road = cloud()
    road = road[road[:, 2] < 0]
    points = np.array([[x, y, .5] for x in range(4, 17) for y in range(-2, 3)])
    core = OccupancyMeasurements()
    with pytest.raises(ValueError, match='OCCUPANCY_OBSTACLE_BUDGET'):
        core.process(np.r_[road, points], [0., 0., 0.], 100.)
    spatial = json.loads(json.dumps(core.spatial_occupancy, allow_nan=False))
    assert set(map(tuple, spatial['occupied_voxels'])) == set(map(tuple, np.floor(points/.35).astype(int)))
    assert spatial['tracking_status'] == 'OBSTACLE_BUDGET_EXCEEDED'
    assert spatial['collision_status'] == spatial['future_prediction_status'] == 'UNKNOWN'
    assert core.tracker.last_stamp is None


def test_component_connectivity_neither_merges_gaps_nor_drops_bridges():
    from edgenode_perception.pedestrian_logic import clusters
    first = [[5., 0., .5], [5.1, 0., .5]]
    second = [[6.4, 0., .5], [6.5, 0., .5]]
    assert len(clusters(first+second, epsilon=.35, minimum=1)) == 2
    bridge = [[x, 0., .5] for x in [5.4, 5.7, 6.0, 6.3]]
    occupied = []
    assert len(clusters(first+bridge+second, epsilon=.35, minimum=1, occupied_voxels=occupied)) == 1
    assert set(occupied) == set(map(tuple, np.floor(np.asarray(first+bridge+second)/.35).astype(int)))


def test_function_scan_waits_only_for_future_odometry_with_bounded_retry():
    from edgenode_perception.lane_occupancy_node import LaneOccupancyNode
    def msg(t):
        return SimpleNamespace(header=SimpleNamespace(frame_id='map',stamp=SimpleNamespace(sec=100,nanosec=int(t*1e9))),child_frame_id='base_link')
    n=SimpleNamespace(p=lambda k:True,latest=msg(.02),odom=[(msg(0.),10.)],cloud_received=10.)
    assert LaneOccupancyNode.wait_for_odometry_bracket(n,100.04,10.01)
    assert LaneOccupancyNode.wait_for_odometry_bracket(n,100.10,10.08)
    assert not LaneOccupancyNode.wait_for_odometry_bracket(n,100.16,10.12)
    n.odom.append((msg(.04),10.03))
    assert not LaneOccupancyNode.wait_for_odometry_bracket(n,100.05,10.04)
    n.p=lambda k:False
    assert not LaneOccupancyNode.wait_for_odometry_bracket(n,100.05,10.04)
    n.p=lambda k:True;n.odom=n.odom[:1]
    assert not LaneOccupancyNode.wait_for_odometry_bracket(n,100.7,10.7)


def test_pending_scan_is_not_published_as_incomplete_or_empty_measurement():
    from unittest.mock import Mock
    from edgenode_perception.lane_occupancy_node import LaneOccupancyNode
    n=SimpleNamespace(get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=100_000_000_000)),
        last_ros_now=None,measure=Mock(side_effect=ValueError('OCCUPANCY_ODOMETRY_BRACKET_MISSING')),
        wait_for_odometry_bracket=Mock(return_value=True),pub=Mock())
    LaneOccupancyNode.tick(n)
    n.pub.publish.assert_not_called()
    assert n.last_ros_now==100.


def test_future_tf_wait_does_not_substitute_latest_transform_or_publish_empty():
    from unittest.mock import Mock
    from tf2_ros import TransformException
    from edgenode_perception.lane_occupancy_node import LaneOccupancyNode
    scan=SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=100,nanosec=0)))
    n=SimpleNamespace(get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=100_020_000_000)),
        p=lambda k:True,latest=scan,cloud_received=10.,last_ros_now=None,
        measure=Mock(side_effect=TransformException('Lookup would require extrapolation into the future. Requested time ...')),
        pub=Mock())
    with patch('edgenode_perception.lane_occupancy_node.time.monotonic',return_value=10.01):
        LaneOccupancyNode.tick(n)
    n.pub.publish.assert_not_called()
    n.measure.assert_called_once()
    assert n.measure.call_args.args[0]==pytest.approx(100.02)
    assert not LaneOccupancyNode.wait_for_scan_alignment(n,100.2,10.12)

"""Baseline Planning/Control integration using a stationary fixture on isolated DDS."""
from hashlib import sha256
import json
import time

from morai_ros2_msgs.msg import CtrlCmd
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import Float32, String

from edgenode_control.control_node import ControlNode
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.planning_node import PlanningNode
from edgenode_planning.signal_fusion import HORIZONTAL_RYLG, LAMPS, YOLO_LAMPS
from edgenode_planning.traffic_light_gate import route_digest


@pytest.mark.parametrize('distance_demo', [False, True])
@pytest.mark.parametrize('movement,permit', [('straight', 'GREEN'), ('left', 'LEFT_RED')])
def test_baseline_applies_signal_stop_and_preserves_school_cap(route_editor_map, tmp_path, movement, permit, distance_demo):
    # Give the independent school cap room to act before the goal slowdown.
    nodes_file = route_editor_map / 'node_set.json'
    nodes_data = json.loads(nodes_file.read_text())
    next(node for node in nodes_data if node['idx'] == 'D')['point'][0] = 45
    nodes_file.write_text(json.dumps(nodes_data))
    links_file = route_editor_map / 'link_set.json'
    links_data = json.loads(links_file.read_text())
    final_link = next(link for link in links_data if link['idx'] == 'CD')
    final_link.update(points=[[x, 0, 0] for x in range(20, 46)], link_length=25.0)
    links_file.write_text(json.dumps(links_data))
    route = DijkstraPlanner(route_editor_map).plan_route('AB', ['D'])
    fixture = tmp_path/'checked-fixture.json'
    fixture.write_text(json.dumps(dict(schema=4, mode='REVIEWED_ROUTE_STOPLINES', route_node_ids=['D'],
        ego_roi=dict(camera_topic='/camera/image/compressed', camera_frame_id='Camera-1',
                     image_size=[640,480], roi_xyxy_norm=[.45,0.,.70,.45],min_confidence=.5),
        stop_policy=dict(deceleration_mps2=1.5,reaction_sec=1.,reference_stop_margin_m=5.,approach_m=100.),
        stop_lines={'fixture':dict(directed_link_pair=['AB','BC'],movement=movement,
            lamp_layout=HORIZONTAL_RYLG,xy=[[10.,-3.],[10.,3.]],signal_candidates=[])},
        routes=[dict(sha256=route_digest(route['points']),link_ids=route['link_ids'],
                     stops=[dict(id='fixture',link_index=0,arc_m=10.,heading_rad=0.)])])))
    speed_fixture = tmp_path/'speed-fixture.json'
    speed_fixture.write_text(json.dumps(dict(schema=2, link_set_sha256=sha256(links_file.read_bytes()).hexdigest(),
        bindings=[dict(sign_id='fixture-50', class_name='sign_50', lane_reviewed=True,
                       link_id='AB', start_arc_m=0., end_arc_m=9., sign_arc_m=9.5,
                       roi_xyxy_normalized=[.6,.1,.9,.6])])))
    command = '/camera_baseline_fixture/ctrl_cmd'
    args = ['--ros-args','-p', f'mgeo_dir:={route_editor_map}','-p','route_node_ids:=[D]',
            '-p','camera_behaviors_enabled:=true','-p',f'traffic_light_associations_file:={fixture}',
            '-p',f'morai_speed_sign_distance_demo:={str(distance_demo).lower()}',
            '-p','speed_sign_enabled:=true','-p',f'speed_sign_bindings_file:={speed_fixture}',
            '-p','max_drive_speed_kmh:=50.0','-p','cruise_speed_kmh:=50.0','-p',f'ctrl_cmd_topic:={command}']
    rclpy.init(args=args, domain_id=115)
    executor = SingleThreadedExecutor()
    nodes = []
    try:
        planning, control, peer = PlanningNode(), ControlNode(), rclpy.create_node('stationary_camera_fixture')
        nodes = [planning, control, peer]
        for node in nodes:
            executor.add_node(node)
        odom = peer.create_publisher(Odometry, '/localization/odometry', 10)
        sign = peer.create_publisher(String, '/school_zone/state', 10)
        detector = peer.create_publisher(String, '/recognition/traffic_light/detections', 10)
        speed_sign = peer.create_publisher(String, '/perception/sign_cone/detections', 10)
        values = {}
        for name, cls, convert in (
            ('/planning/school_zone_gate',String,lambda m:json.loads(m.data)),
            ('/planning/speed_sign_gate',String,lambda m:json.loads(m.data)),
            ('/planning/traffic_light_gate',String,lambda m:json.loads(m.data)),
            ('/planning/target_speed',Float32,lambda m:m.data),
            (command,CtrlCmd,lambda m:m.accel),
        ):
            peer.create_subscription(cls,name,lambda m,key=name,f=convert:values.update({key:f(m)}),10)

        def exercise(label, zone, x=5., show_speed_sign=False):
            deadline = time.monotonic()+.95
            while time.monotonic()<deadline:
                pose = Odometry()
                stamp = pose.header.stamp = peer.get_clock().now().to_msg()
                pose.header.frame_id = 'map'
                pose.pose.pose.position.x = x
                pose.pose.pose.orientation.w = 1.
                odom.publish(pose)
                sign.publish(String(data=zone))
                detector.publish(String(data=json.dumps(dict(
                    stamp=dict(sec=stamp.sec,nanosec=stamp.nanosec),frame_id='Camera-1',
                    image_width=640,image_height=480,valid=True,position_frame='image_pixels',
                    predictions=[dict(label=label.lower(),confidence=.9,x=330.,y=50.,w=55.,h=20.,
                        lamp_evidence=dict(layout=HORIZONTAL_RYLG,valid=True,lamps=dict(zip(LAMPS,YOLO_LAMPS[label]))))]))))
                speed_sign.publish(String(data=json.dumps(dict(
                    timestamp_sec=stamp.sec, timestamp_nanosec=stamp.nanosec,
                    frame_id='Camera-1', image_width=640, image_height=480,
                    detections=[dict(class_id=1, class_name='sign_50', confidence=.9,
                                     bbox_xyxy_px=[435.,70.,455.,90.])] if show_speed_sign else []))))
                wait = time.monotonic()+.11
                while time.monotonic()<wait:
                    executor.spin_once(timeout_sec=.01)
            return values['/planning/target_speed']

        assert exercise(permit, 'NORMAL') == 0.
        assert '/ctrl_cmd' not in dict(peer.get_topic_names_and_types())
        assert planning.set_parameters([Parameter('enable_drive',value=True)])[0].successful
        assert exercise('RED', 'SCHOOL_ZONE_RED_CONFIRMED', show_speed_sign=True) == 0.
        assert values['/planning/traffic_light_gate']['reason'] == 'RED_ACTIVE_STOPLINE'
        assert values[command] == 0.
        stopped_sign = values['/planning/speed_sign_gate']
        if distance_demo:
            assert stopped_sign['hold_progress_m'] == 5.
            assert stopped_sign['hold_end_m'] == 109.5
        assert exercise(permit, 'SCHOOL_ZONE_RED_CONFIRMED') == (4. if movement == 'left' else 20.)
        zone = values['/planning/school_zone_gate']
        assert zone['target_before_school_zone_kmh'] > 30.
        assert zone['target_after_school_zone_kmh'] == 30.
        speed = values['/planning/speed_sign_gate']
        assert speed['cap_kmh'] == 50. and speed['target_after_sign_kmh'] == 30.
        if distance_demo:
            assert speed['hold_progress_m'] == 5. and speed['hold_end_m'] == 109.5
        assert values['/planning/traffic_light_gate']['reason'] == 'GREEN_RELEASE'
        assert exercise(permit, 'EXIT_CONFIRMED') == (4. if movement == 'left' else 20.)
        zone = values['/planning/school_zone_gate']
        assert zone['speed_cap_kmh'] is None
        assert zone['target_after_school_zone_kmh'] == zone['target_before_school_zone_kmh'] > 30.
        assert values['/planning/speed_sign_gate']['cap_kmh'] == 50.
        for x in (9., 16., 23., 30., 37.):
            exercise(permit, 'EXIT_CONFIRMED', x)
        assert exercise(permit, 'EXIT_CONFIRMED', 43.2) > 0.
        assert exercise(permit, 'EXIT_CONFIRMED', 44.4) == 0.
        assert values['/planning/traffic_light_gate']['goal_stop_latched']
        assert exercise(permit, 'EXIT_CONFIRMED', 43.5) == 0.
    finally:
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown()

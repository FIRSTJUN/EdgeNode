"""Read-only connection diagnostics. NEVER produces control_evidence or CLEAR."""
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from morai_ros2_msgs.msg import EgoVehicleStatus
from std_msgs.msg import String


def snapshot(now, monotonic_s, samples, owners, occupancy_topic):
    ages={};source={};reasons=[]
    for key in ('lidar','ego','odom','occupancy','shadow','gate'):
        entry=samples.get(key)
        age=monotonic_s-entry[0] if entry else None
        ages[key]=age
        if age is None or not 0<=age<=.5:reasons.append(key.upper()+'_MISSING_OR_RECEIPT_STALE')
        if entry:source[key]=entry[1]
    for topic,names in owners.items():
        if len(names)!=1:reasons.append(topic+':OWNER_COUNT_'+str(len(names)))
    shadow=source.get('shadow',{});gate=source.get('gate',{})
    inputs=shadow.get('inputs',{})
    obs=inputs.get('obstacle',{}) if isinstance(inputs,dict) else {}
    if not isinstance(obs,dict):obs={}
    stamp=obs.get('stamp_s');deadline=obs.get('valid_until_s')
    if type(stamp) not in (int,float) or not math.isfinite(stamp):stamp=None
    source_age=now-stamp if stamp is not None else None
    if (source_age is None or not 0<=source_age<=.5
            or type(deadline) not in (int,float) or now>deadline):
        reasons.append('SHADOW_ORIGINAL_OBSERVATION_MISSING_OR_STALE')
    return dict(stamp_s=now,scope='READ_ONLY_INPUT_CONNECTION_NOT_SAFETY_APPROVAL',
        input_connection_status='CURRENT_INPUTS_RECEIVED' if not reasons else 'DEGRADED',
        reason=reasons,publisher_names=owners,receipt_age_s=ages,
        original_obstacle_stamp_s=stamp,original_obstacle_age_s=source_age,
        shadow_decision_stamp_s=shadow.get('decision_stamp_s'),
        shadow_state=shadow.get('state'),shadow_reason=shadow.get('reason'),
        gate_state=gate.get('state'),gate_reason=gate.get('reason'),
        selected_target_speed_kmh=gate.get('selected_target_speed_kmh'),
        stop_latched=gate.get('stop_latched'),
        latch_visibility='PUBLISHED' if 'stop_latched' in gate else 'NOT_EXPOSED_BY_RUNNING_GATE',
        obstacle_status=shadow.get('obstacle_status','UNKNOWN'),
        execution_status='EXECUTION_NOT_AUTHORIZED',actuation_enabled=False,
        occupancy_topic=occupancy_topic)


class SafetyInputMonitor(Node):
    def __init__(self):
        super().__init__('safety_input_monitor')
        self.declare_parameter('occupancy_topic','/perception/lane_occupancy')
        self.occupancy_topic=self.get_parameter('occupancy_topic').value
        self.samples={}
        self.pub=self.create_publisher(String,'/planning/safety_input_status',5)
        for key,topic,kind in [('lidar','/lidar/points',PointCloud2),('ego','/ego_vehicle_status',EgoVehicleStatus),
            ('odom','/localization/odometry',Odometry),('occupancy',self.occupancy_topic,String),
            ('shadow','/planning/avoidance_shadow',String),('gate','/planning/control_safety_status',String)]:
            self.create_subscription(kind,topic,lambda msg,k=key:self.receive(k,msg),qos_profile_sensor_data)
        self.create_timer(.5,self.tick)

    def receive(self,key,msg):
        try:
            data=json.loads(msg.data) if isinstance(msg,String) else dict(
                stamp_s=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,frame_id=msg.header.frame_id)
            if not isinstance(data,dict):raise ValueError('OBJECT_REQUIRED')
            self.samples[key]=(time.monotonic(),data)
        except (ValueError,TypeError):self.samples.pop(key,None)

    def tick(self):
        owners={topic:[e.node_name for e in self.get_publishers_info_by_topic(topic)] for topic in
            ('/planning/target_speed','/ctrl_cmd','/planning/avoidance_shadow',self.occupancy_topic)}
        result=snapshot(self.get_clock().now().nanoseconds/1e9,time.monotonic(),self.samples,owners,self.occupancy_topic)
        self.pub.publish(String(data=json.dumps(result,allow_nan=False)))


def main(args=None):
    rclpy.init(args=args);node=SafetyInputMonitor()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:node.destroy_node();rclpy.try_shutdown()

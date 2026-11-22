"""Read existing lane/occupancy JSON; publish one diagnostic, no sensor driver."""
import json
import time

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.lane_geometry import LaneGeometry
from edgenode_planning.lane_policy import map_fingerprint
from edgenode_planning.adjacent_occupancy import AdjacentOccupancyAnalyzer,load_corridor_evidence
from .lane_maneuver_shadow import connect
from .lidar_visibility import in_sensor_view
from .apf_shadow import inside_polygon
from .apf_simple_evidence import load_simple_evidence,runtime_evidence_errors


class AdjacentLaneOccupancyNode(Node):
    def __init__(self):
        super().__init__('adjacent_lane_occupancy_diagnostics')
        for name,value in dict(map_dir='/workspace/local_data/kcity_mgeo',
                lane_structure_topic='/planning/lane_structure',occupancy_topic='/perception/lane_occupancy',
                output_topic='/planning/adjacent_lane_occupancy',corridor_evidence_path='',lidar_qualification_path='').items():
            self.declare_parameter(name,value,ParameterDescriptor(read_only=True))
        output=self.p('output_topic')
        if output in ('/ctrl_cmd','/planning/target_speed','/planning/target_error','/planning/local_path','/planning/global_path'):
            raise ValueError('DIAGNOSTIC_OUTPUT_TOPIC_REQUIRED')
        planner=DijkstraPlanner(self.p('map_dir'));valid={v['link_id'] for edges in planner.graph.values() for v in edges}
        geometry=LaneGeometry(planner.links_by_id,valid)
        identity=map_fingerprint(self.p('map_dir'))
        qualification,qualification_errors=load_simple_evidence(self.p('lidar_qualification_path'))
        evidence,evidence_errors=load_corridor_evidence(self.p('corridor_evidence_path'),identity['digest'],qualification)
        self.core=AdjacentOccupancyAnalyzer(geometry,identity['digest'],identity['files']['link_set.json'],evidence,qualification,
            connector=connect,sensor_view=in_sensor_view,inside_polygon=inside_polygon,
            qualification_errors=qualification_errors+evidence_errors)
        self.qualification=qualification
        self.inputs={};self.receipts={};self.last_now=None
        self.pub=self.create_publisher(String,output,5)
        for key,param in (('lane','lane_structure_topic'),('occupancy','occupancy_topic')):
            self.create_subscription(String,self.p(param),lambda msg,k=key:self.receive(k,msg),qos_profile_sensor_data)
        self.create_timer(.1,self.tick)

    def p(self,key):return self.get_parameter(key).value

    def receive(self,key,msg):
        self.inputs.pop(key,None);self.receipts.pop(key,None)
        try:
            value=json.loads(msg.data,parse_constant=lambda _:(_ for _ in ()).throw(ValueError('NONFINITE_JSON')))
            if not isinstance(value,dict):raise ValueError('OBJECT_REQUIRED')
            self.inputs[key]=value;self.receipts[key]=time.monotonic()
        except (ValueError,TypeError):pass

    def tick(self):
        now=self.get_clock().now().nanoseconds*1e-9;wall=time.monotonic()
        if self.last_now is not None and now<self.last_now:self.inputs.clear();self.receipts.clear()
        self.last_now=now
        exclusive=all(self.count_publishers(self.p(k))==1 for k in ('lane_structure_topic','occupancy_topic'))
        ages={k:None if k not in self.receipts else wall-self.receipts[k] for k in ('lane','occupancy')}
        extra=runtime_evidence_errors(self.qualification,now)
        old=self.core.qualification_errors
        try:
            self.core.qualification_errors=old+extra
            result=self.core.evaluate(self.inputs.get('lane',{}),self.inputs.get('occupancy',{}),now,
                lane_receive_age=ages['lane'],occupancy_receive_age=ages['occupancy'],source_exclusive=exclusive)
        except Exception as exc:
            result=self.core.evaluate({}, {},now)
            for row in result['candidates']:row['reason'].append('DIAGNOSTIC_ERROR:'+type(exc).__name__)
        finally:self.core.qualification_errors=old
        finish=self.get_clock().now().nanoseconds*1e-9
        source=self.inputs.get('occupancy',{}).get('stamp_s')
        expired=runtime_evidence_errors(self.qualification,finish)
        evidence=getattr(self.core,'evidence',{})
        if isinstance(evidence,dict) and evidence and not evidence['valid_from_s']<=finish<=evidence['valid_until_s']:
            expired.append('CORRIDOR_EVIDENCE_EXPIRED_BEFORE_PUBLICATION')
        if time.monotonic()-wall>AdjacentOccupancyAnalyzer.PROCESSING_BUDGET_S or not isinstance(source,(int,float)) or not 0<=finish-source<=.5 or expired:
            for row in result['candidates']:
                row.update(occupied_status='UNKNOWN',corridor_status='UNKNOWN',review_action='STOP')
                if isinstance(row.get('observed_range'),dict):row['observed_range'].update(fully_observed=False,status='EXPIRED_SCOPE')
                row['reason'].append('PROCESSING_OR_SOURCE_EXPIRED')
                row['reason'].extend(expired)
        if isinstance(source,(int,float)):
            for row in result['candidates']:row['observation_age']=finish-source if 0<source<=finish else None
        result['generated_stamp_s']=finish
        result['input_topics']=dict(lane=self.p('lane_structure_topic'),occupancy=self.p('occupancy_topic'))
        result['input_source_exclusive']=exclusive
        self.pub.publish(String(data=json.dumps(result,allow_nan=False)))


def main(args=None):
    rclpy.init(args=args);node=AdjacentLaneOccupancyNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()

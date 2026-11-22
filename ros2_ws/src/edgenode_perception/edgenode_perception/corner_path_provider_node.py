"""Qualified corner-path offers. No local-path or actuator publisher.

Reuses measured sensor certificate, exact-stamp native occupancy, and optical
visibility. Missing real road/vehicle/observation evidence publishes UNKNOWN.
"""
import concurrent.futures
import json
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterType, ParameterDescriptor
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Path
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory
from pathlib import Path as FilePath

from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.route_reconstruction import RouteReconstructor
from edgenode_planning.right_turn_intersection import RightTurnIntersectionContext
from edgenode_planning.corner_speed_planner import CornerSpeedPlanner
from edgenode_planning.local_path_planner import LocalPathPlanner
from edgenode_planning.global_path_signal import route_key
from edgenode_planning.temporary_corner_path import (
    number,load_corner_road,evidence_current,generate_corner_reference,assess_corner_space)
from .lane_maneuver_context import LaneMapContext
from .apf_simple_evidence import load_simple_evidence,runtime_evidence_errors
from .lidar_visibility import in_sensor_view


PLAN_PARAMS=['cruise_speed_kmh','max_drive_speed_kmh','corner_wheelbase_m','corner_steering_limit_rad',
    'corner_lateral_accel_mps2','corner_deceleration_mps2','corner_preview_distance_m','corner_response_time_sec',
    'corner_braking_buffer_m','corner_sample_spacing_m','corner_curvature_epsilon','corner_curvature_median_window_m',
    'corner_curvature_support_m','corner_curve_activation_curvature','corner_curve_full_curvature',
    'corner_steering_persistence_m','corner_curvature_outlier_deviation_m']
CONTROL_PARAMS=['wheelbase_m','max_wheel_angle_rad','max_front_steer_normalized',
    'lookahead_distance_m','lookahead_min_m','lookahead_max_m','lookahead_preview_time_sec','command_timeout_sec']


def make_model(p):
    limit=math.tan(p['corner_steering_limit_rad'])/p['corner_wheelbase_m']
    return CornerSpeedPlanner(lateral_accel=p['corner_lateral_accel_mps2'],decel=p['corner_deceleration_mps2'],
        preview=p['corner_preview_distance_m'],response_time=p['corner_response_time_sec'],
        buffer=p['corner_braking_buffer_m'],spacing=p['corner_sample_spacing_m'],
        curvature_epsilon=p['corner_curvature_epsilon'],max_path_curvature=limit,velocity_response_envelope=True,
        curvature_median_window_m=p['corner_curvature_median_window_m'],curvature_support_m=p['corner_curvature_support_m'],
        curve_activation_curvature=p['corner_curve_activation_curvature'],curve_full_curvature=p['corner_curve_full_curvature'],
        steering_persistence_m=p['corner_steering_persistence_m'],curvature_outlier_deviation_m=p['corner_curvature_outlier_deviation_m'])


class CornerPathProvider(Node):
    def __init__(self):
        super().__init__('corner_path_provider')
        for key,value in [('map_dir','/workspace/local_data/kcity_mgeo'),('qualification_file',''),
                ('road_evidence_file',''),('occupancy_topic','/perception/lane_occupancy'),
                ('occupancy_owner','/lane_occupancy_node')]:
            self.declare_parameter(key,value,ParameterDescriptor(read_only=True))
        self.samples={};self.params={};self.futures={};self.last_query=0.
        self.pool=concurrent.futures.ThreadPoolExecutor(max_workers=1)
        self.job=None;self.proposal=None;self.job_key=None;self.failed_key=None;self.error='WAITING_FOR_INPUTS'
        self.map=DijkstraPlanner(self.p('map_dir'));self.recover=RouteReconstructor(self.map)
        config=FilePath(get_package_share_directory('edgenode_planning'))/'config'
        self.scope=RightTurnIntersectionContext.from_files(config/'right_turn_signal_inventory.kcity.json',
            config/'traffic_light_associations.kcity.json',self.map.links_by_id,self.map.nodes_by_id)
        self.q,self.q_errors=load_simple_evidence(self.p('qualification_file'))
        try:
            self.map_hash=LaneMapContext(self.p('map_dir')).map_hash
        except (OSError,ValueError,KeyError):
            self.map_hash=None
        self.road,self.road_errors=load_corner_road(self.p('road_evidence_file'),self.map_hash,self.q)
        self.pub=self.create_publisher(String,'/planning/corner_path_offer',10)
        self.create_subscription(Path,'/planning/global_path',lambda m:self.receive('global',m),10)
        self.create_subscription(String,'/planning/speed_diagnostics',lambda m:self.receive('planning',m),10)
        self.create_subscription(String,self.p('occupancy_topic'),lambda m:self.receive('occupancy',m),qos_profile_sensor_data)
        self.clients={'planning':self.create_client(GetParameters,'/planning_node/get_parameters'),
                      'control':self.create_client(GetParameters,'/control_node/get_parameters')}
        self.timer=self.create_timer(.1,self.tick)

    def p(self,key):return self.get_parameter(key).value

    def receive(self,name,msg):
        try:
            if name=='global':
                data=dict(points=[[p.pose.position.x,p.pose.position.y,p.pose.position.z] for p in msg.poses],
                    stamp_s=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9)
                if msg.header.frame_id!='map':raise ValueError('GLOBAL_FRAME')
            else:
                def unique(items):
                    d={}
                    for k,v in items:
                        if k in d:raise ValueError('DUPLICATE_KEY')
                        d[k]=v
                    return d
                data=json.loads(msg.data,object_pairs_hook=unique)
                json.dumps(data,allow_nan=False)
                if not isinstance(data,dict):raise ValueError('INPUT_OBJECT_REQUIRED')
            self.samples[name]=(data,time.monotonic())
        except (ValueError,TypeError,AttributeError,RecursionError):
            self.samples.pop(name,None)

    def exclusive(self,topic,expected):
        pubs=self.get_publishers_info_by_topic(topic)
        return len(pubs)==1 and pubs[0].node_namespace.rstrip('/')+'/'+pubs[0].node_name==expected

    def query(self,now):
        if now-self.last_query<.2:return
        self.last_query=now
        for key,client in self.clients.items():
            if self.futures.get(key) is not None and not self.futures[key].done():continue
            names=PLAN_PARAMS if key=='planning' else CONTROL_PARAMS
            if not client.service_is_ready():continue
            f=client.call_async(GetParameters.Request(names=names));self.futures[key]=f
            def done(f,key=key,names=names):
                try:
                    self.params[key]=(dict(zip(names,[v.double_value if v.type==ParameterType.PARAMETER_DOUBLE
                        else v.integer_value if v.type==ParameterType.PARAMETER_INTEGER else None for v in f.result().values])),time.monotonic())
                except (ValueError,TypeError,AttributeError):self.params.pop(key,None)
            f.add_done_callback(done)

    def tick(self):
        now=self.get_clock().now().nanoseconds/1e9;wall=time.monotonic();self.query(wall)
        out=dict(schema=1,policy='SAME_LANE_CORNER_V1',stamp_s=now,valid_until_s=now+.2,
            status='PATH_UNKNOWN',reason=self.error,clearance_qualified=False,sensor_stamp_s=None,candidate=None)
        try:
            if self.q_errors or self.road_errors:
                raise ValueError(';'.join(self.q_errors+self.road_errors))
            errors=runtime_evidence_errors(self.q,now)
            if errors or not evidence_current(self.road,now):
                raise ValueError(';'.join(errors+['CORNER_ROAD_EVIDENCE_NOT_CURRENT']))
            for key in ('global','planning','occupancy'):
                if key not in self.samples or not 0<=wall-self.samples[key][1]<=.5:
                    raise ValueError('CORNER_'+key.upper()+'_INPUT_MISSING_OR_STALE')
            if not (self.exclusive('/planning/global_path','/planning_node')
                    and self.exclusive('/planning/speed_diagnostics','/planning_node')
                    and self.exclusive(self.p('occupancy_topic'),self.p('occupancy_owner'))):
                raise ValueError('CORNER_INPUT_OWNER_NOT_UNIQUE')
            for key in ('planning','control'):
                if key not in self.params or not 0<=wall-self.params[key][1]<=.5:
                    raise ValueError('CORNER_CURRENT_'+key.upper()+'_PARAMETERS_UNAVAILABLE')
            nodes=[ns.rstrip('/')+'/'+name for name,ns in self.get_node_names_and_namespaces()]
            if nodes.count('/control_node')!=1:raise ValueError('CORNER_CONTROL_OWNER_NOT_UNIQUE')
            p,c=self.params['planning'][0],self.params['control'][0]
            if (any(not number(v) or v<0 for v in [*p.values(),*c.values()])
                    or p['cruise_speed_kmh']!=20. or p['max_drive_speed_kmh']!=20.
                    or abs(p['corner_wheelbase_m']-c['wheelbase_m'])>1e-6
                    or abs(c['wheelbase_m']-self.q['vehicle']['wheelbase_m'])>1e-6
                    or not 0<c['max_front_steer_normalized']<=1
                    or not 0<p['corner_steering_limit_rad']<=c['max_wheel_angle_rad']*c['max_front_steer_normalized']):
                raise ValueError('CORNER_PLANNING_CONTROL_OR_MEASURED_GEOMETRY_MISMATCH')
            data=self.samples['planning'][0];g=self.samples['global'][0];packet=self.samples['occupancy'][0]
            stamp=data['stamp_ns']/1e9
            if not 0<stamp<=now<=stamp+.5 or not 0<g['stamp_s']<=now<=g['stamp_s']+.5:
                raise ValueError('CORNER_PLANNING_SOURCE_STALE')
            recovered=self.recover.recover(g['points'])
            if recovered['status']!='EXACT_UNIQUE':raise ValueError('CORNER_ORDERED_ROUTE_UNAVAILABLE')
            route=dict(points=g['points'],link_ids=recovered['link_ids'])
            identity=route_key(route['points']);progress=data['progress_arc_m'];pose=data['vehicle_pose_map']
            if not all(number(v) for v in [progress,*pose]):raise ValueError('CORNER_POSE_UNKNOWN')
            if self.proposal and (self.proposal['route_id'],self.proposal['global_xyz_hash'])!=identity:
                self.proposal=None;self.failed_key=None
            model=make_model(p)
            if self.job is not None and self.job.done():
                try:self.proposal=self.job.result();self.failed_key=None
                except (ValueError,KeyError,TypeError,RuntimeError,AttributeError,IndexError) as exc:
                    self.error=str(exc);self.failed_key=self.job_key
                self.job=None
            if self.proposal is None:
                if self.scope.evaluate(route,dict(direction='UNKNOWN'),progress_m=progress)['status']!='UNSIGNALIZED':
                    raise ValueError('CORNER_CURRENT_LINK_NOT_ORDINARY')
                local=LocalPathPlanner().extract(route['points'],*pose[:2],horizon_m=20.)
                if local is None:raise ValueError('CORNER_RAW_PROJECTION_UNAVAILABLE')
                raw=model.plan(route['points'],progress,local['points'],20.)
                if raw is None or not raw['steering_infeasible_ahead']:raise ValueError('NO_STEERING_REPAIR_NEEDED')
                key=(identity,raw['first_steering_infeasible']['point_xy'].__repr__(),int(progress))
                if self.failed_key==key:raise ValueError(self.error)
                if self.job is None:
                    upper=min(20./3.6,self.q['max_ego_speed_mps'])
                    lookahead=max(c['lookahead_distance_m'],c['lookahead_min_m'],min(c['lookahead_max_m'],upper*c['lookahead_preview_time_sec']))
                    # Current observed ego speed is independently checked by the certificate/occupancy.
                    speed=packet.get('odometry_alignment',{}).get('ego_speed_mps')
                    if not number(speed) or not 0<=speed<=self.q['max_ego_speed_mps']:
                        raise ValueError('CORNER_EGO_SPEED_UNQUALIFIED')
                    def build():
                        r=generate_corner_reference(route,progress,raw,self.map.links_by_id,self.map.nodes_by_id,
                            self.scope,self.road,self.q,lookahead_m=lookahead,speed_mps=speed,
                            curvature_limit=model.max_path_curvature)
                        r['control_parameters']=dict(c);r['switch_lookahead_m']=lookahead
                        r['qualified_speed_bound_kmh']=min(20.,self.q['max_ego_speed_mps']*3.6)
                        r['approach_decel_mps2']=min(p['corner_deceleration_mps2'],self.q['decel_mps2'])
                        r['approach_response_sec']=max(p['corner_response_time_sec'],self.q['latency_s'])
                        r['approach_buffer_m']=p['corner_braking_buffer_m']+2*p['corner_sample_spacing_m']
                        return r
                    self.job_key=key;self.job=self.pool.submit(build)
                raise ValueError('CORNER_GEOMETRY_GENERATION_PENDING')
            plan=self.proposal
            if (plan['route_id'],plan['global_xyz_hash'])!=identity:
                self.proposal=None;raise ValueError('CORNER_ROUTE_CHANGED_REBUILD_REQUIRED')
            if model.max_path_curvature+1e-9<plan['curvature_limit'] or c!=plan['control_parameters']:
                raise ValueError('CORNER_ACTUATOR_CONFIGURATION_CHANGED')
            out['candidate']=plan
            d=max(0.,plan['original_entry_arc_m']-progress-plan['approach_buffer_m'])
            curve=plan['speed_cap_kmh']/3.6;response=plan['approach_decel_mps2']*plan['approach_response_sec']
            allowed=max(curve,math.sqrt(response*response+curve*curve+2*plan['approach_decel_mps2']*d)-response)
            measured_speed=packet.get('odometry_alignment',{}).get('ego_speed_mps')
            if not number(measured_speed) or measured_speed>allowed:
                raise ValueError('CORNER_APPROACH_BRAKING_NOT_ESTABLISHED')
            if progress>=plan['original_return_arc_m'] and not data.get('corner_path',{}).get('active'):
                self.proposal=None
                raise ValueError('CORNER_RETURN_COMPLETE')
            if progress>=plan['original_entry_arc_m'] and not data.get('corner_path',{}).get('active'):
                self.proposal=None
                raise ValueError('CORNER_ENTRY_PASSED_REBUILD_REQUIRED')
            safety=assess_corner_space(plan,packet,self.road,self.q,now,wall-self.samples['occupancy'][1],
                sensor_view=in_sensor_view,speed_bound_mps=plan['qualified_speed_bound_kmh']/3.6)
            out.update(safety,sensor_stamp_s=packet['stamp_s'])
            if progress>plan['original_return_arc_m']+2. and data.get('corner_path',{}).get('completed'):
                self.proposal=None
        except (ValueError,KeyError,TypeError,IndexError,OverflowError,RuntimeError,AttributeError) as exc:
            out.update(status='PATH_UNKNOWN',reason=str(exc),clearance_qualified=False)
            self.error=str(exc)
        self.pub.publish(String(data=json.dumps(out,allow_nan=False)))

    def destroy_node(self):
        self.pool.shutdown(wait=False,cancel_futures=True)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args);node=CornerPathProvider()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()

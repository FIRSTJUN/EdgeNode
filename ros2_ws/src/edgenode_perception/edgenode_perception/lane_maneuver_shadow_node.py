"""Independent read-only subscriber; publishers are visualization/status only."""
import json
import math
import time
from pathlib import Path as FilePath
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult
from nav_msgs.msg import Path,Odometry
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped,Point
from visualization_msgs.msg import Marker,MarkerArray
from .lane_maneuver_context import LaneMapContext,project_boundaries,project_lane_candidates,fresh
from .lane_maneuver_shadow import LaneManeuverPolicy

PREFIX='/shadow/lane_maneuver'


class LaneManeuverShadowNode(Node):
    def __init__(self,**kwargs):
        super().__init__('lane_maneuver_shadow',**kwargs)
        for key,value in dict(enabled=False,map_dir='',evidence_path='',camera_calibration_path='',record_dir='').items():self.declare_parameter(key,value)
        self.add_on_set_parameters_callback(lambda ps:SetParametersResult(successful=all(p.name=='enabled' and isinstance(p.value,bool) for p in ps),reason='Only enabled may change; evidence/configuration locked'))
        self.policy=LaneManeuverPolicy();self.data={};self.received={};self.counts={};self.errors={};self.map_context=None
        self.evidence={};self.calibration={};self.last_result=None;self.record=None
        try:self.map_context=LaneMapContext(self.get_parameter('map_dir').value)
        except (OSError,ValueError,KeyError) as exc:self.errors['map']=str(exc)
        for key,param in [('evidence','evidence_path'),('calibration','camera_calibration_path')]:
            name=self.get_parameter(param).value
            if name:
                try:
                    obj=json.loads(FilePath(name).read_text(),parse_constant=lambda x:(_ for _ in ()).throw(ValueError('NONFINITE_EVIDENCE_JSON')))
                    # Synthetic or nominal files cannot unlock the live adapter.
                    if obj.get('provenance')!='REAL_REVIEWED':raise ValueError('REAL_REVIEWED_PROVENANCE_REQUIRED')
                    setattr(self,key,obj)
                except (OSError,ValueError,TypeError) as exc:self.errors[key]=str(exc)
        record=self.get_parameter('record_dir').value
        if record:
            root=FilePath(record);root.mkdir(parents=True,exist_ok=False)
            self.record=(root/'frames.jsonl').open('w')
        self.paths={name:self.create_publisher(Path,PREFIX+'/'+name,3) for name in ['reference','selected','candidate_left','candidate_right','adjacent_follow','lane_return']}
        self.status=self.create_publisher(String,PREFIX+'/status',10)
        self.markers=self.create_publisher(MarkerArray,PREFIX+'/markers',3)
        for key,kind,topic in [('odom',Odometry,'/localization/odometry'),('local_path',Path,'/planning/local_path'),('global_path',Path,'/planning/global_path'),('lane',String,'/perception/lane_geometry'),('fusion',String,'/perception/pedestrian_fusion_diagnostics'),('occupancy',String,PREFIX+'/occupancy')]:
            self.create_subscription(kind,topic,lambda m,k=key:self.receive(k,m),qos_profile_sensor_data if key=='odom' else 5)
        self.create_timer(.1,self.tick)

    def receive(self,key,msg):
        self.counts[key]=self.counts.get(key,0)+1
        try:
            if key in ('lane','fusion','occupancy'):
                if len(msg.data)>2*1024*1024:raise ValueError('MESSAGE_BUDGET')
                data=json.loads(msg.data,parse_constant=lambda x:(_ for _ in ()).throw(ValueError('NONFINITE_JSON')))
                if not isinstance(data,dict):raise ValueError('JSON_OBJECT_REQUIRED')
                if key=='occupancy':
                    provenance=data.get('provenance')
                    if provenance!='REAL_REVIEWED' and not (provenance=='REAL_SENSOR_UNVERIFIED' and data.get('verified') is False):
                        raise ValueError('OCCUPANCY_PROVENANCE_UNVERIFIED')
            else:data=msg
            self.data[key]=data;self.received[key]=time.monotonic();self.errors.pop(key,None)
        except (ValueError,TypeError) as exc:
            self.data.pop(key,None);self.received.pop(key,None);self.errors[key]=str(exc)

    @staticmethod
    def stamp(msg):return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

    def frame(self,require_lane_context=True):
        now=self.get_clock().now().nanoseconds*1e-9
        f=dict(now=now,provenance='REAL_KCITY_LIVE',frame_id='map',ego=[0.,0.,0.],speed_mps=0.,local_path=[],global_path=[],stamps={},receive_fresh={},lane=self.data.get('lane',{}),fusion=self.data.get('fusion',{}),occupancy=self.data.get('occupancy',{}),evidence=self.evidence,map_hash=self.map_context.map_hash if self.map_context else '',context=dict(status='UNKNOWN',reasons=['MAP_UNAVAILABLE']),projection=dict(status='UNCALIBRATED',reason='CALIBRATION_MISSING'))
        for key,received in self.received.items():f['receive_fresh'][key]=0<=time.monotonic()-received<=.5
        for key in ('local_path','global_path','odom'):
            msg=self.data.get(key)
            if msg is None:continue
            f['stamps'][key]=self.stamp(msg)
            if msg.header.frame_id!='map':raise ValueError(key.upper()+'_FRAME_MISMATCH')
            if key=='odom':
                p=msg.pose.pose;q=p.orientation;norm=sum(x*x for x in [q.x,q.y,q.z,q.w])
                if msg.child_frame_id!='base_link' or not math.isfinite(norm) or abs(norm-1)>.01:raise ValueError('ODOMETRY_POSE_INVALID')
                f['ego']=[p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
                v=msg.twist.twist.linear;f['speed_mps']=math.hypot(v.x,v.y)
                if not all(math.isfinite(x) for x in f['ego']+[f['speed_mps']]):raise ValueError('NONFINITE_ODOMETRY')
            else:
                if len(msg.poses)>10000:raise ValueError('PATH_BUDGET')
                points=[[p.pose.position.x,p.pose.position.y] for p in msg.poses]
                if not all(math.isfinite(v) for xy in points for v in xy):raise ValueError('NONFINITE_PATH')
                f[key]=points
        f['stamps'].update(lane=f['lane'].get('source_stamp_s'),fusion=f['fusion'].get('stamp_s'),occupancy=f['occupancy'].get('stamp_s'))
        if not require_lane_context:return f
        # Plane estimated by fusion is a candidate until separately evidenced.
        plane=dict(f['fusion'].get('ground_plane',{}),stamp_s=f['stamps']['fusion'],verified=False)
        if f['occupancy'].get('ground_plane'):plane=f['occupancy']['ground_plane']
        pose_fresh=fresh(f['stamps'].get('odom'),now) and f['receive_fresh'].get('odom',False)
        f['projection']=project_boundaries(f['lane'],self.calibration,plane,f['ego'],now) if pose_fresh else dict(status='UNCALIBRATED',reason='POSE_STALE_OR_MISSING')
        # Recompute any additional lane hypotheses from pixel observations.
        # Never trust preprojected coordinates supplied in a lane JSON message.
        f['lane']=dict(f['lane'],adjacent_projections={})
        for side,observation in f['lane'].get('adjacent_observations',{}).items():
            if not pose_fresh or side not in ('left','right') or observation.get('confidence',0)<.6:continue
            pixel_hypothesis=dict(f['lane'],left=observation.get('left'),right=observation.get('right'))
            projected=project_boundaries(pixel_hypothesis,self.calibration,plane,f['ego'],now)
            projected['stamp_s']=f['stamps']['lane']
            f['lane']['adjacent_projections'][side]=projected
        if self.map_context and pose_fresh:
            f['context']=self.map_context.resolve(f['ego'],f['lane'],f['projection'],self.evidence,now)
            if f['context']['status']=='VERIFIED':
                candidates=project_lane_candidates(f['lane'],self.calibration,plane,f['ego'],now)
                extra=self.map_context.associate_adjacent_candidates(f['context'],candidates,self.evidence,f['stamps']['lane'])
                f['lane']['adjacent_projections'].update(extra)
                f['context']=self.map_context.resolve(f['ego'],f['lane'],f['projection'],self.evidence,now)
        return f

    def path_message(self,points,stamp):
        msg=Path();msg.header.frame_id='map';msg.header.stamp=stamp
        for i,xy in enumerate(points):
            p=PoseStamped();p.header=msg.header;p.pose.position.x=float(xy[0]);p.pose.position.y=float(xy[1])
            a,b=points[max(0,i-1)],points[min(len(points)-1,i+1)];yaw=math.atan2(b[1]-a[1],b[0]-a[0])
            p.pose.orientation.z=math.sin(yaw/2);p.pose.orientation.w=math.cos(yaw/2);msg.poses.append(p)
        return msg

    def tick(self):
        enabled=self.get_parameter('enabled').value
        if not enabled and self.last_result is None:return
        started=time.monotonic();f=None
        try:
            f=self.frame();result=self.policy.evaluate(f) if enabled else self.policy.reject(f,['NODE_DISABLED'])
            # Never promote externally marked adjacent projections through this
            # adapter without a reviewed producer; default lane source lacks them.
        except Exception as exc:
            f=dict(now=self.get_clock().now().nanoseconds*1e-9,ego=[0.,0.,0.],provenance='REAL_KCITY_LIVE')
            result=self.policy.reject(f,['ADAPTER_INVALID_INPUT: '+str(exc)])
        publish_now=self.get_clock().now().nanoseconds*1e-9
        if result['selected_points'] and (publish_now-f['now']>.5 or any(not fresh(stamp,publish_now) for stamp in f.get('stamps',{}).values())):
            result=self.policy.reject(f,['EVALUATION_TIMEOUT_OR_INPUT_EXPIRED'])
        result.update(generated_stamp_s=publish_now,input_counts=dict(self.counts),adapter_errors=dict(self.errors),processing_ms=(time.monotonic()-started)*1000)
        stamp=self.get_clock().now().to_msg()
        paths={name:[] for name in self.paths}
        paths['reference']=(result.get('origin_snapshot') or {}).get('local_points',f.get('local_path',[]))
        paths['selected']=result['selected_points']
        for side in ('left','right'):paths['candidate_'+side]=result['candidates'].get(side,{}).get('points',[])
        if result['state']=='ADJACENT_LANE_FOLLOW':paths['adjacent_follow']=result['selected_points']
        if result['state']=='LANE_RETURN':paths['lane_return']=result['selected_points']
        for name,pub in self.paths.items():pub.publish(self.path_message(paths[name],stamp))
        marker=Marker();marker.header.frame_id='map';marker.header.stamp=stamp;marker.ns='shadow_lane_state';marker.id=0;marker.type=Marker.TEXT_VIEW_FACING;marker.action=Marker.ADD
        marker.pose.position.x=float(f['ego'][0]);marker.pose.position.y=float(f['ego'][1]);marker.pose.position.z=3.;marker.pose.orientation.w=1.;marker.scale.z=.8
        marker.color.r=1.;marker.color.g=.7;marker.color.a=1.
        context=result.get('lane_context',{});neighbors=context.get('neighbors',{})
        marker.text=f"SHADOW {result['state']}\ncurrent={result['current_lane_id']} target={result['target_lane_id']} origin={result['original_lane_id']}\nL={neighbors.get('left',{}).get('lane_id')} R={neighbors.get('right',{}).get('lane_id')}\n"+'; '.join(result['rejection_reasons'][:4])
        marker.lifetime.nanosec=500000000
        visualization=[marker]
        colors={'reference':(.6,.6,.6),'selected':(0.,1.,.3),'candidate_left':(1.,.7,0.),'candidate_right':(1.,.3,.2),'adjacent_follow':(0.,.5,1.),'lane_return':(1.,0.,.8)}
        for index,(name,points) in enumerate(paths.items(),1):
            line=Marker();line.header=marker.header;line.ns='shadow_paths';line.id=index
            line.type=Marker.LINE_STRIP;line.action=Marker.ADD if points else Marker.DELETE
            line.pose.orientation.w=1.;line.scale.x=.12;line.lifetime.nanosec=500000000
            line.color.r,line.color.g,line.color.b=colors[name];line.color.a=1.
            line.points=[Point(x=float(x),y=float(y),z=.1) for x,y in points]
            visualization.append(line)
        self.markers.publish(MarkerArray(markers=visualization))
        self.last_result=result
        self.status.publish(String(data=json.dumps(result,allow_nan=False)))
        if self.record:
            self.record.write(json.dumps(dict(frame=f,result=result),allow_nan=False)+'\n');self.record.flush()

    def destroy_node(self):
        if self.record:self.record.close();self.record=None
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args);node=LaneManeuverShadowNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()

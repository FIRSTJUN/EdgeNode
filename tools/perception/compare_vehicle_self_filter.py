#!/usr/bin/env python3
"""Hash-checked recorded comparison; diagnostic publishers only, no live filter."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
import yaml
from audit_lidar_occlusion import read_capture
from edgenode_perception.vehicle_self_filter import compare_body_filter, PROTECTED
from edgenode_perception.lane_occupancy import OccupancyMeasurements
from edgenode_planning.driving_path_safety import evaluate_driving_path

TOPIC='/diagnostics/vehicle_self_filter'


def compare(capture, raw, config, body):
    p=capture['packet'];s=capture['source'];matrix=np.asarray(p['matrix_base_from_lidar'])
    if capture['raw_metadata']['source_stamp_s'] != p['stamp_s']:
        raise ValueError('RAW_AND_PACKET_TIME_MISMATCH')
    mounts=[row for row in s.get('tf',[]) if row.get('target')=='base_link'
            and row.get('source','').lstrip('/')==p.get('lidar_frame','').lstrip('/')]
    if (len(mounts)!=1 or mounts[0].get('requested_stamp_s')!=p['stamp_s']
            or mounts[0].get('stamp_s')!=p['stamp_s']):
        raise ValueError('RECORDED_SOURCE_TIME_MOUNT_TF_REQUIRED')
    r=compare_body_filter(raw,matrix,config,source_stamp_s=p['stamp_s'],
        transform_stamp_s=mounts[0]['requested_stamp_s'],
        tf_status=p['tf_status'])
    base=r['points_base'];finite=np.isfinite(base).all(axis=1)
    result={k:v for k,v in r.items() if not isinstance(v,np.ndarray)}
    result.update(scope='RECORDED_UNQUALIFIED_BODY_FILTER_COMPARISON_NOT_LIVE_SAFETY',
        stamp_s=p['stamp_s'],raw_sha256=capture['raw_metadata']['raw_sha256'],
        config_sha256=hashlib.sha256(json.dumps(config,sort_keys=True).encode()).hexdigest(),
        original=None,diagnostic=None,near_voxels=[])
    clouds=[base[finite],base[finite & r['retained_mask']]]
    for name,points in zip(('original','diagnostic'),clouds):
        core=OccupancyMeasurements();error=None
        try:core.process(points,s['ego_map'],p['stamp_s'],sensor_transform=matrix)
        except ValueError as exc:error=str(exc)
        spatial=core.spatial_occupancy
        if spatial is None:
            result[name]=dict(status='PATH_UNKNOWN',reason=[error]);continue
        packet=dict(spatial,tf_status=p['tf_status'])
        # Frozen observation-time replay. This is NOT a new live timestamp.
        status=evaluate_driving_path(packet,s['local_points_xyz'],s['ego_map'],
            p['stamp_s']+.01,body=body,aligned=s['spatial_context_aligned'],
            receive_age_s=.01,speed_mps=s['ego_speed_kmh']/3.6,budget_s=.5)
        result[name]=dict(status=status['status'],reason=status['reason'],
            occupied_voxels=spatial['occupied_voxels'],
            intersecting_voxels=status['intersecting_voxels'],
            occupancy_count=len(spatial['occupied_voxels']),
            intersection_count=len(status['intersecting_voxels']),
            tracking_error=error,ground_plane=core.audit.get('ground_plane'))
    for cell in PROTECTED:
        selected=np.all(base>=cell*.35,axis=1)&np.all(base<(cell+1)*.35,axis=1)&finite
        result['near_voxels'].append(dict(cell=cell.tolist(),raw_returns=int(selected.sum()),
            diagnostic_removed=int((selected&r['removed_mask']).sum()),
            candidate_box_returns=int((selected&r['candidate_mask']).sum())))
    return result,r


def publish(result,arrays):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from sensor_msgs.msg import PointCloud2,PointField
    from std_msgs.msg import Header,String
    from visualization_msgs.msg import Marker,MarkerArray
    from geometry_msgs.msg import Point
    rclpy.init(args=[]);node=Node('vehicle_self_filter_recorded_comparison')
    until=time.monotonic()+1.5
    while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.05)
    names=['original_points','diagnostic_points','removed_candidate_points','markers','summary']
    if any(node.count_publishers(TOPIC+'/'+v) for v in names):
        node.destroy_node();rclpy.shutdown();raise RuntimeError('DIAGNOSTIC_TOPICS_ALREADY_OWNED')
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    header=Header(frame_id='base_link')
    header.stamp.sec,header.stamp.nanosec=divmod(round(result['stamp_s']*1e9),10**9)
    base=arrays['points_base'];finite=np.isfinite(base).all(axis=1);pubs=[]
    for name,mask in zip(names[:3],(finite,finite&arrays['retained_mask'],finite&arrays['removed_mask'])):
        points=np.asarray(base[mask],dtype='<f4')
        msg=PointCloud2(header=header,height=1,width=len(points),point_step=12,row_step=len(points)*12,
            is_bigendian=False,is_dense=True,data=points.tobytes(),
            fields=[PointField(name=n,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,n in enumerate('xyz')])
        pub=node.create_publisher(PointCloud2,TOPIC+'/'+name,qos);pub.publish(msg);pubs.append(pub)
    markers=MarkerArray()
    def add(name,kind,color):
        m=Marker(header=header,ns=name,id=len(markers.markers),type=kind,action=Marker.ADD)
        m.pose.orientation.w=1.;m.color.r,m.color.g,m.color.b,m.color.a=color
        markers.markers.append(m);return m
    for key,color,scale in [('original',(.6,.6,.6,.4),.35),('diagnostic',(0.,1.,1.,.8),.24)]:
        m=add(key+'_occupancy',Marker.CUBE_LIST,color);m.scale.x=m.scale.y=m.scale.z=scale
        m.points=[Point(x=float((x+.5)*.35),y=float((y+.5)*.35),z=float((z+.5)*.35))
                  for x,y,z in result[key].get('occupied_voxels',[])]
    m=add('four_UNKNOWN_cells_RETAINED',Marker.CUBE_LIST,(1.,0.,0.,1.));m.scale.x=m.scale.y=m.scale.z=.37
    m.points=[Point(x=float((x+.5)*.35),y=float((y+.5)*.35),z=float((z+.5)*.35)) for x,y,z in PROTECTED]
    m=add('candidate_body_NOT_verified',Marker.CUBE,(1.,.7,0.,.18))
    lo=np.array(result['box_lower_base_m']);hi=np.array(result['box_upper_base_m']);center=(lo+hi)/2
    m.pose.position=Point(x=float(center[0]),y=float(center[1]),z=float(center[2]))
    m.scale.x,m.scale.y,m.scale.z=map(float,hi-lo)
    m=add('RECORD_NOT_OPERATIONAL',Marker.TEXT_VIEW_FACING,(1.,1.,1.,1.));m.scale.z=.25
    m.pose.position.x=4.;m.pose.position.y=2.;m.pose.position.z=2.
    m.text=(f"RECORDED {result['stamp_s']:.3f} / NOT LIVE SAFETY\n"
            f"points {result['input_count']} -> {result['retained_count']} (trial only)\n"
            f"original {result['original']['status']} / diagnostic {result['diagnostic']['status']}\n"
            "red=four UNKNOWN retained / orange=unverified body / no operational removal")
    pub=node.create_publisher(MarkerArray,TOPIC+'/markers',qos);pub.publish(markers);pubs.append(pub)
    pub=node.create_publisher(String,TOPIC+'/summary',qos);pub.publish(String(data=json.dumps(result,allow_nan=False)));pubs.append(pub)
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:node.destroy_node();rclpy.try_shutdown()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--capture-dir',type=Path,required=True);p.add_argument('--config',type=Path,required=True)
    p.add_argument('--design',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--publish',action='store_true');args=p.parse_args()
    capture,raw=read_capture(args.capture_dir)
    config=yaml.safe_load(args.config.read_text());body=json.loads(args.design.read_text())['vehicle']
    result,arrays=compare(capture,raw,config,body)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2,allow_nan=False))
    print(json.dumps({k:v for k,v in result.items() if k not in ('original','diagnostic')},indent=2),flush=True)
    if args.publish:publish(result,arrays)


if __name__=='__main__':main()

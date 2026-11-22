#!/usr/bin/env python3
"""Read-only camera, CameraInfo and TF evidence. Never approves calibration."""
import argparse,json,math,time
from pathlib import Path
import cv2,numpy as np,rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo,CompressedImage
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer,TransformListener
from nav_msgs.msg import Odometry,Path as PathMessage
from sensor_msgs.msg import Imu


def main():
    p=argparse.ArgumentParser();p.add_argument('--seconds',type=float,default=5);p.add_argument('--output',required=True);a=p.parse_args()
    out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
    rclpy.init();node=rclpy.create_node('lane_bev_calibration_probe');buffer=Buffer();listener=TransformListener(buffer,node)
    images=[];infos=[];clocks=[];last_stamp=None;odometry=[];imu=[];paths=[]
    stamp_ns=lambda h:h.stamp.sec*10**9+h.stamp.nanosec
    def timing(m,destination):
        if not collecting:return
        destination.append(dict(stamp_ns=stamp_ns(m.header),frame_id=m.header.frame_id,
            receive_ros_ns=node.get_clock().now().nanoseconds))
    def image(m):
        nonlocal last_stamp
        if not collecting:return
        last_stamp=m.header.stamp
        im=cv2.imdecode(np.frombuffer(m.data,np.uint8),1)
        images.append(dict(stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,
                           frame_id=m.header.frame_id,shape=None if im is None else list(im.shape),
                           receive_ros_ns=node.get_clock().now().nanoseconds))
        if im is not None and len(images)==1:(out/'first_camera.jpg').write_bytes(bytes(m.data))
    def info(m):
        if not collecting:return
        infos.append(dict(width=m.width,height=m.height,k=list(m.k),d=list(m.d),r=list(m.r),p=list(m.p),
                          distortion_model=m.distortion_model,frame_id=m.header.frame_id,
                          stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec))
    node.create_subscription(CompressedImage,'/camera/image/compressed',image,qos_profile_sensor_data)
    node.create_subscription(CameraInfo,'/camera/image/compressed/info',info,qos_profile_sensor_data)
    node.create_subscription(Clock,'/clock',lambda m:clocks.append(m.clock.sec*10**9+m.clock.nanosec),qos_profile_sensor_data)
    node.create_subscription(Odometry,'/localization/odometry',lambda m:timing(m,odometry),qos_profile_sensor_data)
    node.create_subscription(Imu,'/Imu',lambda m:timing(m,imu),qos_profile_sensor_data)
    node.create_subscription(PathMessage,'/planning/local_path',lambda m:timing(m,paths),qos_profile_sensor_data)
    collecting=True;start=time.monotonic()
    while time.monotonic()-start<a.seconds:rclpy.spin_once(node,timeout_sec=.05)
    # Freeze the image target and let buffered TF catch up to that exact stamp.
    # This is not a latest-transform fallback and does not extend capture time.
    collecting=False;settle=time.monotonic()
    while time.monotonic()-settle<.15:rclpy.spin_once(node,timeout_sec=.01)
    frames=buffer.all_frames_as_yaml();transforms={}
    for frame in ('Camera-1','camera_optical_frame','Camera-1_optical'):
        try:
            t=buffer.lookup_transform('base_link',frame,Time.from_msg(last_stamp) if last_stamp else Time())
            q=t.transform.rotation;v=t.transform.translation
            sinp=2*(q.w*q.y-q.z*q.x)
            rpy=[math.atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y)),math.asin(max(-1,min(1,sinp))),math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
            transforms[frame]=dict(target='base_link',source=frame,translation_m=[v.x,v.y,v.z],quaternion_xyzw=[q.x,q.y,q.z,q.w],rpy_deg=[math.degrees(x) for x in rpy],lookup_at_image_stamp=last_stamp is not None)
        except Exception as exc:transforms[frame]=dict(status='UNAVAILABLE',reason=str(exc))
    tf_checks=[]
    for sample in images:
        entry=dict(image_stamp_ns=sample['stamp_ns'])
        for target,source in [('map','base_link'),('base_link','Camera-1')]:
            try:
                t=buffer.lookup_transform(target,source,Time(nanoseconds=sample['stamp_ns']))
                v=t.transform.translation;q=t.transform.rotation
                entry[target+'<-'+source]=dict(status='AVAILABLE',returned_stamp_ns=stamp_ns(t.header),
                    target=target,source=source,translation_m=[v.x,v.y,v.z],quaternion_xyzw=[q.x,q.y,q.z,q.w])
            except Exception as exc:entry[target+'<-'+source]=dict(status='UNAVAILABLE',reason=str(exc))
        tf_checks.append(entry)
    def stats(values):
        return None if not values else dict(count=len(values),min_ms=float(np.min(values))/1e6,
            median_ms=float(np.median(values))/1e6,p95_ms=float(np.percentile(values,95))/1e6,max_ms=float(np.max(values))/1e6)
    synchronization=dict(independent_capture_sync_verified=False,
        image_receive_minus_stamp=stats([s['receive_ros_ns']-s['stamp_ns'] for s in images]),
        nearest_odometry_stamp_abs_difference=stats([min(abs(s['stamp_ns']-o['stamp_ns']) for o in odometry) for s in images]) if odometry else None,
        nearest_imu_stamp_abs_difference=stats([min(abs(s['stamp_ns']-o['stamp_ns']) for o in imu) for s in images]) if imu else None,
        note='Nearest header stamps and TF interpolation availability do not prove synchronized sensor capture; no latest-TF fallback.')
    (out/'timing_samples.json').write_text(json.dumps(dict(images=images,odometry=odometry,imu=imu,paths=paths,tf_at_image_stamp=tf_checks),indent=2))
    report=dict(status='UNCALIBRATED',calibration_verified=False,camera_messages=len(images),camera_samples=images[:1]+images[-1:],
                camera_info_messages=len(infos),camera_info_sample=infos[-1] if infos else None,clock_messages=len(clocks),
                use_sim_time=node.get_parameter('use_sim_time').value,tf=transforms,tf_frames_yaml=frames,
                camera_info_invalid_count=sum(not (x['width']>0 and x['height']>0 and x['k'][0]>0 and x['k'][4]>0 and x['stamp_ns']>0) for x in infos),
                odometry_messages=len(odometry),imu_messages=len(imu),path_messages=len(paths),synchronization=synchronization,
                map_base_tf_at_image_available=sum(x['map<-base_link']['status']=='AVAILABLE' for x in tf_checks),
                existing_camera_observer_nodes=node.get_node_names().count('camera_reception_observer'),
                note='Camera-1 body frame and optical frame must not be conflated; translation z is relative to base_link, not independently measured road height.')
    (out/'evidence.json').write_text(json.dumps(report,indent=2));print(json.dumps({k:v for k,v in report.items() if k!='tf_frames_yaml'},indent=2))
    node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()

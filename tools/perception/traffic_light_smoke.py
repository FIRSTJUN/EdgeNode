#!/usr/bin/env python3
"""Capture one camera frame and infer offline; no control or parameter writes."""
import argparse,json,time,hashlib
from pathlib import Path
from types import SimpleNamespace
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from ultralytics import YOLO
import ultralytics,torch,cv2
from edgenode_perception.traffic_light_node import TrafficLightNode


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--camera-topic',default='/camera/image/compressed');p.add_argument('--model',default='/workspace/models/traffic_light_yolo/weights.pt');a=p.parse_args()
    if not Path(a.model).is_file():raise SystemExit('Local model file missing')
    rclpy.init();node=Node('edgenode_traffic_light_snapshot');frames=[]
    sub=node.create_subscription(CompressedImage,a.camera_topic,lambda msg:frames.append((msg,node.get_clock().now().nanoseconds)) if not frames else None,qos_profile_sensor_data)
    deadline=time.monotonic()+10
    while not frames and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.2)
    node.destroy_node();rclpy.shutdown()
    if not frames:raise SystemExit('No camera frame within 10s')
    a.output.mkdir(parents=True,exist_ok=False);msg,received=frames[0]
    model=YOLO(a.model);params=dict(image_size=640,confidence=.4,device='cpu',publish_debug=True)
    holder=SimpleNamespace(model=model,names=model.names,get_parameter=lambda n:SimpleNamespace(value=params[n]))
    benchmarks=[];last=None
    for i in range(5):
        result,debug=TrafficLightNode.infer(holder,msg,received);benchmarks.append(result['inference_ms']);last=result
    image=cv2.imdecode(__import__('numpy').frombuffer(msg.data,dtype='uint8'),cv2.IMREAD_COLOR)
    cv2.imwrite(str(a.output/'camera.jpg'),image)
    if debug:(a.output/'debug.jpg').write_bytes(bytes(debug.data))
    report=dict(model_sha256=hashlib.sha256(Path(a.model).read_bytes()).hexdigest(),classes=model.names,task=model.task,
        torch=torch.__version__,ultralytics=ultralytics.__version__,camera_topic=a.camera_topic,format=msg.format,
        frame=last,inference_ms=benchmarks,warm_mean_ms=sum(benchmarks[1:])/4,
        capture_source_age_ms=(received-last['source_stamp_ns'])/1e6,
        limitations='Single saved frame, CPU inference only. No route association or vehicle behavior verified.')
    (a.output/'smoke.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))


if __name__=='__main__':main()

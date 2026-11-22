#!/usr/bin/env python3
"""Read-only compressed debug subscriber. Save frames; GUI is optional."""
import argparse,time
from pathlib import Path
import cv2,numpy as np,rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--duration',type=float,default=30.);p.add_argument('--show',action='store_true');a=p.parse_args()
    if not 0<a.duration<=600:raise SystemExit('duration must be 0..600s')
    a.output.mkdir(parents=True,exist_ok=False);rclpy.init();node=Node('traffic_light_debug_viewer')
    last=[None,0.];saved=[0];last_save=[0.]
    def callback(msg):
        frame=cv2.imdecode(np.frombuffer(msg.data,dtype=np.uint8),cv2.IMREAD_COLOR)
        if frame is None:return
        last[:]=[frame,time.monotonic()]
        if time.monotonic()-last_save[0]>=1:
            cv2.imwrite(str(a.output/('%06d.jpg'%saved[0])),frame);saved[0]+=1;last_save[0]=time.monotonic()
    sub=node.create_subscription(CompressedImage,'/perception/traffic_light/debug/compressed',callback,10)
    deadline=time.monotonic()+a.duration
    try:
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            if a.show and last[0] is not None:
                frame=last[0].copy()
                if time.monotonic()-last[1]>.5:cv2.putText(frame,'STALE - not drive permission',(5,45),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,0,255),2)
                cv2.imshow('Traffic light evidence only',frame)
                if cv2.waitKey(1)&255==ord('q'):break
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node();rclpy.shutdown()
        if a.show:cv2.destroyAllWindows()
    print('Saved',saved[0],'frames to',a.output)


if __name__=='__main__':main()

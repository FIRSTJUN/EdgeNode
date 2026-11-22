#!/usr/bin/env python3
"""Click one original image pixel for a human-selected source landmark.

Interactive only when explicitly run by an operator. Never operates MORAI UI.
"""
import argparse
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
from ground_control_workflow import add_annotation


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--catalogue',required=True);ap.add_argument('--bundle',required=True)
    ap.add_argument('--labels',required=True);ap.add_argument('--landmark-id',required=True);ap.add_argument('--meaning',required=True)
    ap.add_argument('--reviewer',required=True);ap.add_argument('--pixel-sigma',type=float,required=True)
    ap.add_argument('--map-sigma',type=float,required=True);ap.add_argument('--reviewed',action='store_true');a=ap.parse_args()
    bundle=json.loads(Path(a.bundle).read_text());path=Path(a.bundle).parent/bundle['reference_image'];data=path.read_bytes()
    if hashlib.sha256(data).hexdigest()!=bundle['reference_image_sha256']:raise ValueError('REFERENCE_IMAGE_HASH_MISMATCH')
    image=cv2.imdecode(np.frombuffer(data,np.uint8),1)
    if image is None or [image.shape[1],image.shape[0]]!=bundle['image_size']:raise ValueError('REFERENCE_IMAGE_DIMENSIONS_MISMATCH')
    selected=[];window='Ground reference: left click, Enter save, Esc cancel'
    def click(event,x,y,flags,param):
        if event==cv2.EVENT_LBUTTONDOWN:selected[:]=[float(x),float(y)]
    cv2.namedWindow(window,cv2.WINDOW_AUTOSIZE);cv2.setMouseCallback(window,click)
    try:
        while True:
            view=image.copy()
            if selected:cv2.drawMarker(view,tuple(map(int,selected)),(0,0,255),cv2.MARKER_CROSS,14,1)
            cv2.imshow(window,view);key=cv2.waitKey(30)&255
            if cv2.getWindowProperty(window,cv2.WND_PROP_VISIBLE)<1:return
            if key==27:return
            if key in (10,13) and selected:break
    finally:cv2.destroyWindow(window)
    labels=add_annotation(json.loads(Path(a.catalogue).read_text()),bundle,json.loads(Path(a.labels).read_text()),
        a.landmark_id,selected,a.meaning,a.reviewer,a.pixel_sigma,a.map_sigma,a.reviewed)
    temp=Path(a.labels+'.tmp');temp.write_text(json.dumps(labels,indent=2,ensure_ascii=False));temp.replace(a.labels)


if __name__=='__main__':main()

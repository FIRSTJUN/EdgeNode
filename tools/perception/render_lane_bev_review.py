#!/usr/bin/env python3
"""Render current evidence with the existing gated BEV; never promotes settings."""
import argparse
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
from edgenode_perception.lane_pipeline import LanePipeline,KCITY


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--image',required=True);ap.add_argument('--image-frame',required=True)
    ap.add_argument('--calibration');ap.add_argument('--output',required=True);a=ap.parse_args()
    out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
    data=Path(a.image).read_bytes(); image=cv2.imdecode(np.frombuffer(data,np.uint8),1)
    pipe=LanePipeline(dict(KCITY,illumination_enabled=True,dynamic_roi_enabled=True,stabilization_enabled=True,
        bev_enabled=True,bev_debug_mosaic=True,lane_edlines_enabled=True,lane_geometry_validation_enabled=True,
        lane_reference_enabled=True,edlines_roi_only=True),calibration=a.calibration)
    # A single independent image cannot supply two-frame reference confirmation.
    report,_=pipe.process(image,False,frame_id=a.image_frame,source_image_sha256=hashlib.sha256(data).hexdigest())
    report['source_image_sha256']=hashlib.sha256(data).hexdigest()
    from edgenode_perception.lane_visualization import bev_panel
    bev,valid,state=pipe.bev.warp(image,a.image_frame,pipe.roi_polygon)
    panel=bev_panel(image,bev,valid,state,report,pipe.bev,a.image_frame,pipe.roi_polygon)
    cv2.imwrite(str(out/'camera_and_bev.jpg'),cv2.hconcat([image,panel]))
    (out/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False))
    summary=dict(calibration_verified=report['calibration_verified'],bev_status=report['bev_status'],
        ground_control_residuals=state.get('validation_ground_controls'),
        lane_width_m=report.get('lane_width_m'),virtual_boundary=report.get('lane_reference',{}).get('virtual_boundary'),
        source_image_sha256=report['source_image_sha256'],independent_image=True,actuation_enabled=False)
    (out/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False));print(json.dumps(summary,indent=2))


if __name__=='__main__':main()

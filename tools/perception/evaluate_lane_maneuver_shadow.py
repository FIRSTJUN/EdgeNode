#!/usr/bin/env python3
"""Separate synthetic pose-sequence artifacts from real image-only replays."""
import argparse,copy,hashlib,importlib.util,json
from pathlib import Path
import cv2
import numpy as np
from edgenode_perception.lane_maneuver_shadow import LaneManeuverPolicy
from edgenode_perception.lane_pipeline import LanePipeline

def main():
 p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--scene-manifest');a=p.parse_args();out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
 fixture_path=Path(__file__).resolve().parents[2]/'ros2_ws/src/edgenode_perception/test/lane_maneuver_fixtures.py'
 spec=importlib.util.spec_from_file_location('synthetic_fixtures',fixture_path);fixture=importlib.util.module_from_spec(spec);spec.loader.exec_module(fixture)
 policy=LaneManeuverPolicy();sequence=[]
 cases=[fixture.frame(100.,tracks=[]),fixture.frame(100.1),fixture.frame(100.2)]+[fixture.frame(t,25,4.5) for t in [101.,101.1,101.2]]+[fixture.frame(102.,38,4.5),fixture.frame(103.,50,4.5)]+[fixture.frame(t,80,0) for t in [104.,104.1,104.2]]
 for f in cases:sequence.append(dict(frame=f,result=policy.evaluate(f)))
 assert sequence[-1]['result']['state']=='NORMAL' and sequence[-1]['result'].get('completed_origin_snapshot')
 (out/'synthetic_sequence.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in sequence))
 canvas=np.full((640,1120,3),245,np.uint8)
 def point(xy):return (int(50+xy[0]*9),int(330-xy[1]*30))
 for y in [-2.2,2.2,6.7]:cv2.line(canvas,point([0,y]),point([110,y]),(190,190,190),1)
 for y in [0,4.5]:cv2.line(canvas,point([0,y]),point([110,y]),(140,140,140),1)
 colors={'LANE_CHANGE_OUT':(0,150,220),'ADJACENT_LANE_FOLLOW':(230,100,0),'LANE_RETURN':(220,0,180)}
 seen=set()
 for r in sequence:
  state=r['result']['state'];pts=r['result']['selected_points']
  if state in colors and state not in seen:
   cv2.polylines(canvas,[np.array([point(p) for p in pts],np.int32)],False,colors[state],3);seen.add(state)
 cv2.circle(canvas,point([35,0]),18,(0,0,220),-1)
 for i,text in enumerate(['SYNTHETIC POSE SEQUENCE ONLY - NOT MORAI DRIVING','orange: lane change out | blue: adjacent follow | purple: return','all approved=false / actuation_enabled=false', ' -> '.join(dict.fromkeys(r['result']['state'] for r in sequence))]):cv2.putText(canvas,text,(25,30+25*i),0,.55,(20,20,20),1)
 cv2.imwrite(str(out/'synthetic_paths.png'),canvas)
 scenes=[]
 if a.scene_manifest:
  files=json.loads(Path(a.scene_manifest).read_text())
  for i,name in enumerate(files):
   f=Path(name);data=f.read_bytes();im=cv2.imdecode(np.frombuffer(data,np.uint8),1);lane,debug=LanePipeline().process(im,True)
   # No fabricated synchronized pose, occupancy, calibration or track history.
   frame=dict(now=0.,provenance='REAL_SAVED_IMAGE_ONLY',ego=[0.,0.,0.],frame_id='map',stamps={},receive_fresh={},projection=dict(status='UNCALIBRATED'),lane=lane)
   r=LaneManeuverPolicy().evaluate(frame)
   scenes.append(dict(image_path=str(f),sha256=hashlib.sha256(data).hexdigest(),lane=lane,result=r))
   cv2.putText(debug,'IMAGE-ONLY MANEUVER: '+r['state'],(6,140),0,.5,(0,0,255),1);cv2.imwrite(str(out/f'real_scene_{i:02d}.jpg'),debug)
  (out/'real_scene_replay.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in scenes))
 summary=dict(synthetic=dict(source='SYNTHETIC_POSE_SEQUENCE_NOT_DYNAMICS_SIMULATION',states=[r['result']['state'] for r in sequence],completed_return=True,all_approved_false=all(not r['result']['approved'] for r in sequence)),real_saved_images=dict(source='REAL_IMAGE_ONLY_NO_SYNCHRONIZED_FUSION',frames=len(scenes),unknown=sum(r['result']['state']=='UNKNOWN' for r in scenes),maneuver_success_claimed=False))
 (out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
if __name__=='__main__':main()

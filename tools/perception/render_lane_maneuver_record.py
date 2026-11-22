#!/usr/bin/env python3
"""Offline metric path/status screenshot from live records; no simulator actions."""
import argparse,json,math
from pathlib import Path
import cv2
import numpy as np

def main():
 p=argparse.ArgumentParser();p.add_argument('--record',required=True);p.add_argument('--output',required=True);a=p.parse_args()
 rows=[json.loads(x) for x in Path(a.record).read_text().splitlines()];row=rows[-1];f=row['frame'];r=row['result'];ego=f['ego'];c,s=math.cos(ego[2]),math.sin(ego[2])
 canvas=np.full((720,1120,3),245,np.uint8)
 def point(p):
  dx,dy=p[0]-ego[0],p[1]-ego[1];forward=c*dx+s*dy;left=-s*dx+c*dy
  return int(550-18*left),int(650-10*forward)
 def line(points,color,width=2):
  if len(points)>1:cv2.polylines(canvas,[np.array([point(x) for x in points],np.int32)],False,color,width)
 for y in range(250,700,50):cv2.line(canvas,(150,y),(950,y),(215,215,215),1)
 line(f.get('local_path',[]),(130,130,130),3);line(r.get('selected_points',[]),(0,180,0),3)
 cv2.rectangle(canvas,(525,620),(575,679),(0,0,220),2)
 context=r.get('lane_context',{});lines=['REAL MORAI K-CITY: SHADOW RECORD',f"state={r['state']}  approved={r['approved']} actuation={r['actuation_enabled']}",f"map candidate={context.get('candidate_current_link_id')} verified lane={r['current_lane_id']}",f"target={r['target_lane_id']} projection={r['projection_status']}", 'gray: original local path | red box: stop candidate at ego; no command']
 for i,text in enumerate(lines):cv2.putText(canvas,text,(20,30+i*25),0,.55,(20,20,20),1)
 for i,reason in enumerate(r['rejection_reasons']):cv2.putText(canvas,reason,(20,170+i*19),0,.4,(20,20,180),1)
 cv2.imwrite(a.output,canvas)
if __name__=='__main__':main()

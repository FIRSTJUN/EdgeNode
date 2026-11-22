#!/usr/bin/env python3
"""Offline Pure Pursuit trial, no ROS publisher. No real dynamics approval."""
from collections import deque
import argparse
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from edgenode_control.pure_pursuit import PurePursuit
from edgenode_control.steering_command import to_morai_front_steer
from edgenode_planning.offline_avoidance import boxes
from edgenode_planning.avoidance_collision import rectangle_gaps


def evaluate(path, speed_kmh, dt=.02, delay_s=0.):
    points=path['points_xyz']; body=path['design_model']['vehicle']
    pursuit=PurePursuit(wheelbase_m=body['wheelbase_m'])
    x,y=points[0][:2];yaw=path['headings_rad'][0]
    speed=speed_kmh/3.6; rows=[]; commands=[]; reason='DURATION_LIMIT'
    pending=deque([0.]*math.ceil(delay_s/dt))
    total=sum(math.dist(a[:2],b[:2]) for a,b in zip(points,points[1:]))
    for i in range(math.ceil((total/speed+10)/dt)):
        result=pursuit.compute(points,x,y,yaw,2.5)
        if result is None:reason='PURSUIT_INVALID';break
        commands.append(to_morai_front_steer(result['steering_normalized'], -1., .7))
        pending.append(result['steering_angle_rad']);applied_angle=pending.popleft()
        rows.append([x,y,yaw,result['nearest_distance_m'],applied_angle])
        if total-result['current_arc_m']<.25:reason='NEAR_PATH_END';break
        # Test bicycle assumes path pose == rear axle. Real anchor is UNKNOWN.
        x+=speed*math.cos(yaw)*dt;y+=speed*math.sin(yaw)*dt
        yaw+=speed/body['wheelbase_m']*math.tan(applied_angle)*dt
    a=np.asarray(rows); obs=path['synthetic_obstacle']
    npcbody=dict(front_m=obs['size_m'][0]/2,rear_m=obs['size_m'][0]/2,
                 left_m=obs['size_m'][1]/2,right_m=obs['size_m'][1]/2)
    npc=boxes(np.asarray([obs['center_xy_m']]),np.asarray([obs['yaw_rad']]),npcbody,0.)[0]
    fp=boxes(a[:,:2],a[:,2],body,path['metrics']['footprint_inflation_m'])
    hit,gap=rectangle_gaps(fp,np.broadcast_to(npc,fp.shape))
    # For each linear pose interpolation, translation plus radius*angle bounds
    # every corner's displacement. Expanded start rectangles contain the whole
    # interpolated swept body (conservative, not actual vehicle dynamics).
    inflation=path['metrics']['footprint_inflation_m']
    radius=math.hypot(max(body['front_m'],body['rear_m'])+inflation,
                      max(body['left_m'],body['right_m'])+inflation)
    delta=np.linalg.norm(np.diff(a[:,:2],axis=0),axis=1)+radius*abs(np.diff(a[:,2]))
    bound=float(delta.max()) if len(delta) else 0.
    swept=boxes(a[:,:2],a[:,2],body,inflation+bound)
    swept_hit,swept_gap=rectangle_gaps(swept,np.broadcast_to(npc,swept.shape))
    return dict(speed_kmh=speed_kmh,dt_s=dt,command_delay_trial_s=delay_s,lookahead_m=2.5,reason=reason,
        max_tracking_error_m=float(a[:,3].max()),max_steer_deg=float(np.degrees(abs(a[:,4]).max())),
        minimum_trial_npc_gap_m=float(gap.min()),trial_npc_intersection=bool(hit.any()),
        sampled_swept_footprint_count=len(fp),
        configured_wire_sign=-1.,wire_direction_actual_status='UNVERIFIED',
        max_abs_wire_command=max(abs(c) for c in commands),
        wire_limit=.7,steering_dynamics_scope='UNFILTERED_PURE_PURSUIT_ONLY',
        continuous_swept_volume_status='CONSERVATIVE_ENVELOPE_OF_INTERPOLATED_TEST_POSES',
        swept_envelope_extra_inflation_m=bound,
        minimum_swept_envelope_trial_npc_gap_m=float(swept_gap.min()),
        swept_envelope_trial_npc_intersection=bool(swept_hit.any()),
        path_switch_status='BLOCKED_NO_AUTHORIZED_EXECUTOR',trace=rows)


def main():
    p=argparse.ArgumentParser();p.add_argument('candidate');p.add_argument('output');p.add_argument('--delays',type=float,nargs='+',default=[0.]);args=p.parse_args()
    if any(not math.isfinite(d) or d<0 or d>1 for d in args.delays):raise ValueError('DELAY_TRIAL_OUT_OF_BOUNDS')
    raw=Path(args.candidate).read_bytes();path=json.loads(raw)
    report=dict(scope='OFFLINE_KINEMATIC_TEST_MODEL_NO_TIRE_SLIP_NO_DELAY_NO_ACCELERATION',
        source_sha256=hashlib.sha256(raw).hexdigest(),real_anchor_status='UNKNOWN',
        actual_tracking_status='UNKNOWN',execution_status='EXECUTION_NOT_AUTHORIZED',
        trials=[evaluate(path,s,delay_s=d) for s in (2.,5.,10.) for d in args.delays])
    Path(args.output).write_text(json.dumps(report,indent=2))
    print(json.dumps([{k:v for k,v in r.items() if k!='trace'} for r in report['trials']],indent=2))

if __name__=='__main__':main()

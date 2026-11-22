#!/usr/bin/env python3
"""Read-only visualization of recorded MORAI path, raw returns and MGeo centers."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle
import numpy as np

from edgenode_planning.current_path_occupancy import map_to_base
from edgenode_planning.offline_avoidance import boxes
from edgenode_planning.spatial_occupancy import intersect_voxels
from edgenode_planning.avoidance_collision import AvoidanceCollisionValidator
from edgenode_perception.lidar_visibility import in_sensor_view
from edgenode_perception.apf_simple_evidence import load_simple_evidence, runtime_evidence_errors


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', type=Path, required=True)
    args = parser.parse_args()
    root = args.root
    out = root/'local_data/sensor_cross_validation'
    raw = np.load(root/'local_data/shadow_performance/raw_capture.npz')
    records = {float(t): i for i,t in enumerate(raw['stamps'])}
    rows = [json.loads(line)['source'] for line in
            (root/'local_data/shadow_performance/final_live.log').open() if line.startswith('{')]
    row = next(s for s in rows if s.get('candidate_points_xyz')
               and s['spatial_occupancy']['stamp_s'] in records
               and raw['hashes'][records[s['spatial_occupancy']['stamp_s']]] ==
               s['spatial_occupancy']['raw_payload_sha256'])
    spatial = row['spatial_occupancy']
    stamp = spatial['stamp_s']
    index = records[stamp]
    matrix = raw['matrices'][index]
    points = raw['points'][index] @ matrix[:3,:3].T + matrix[:3,3]
    pose = row['ego_map']
    x,y,yaw = pose
    rotation = np.array([[math.cos(yaw),-math.sin(yaw)],[math.sin(yaw),math.cos(yaw)]])
    to_map = lambda values: np.asarray(values)[...,:2] @ rotation.T + [x,y]
    path = np.asarray(row['candidate_points_xyz'])
    base = map_to_base(path,pose)
    delta = np.gradient(base[:,:2],axis=0)
    headings = np.arctan2(delta[:,1],delta[:,0])
    model = json.loads((root/'local_data/shadow_live_avoidance/design.json').read_text())
    footprints = boxes(base,headings,model['vehicle'],0.)
    cells = np.array([[8,0,1],[8,-1,1],[8,-2,1],[8,1,1],[128,2,1],[126,2,1]])
    bins = np.floor(points/.35)
    npc = row['shadow_npc']
    npc_base = map_to_base([npc['center_xy_m']],pose)
    length,width = npc['size_m']
    npc_box = boxes(npc_base,np.array([npc['yaw_rad']-yaw]),
                    dict(front_m=length/2,rear_m=length/2,left_m=width/2,right_m=width/2),0.)[0]
    title = f'Scan {stamp:.9f} | base_link / map | MODEL GEOMETRY, OBJECT IDENTITY UNKNOWN'
    fig, ax = plt.subplots(figsize=(10,9))
    for key in row['route_reconstruction']['link_ids'][:3]:
        links = json.loads((root/'local_data/kcity_mgeo/link_set.json').read_text())
        link = next(link for link in links if link['idx']==key)
        xy=np.asarray(link['points'])
        ax.plot(xy[:,0],xy[:,1],color='gray',lw=2,label=key)
    for key,values in row.get('mgeo_candidate_points',{}).items():
        xy=np.asarray(values)
        ax.plot(xy[:,0],xy[:,1],'--',label=key)
    voxels=np.asarray(row['spatial_occupied_voxels'])
    occupancy=to_map((voxels+.5)*.35)
    ax.scatter(*occupancy.T,s=2,c='silver',label='Observed voxel centers')
    ax.plot(*path[:,:2].T,c='blue',label='Live shadow candidate')
    ax.scatter(x,y,c='green',marker='^',s=70,label='Ego aligned pose')
    ax.add_patch(Polygon(to_map(npc_box),fill=False,edgecolor='orange',lw=2,label='NPC telemetry model box'))
    ax.scatter(*to_map((cells+.5)*.35).T,c='red',s=25,label='Six risk voxel centers')
    phases=row['candidate_phases']
    return_phase=next(p for p in phases if p['name']=='RETURN')
    return_xy=path[return_phase['end_index'],:2]
    ax.scatter(*return_xy,marker='x',c='purple',label='Return endpoint')
    ax.set_aspect('equal'); ax.legend(fontsize=7); ax.set_title(title,fontsize=8)
    ax.set(xlim=(x-8,x+50),ylim=(y-8,y+85),xlabel='map X (m)',ylabel='map Y (m)')
    fig.savefig(out/'map_path.png',dpi=160);plt.close(fig)
    fig,axes=plt.subplots(1,2,figsize=(13,5))
    details=[]
    for cell in cells:
        selected=points[np.all(bins==cell,axis=1)]
        hits=[i for i,box in enumerate(footprints) if len(intersect_voxels([cell],.35,[box]))]
        axis=axes[0 if cell[0]<10 else 1]
        axis.scatter(selected[:,0],selected[:,1],s=8,label=str(cell.tolist()))
        axis.add_patch(Rectangle(cell[:2]*.35,.35,.35,fill=False,edgecolor='red',lw=.8))
        if hits:
            axis.add_patch(Polygon(footprints[hits[len(hits)//2]],fill=False,lw=.7))
        npcyaw=npc['yaw_rad']-yaw
        displacement=selected[:,:2]-npc_base[0,:2]
        npc_local=displacement @ np.array([[math.cos(npcyaw),-math.sin(npcyaw)],
                                          [math.sin(npcyaw),math.cos(npcyaw)]])
        details.append(dict(cell=cell.tolist(),raw_count=len(selected),
            raw_min=selected.min(axis=0).tolist(),raw_max=selected.max(axis=0).tolist(),
            ray_azimuth_deg=np.degrees(np.arctan2(selected[:,1]-matrix[1,3],
                                                selected[:,0]-matrix[0,3])).tolist(),
            ray_elevation_deg=np.degrees(np.arctan2(selected[:,2]-matrix[2,3],
                np.linalg.norm(selected[:,:2]-matrix[:2,3],axis=1))).tolist(),
            inside_npc_telemetry_box_count=int(np.sum((np.abs(npc_local[:,0])<=length/2)&
                                                      (np.abs(npc_local[:,1])<=width/2))),
            footprint_samples=[min(hits),max(hits)] if hits else [],
            identity='UNKNOWN'))
    axes[0].add_patch(Polygon([[-2.8,-1.3],[2.8,-1.3],[2.8,1.3],[-2.8,1.3]],
                            fill=False,edgecolor='green',label='Existing self filter XY'))
    axes[1].add_patch(Polygon(npc_box,fill=False,edgecolor='orange',label='NPC telemetry model box'))
    for ax in axes:
        ax.set_aspect('equal');ax.legend(fontsize=6);ax.set(xlabel='base_link X (m)',ylabel='base_link Y (m)')
    axes[0].set(xlim=(2.3,3.5),ylim=(-1.7,1.7))
    axes[1].set(xlim=(40,49),ylim=(-3,7))
    axes[0].plot([],[],color='red',label='0.35m voxel XY extent')
    axes[0].legend(fontsize=6)
    fig.suptitle(title+' | footprint headings from finite difference for display',fontsize=8)
    fig.tight_layout();fig.savefig(out/'footprint_voxels.png',dpi=160);plt.close(fig)
    fig=plt.figure(figsize=(11,8))
    for number,near in enumerate((True,False),1):
        ax=fig.add_subplot(2,2,number)
        keep=(points[:,0]>2.3)&(points[:,0]<3.5)&(np.abs(points[:,1])<1.7) if near else (
            (points[:,0]>40)&(points[:,0]<49)&(np.abs(points[:,1])<6))
        ax.scatter(points[keep,0],points[keep,2],s=1,c='gray')
        for cell in cells[:4] if near else cells[4:]:
            selected=points[np.all(bins==cell,axis=1)]
            ax.scatter(selected[:,0],selected[:,2],s=8)
        ax.set(xlabel='base X (m)',ylabel='base Z (m)')
        side=fig.add_subplot(2,2,number+2)
        side.scatter(points[keep,1],points[keep,2],s=1,c='gray')
        for cell in cells[:4] if near else cells[4:]:
            selected=points[np.all(bins==cell,axis=1)]
            side.scatter(selected[:,1],selected[:,2],s=8)
        side.set(xlabel='base Y (m)',ylabel='base Z (m)')
    fig.suptitle(title+' | orthographic XZ / YZ views',fontsize=8);fig.savefig(out/'raw_points_3d.png',dpi=160);plt.close(fig)
    # A telemetry/spatial-only packet has no qualified full extents, clock or
    # observation coverage. Keep those omissions explicit at the strict validator.
    reference=json.loads((root/'local_data/speed_avoidance/dynamic_10.json').read_text())
    validator=AvoidanceCollisionValidator(sensor_view=in_sensor_view,
        qualification_loader=load_simple_evidence,runtime_errors=runtime_evidence_errors)
    validation=validator.evaluate(reference,dict(spatial_occupancy=spatial),
        dict(scope='REAL_RECORD',path_stamp_s=stamp,start_stamp_s=stamp,receive_age_s=0.,
             qualification_path='',clock_id=''),stamp)
    report=dict(stamp_s=stamp,raw_payload_sha256=str(raw['hashes'][index]),ego_map=pose,
        lidar_base_matrix=matrix.tolist(),npc=npc,return_map_xy=return_xy.tolist(),
        detail=details,strict_validation=validation,
        strict_recheck_scope='SPATIAL_ONLY_INCOMPLETE_PACKET_OMISSIONS_NOT_NEW_SENSOR_FAILURES',
        recorded_collision_status=row['collision_status'],recorded_validation_reasons=row['reason'],
        camera_projection_status='BLOCKED_UNVERIFIED_INTRINSICS_AND_OPTICAL_CALIBRATION',
        road_boundaries='NOT_PRESENT_IN_RECORDED_MGEO',lane_change_permission='UNKNOWN',
        footprint_display='FINITE_DIFFERENCE_TANGENTS_DIAGNOSTIC_VISUALIZATION',
        execution_status='EXECUTION_NOT_AUTHORIZED')
    (out/'report.json').write_text(json.dumps(report,indent=2))
    (out/'path_map.json').write_text(json.dumps(dict(stamp_s=stamp,frame='map',points_xyz=path.tolist(),
                                                    phases=phases),indent=2))


if __name__=='__main__':
    main()

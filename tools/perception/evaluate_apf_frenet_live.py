#!/usr/bin/env python3
"""Reevaluate only recorded real observations; never invent pedestrian geometry."""
import argparse,json,math,hashlib
from pathlib import Path
from collections import Counter
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from edgenode_perception.apf_live_reference import observed_route_window
from edgenode_perception.apf_curvature_trajectory import generate_curvature_constrained,HARD_LIMIT,trajectory
from edgenode_perception.apf_path_diagnostics import ContinuousReference,stable_repulsive_field
from edgenode_perception.pedestrian_logic import projection
from edgenode_perception import apf_shadow as apf


def evaluate_snapshot(snapshot):
    latest=snapshot.get('latest',{});odom=latest.get('odom',{});fusion=latest.get('fusion',{});tracks=fusion.get('tracks',[]);now=snapshot['now_s'];ego=odom.get('ego');reasons=[]
    if odom.get('frame_id')!='map' or odom.get('child_frame_id')!='base_link':reasons.append('ODOMETRY_FRAME_UNKNOWN')
    for key in ['odom','local_path','global_path','fusion']:
        age=snapshot.get('receive_age_s',{}).get(key)
        if age is None or not 0<=age<=.5:reasons.append(key.upper()+'_RECEIVE_STALE_OR_MISSING')
        stamp=latest.get(key,{}).get('stamp_s')
        if stamp is None or not 0<=now-stamp<=.5:reasons.append(key.upper()+'_SOURCE_STALE_OR_MISSING')
    persons=[t for t in tracks if t.get('pedestrian') is True and t.get('measurement_valid') is True]
    if not persons:reasons.append('NO_VALID_OBSERVED_PEDESTRIAN')
    if fusion.get('camera_person_boxes',0)<1:reasons.append('NO_YOLO_PERSON_DETECTION')
    pair_delta=fusion.get('fusion_detail',{}).get('matched_stamp_delta_s')
    if pair_delta is None or abs(pair_delta)>.1:reasons.append('CAMERA_LIDAR_TIME_PAIR_UNKNOWN')
    for key in ['lidar','camera','odom','path']:
        if fusion.get('freshness',{}).get(key,{}).get('fresh') is not True:reasons.append(key.upper()+'_FUSION_INPUT_STALE')
    if fusion.get('person_source_age_s') is None or not 0<=fusion['person_source_age_s']<=.5:reasons.append('PERSON_SOURCE_STALE')
    # Calibration/distance evidence gates road approval regardless of geometric results.
    approval_blockers=list(fusion.get('validation_blockers',[]))+['LANE_PERMISSION_AND_OCCUPANCY_UNVERIFIED']
    if fusion.get('calibration_verified') is not True:approval_blockers.append('CALIBRATION_UNVERIFIED')
    if any(t.get('distance_accuracy_validated') is not True for t in persons):approval_blockers.append('DISTANCE_UNVERIFIED')
    out=dict(provenance='LIVE_MORAI_SENSOR_RECORD_OFFLINE',mode='SHADOW_ONLY',actuation_enabled=False,approved=False,policy_action='STOP',input_status='UNKNOWN',stamp_s=now,ego=ego,local_path=latest.get('local_path'),observed_tracks=tracks,pedestrian_observations=[],observation_rejections=sorted(set(reasons)),approval_blockers=sorted(set(approval_blockers)),camera_lidar_delta_s=pair_delta,profiles={},force_at_ego=None)
    for t in persons:
        xy=t['observed_map_xy_m'];distance=math.dist(xy,ego[:2]) if ego else None;offset,station=projection(xy,latest.get('local_path',{}).get('points',[]))
        out['pedestrian_observations'].append(dict(id=t['id'],observed_map_xy_m=xy,distance_m=distance,distance_status='VERIFIED' if t.get('distance_accuracy_validated') is True else 'UNKNOWN',path_center_offset_m=offset if math.isfinite(offset) else None,path_station_m=station,motion=apf.motion(t),path_blocking_geometry_candidate=math.isfinite(offset) and offset<=apf.HALF_WIDTH_M+apf.objects([t])[0][1],path_blocking_approved=False,local_horizon_note='LOCAL_PATH_ONLY_DOES_NOT_PROVE_CONFLICT_BEYOND_HORIZON'))
    if persons and ego:
        # An unverified numeric observation stays UNKNOWN; never a driving authorization.
        energy,force=stable_repulsive_field(np.array([ego[:2]]),apf.objects(persons),apf.HALF_WIDTH_M)
        out['force_at_ego']=dict(vector_map_xy=force[0].tolist(),magnitude=float(np.linalg.norm(force)),energy=float(energy[0]),reach_surface_m=apf.REPULSION_REACH_M,status='UNVERIFIED_OBSERVED_GEOMETRY',obstacle_radius_inflation='existing apf.objects + half_width padding')
    for length in [30,40,50]:
        profile=dict(requested_length_m=length,status='UNKNOWN_STOP',reference=None,result=None,rejection_reasons=[])
        try:profile['reference']=observed_route_window(latest.get('local_path'),latest.get('global_path'),ego,length)
        except (ValueError,TypeError,KeyError,IndexError) as exc:profile['rejection_reasons'].append(str(exc));out['profiles'][str(length)]=profile;continue
        if reasons:profile['rejection_reasons']+=reasons
        else:
            result=generate_curvature_constrained(profile['reference']['points'],tracks,ego);profile['pedestrian_reference_projections']=[dict(id=t['id'],center_offset_m=projection(t['observed_map_xy_m'],profile['reference']['points'])[0],station_m=projection(t['observed_map_xy_m'],profile['reference']['points'])[1]) for t in persons];profile['result']=result;profile['status']=result['selection_status'];profile['rejection_reasons'].append(result['reason'])
        out['profiles'][str(length)]=profile
    return out


def plot(row,length,target):
    profile=row['profiles'][str(length)];fig,axes=plt.subplots(2,1,figsize=(12,8));ax=axes[0]
    local=(row.get('local_path') or {}).get('points',[])
    if local:
        p=np.array(local);ax.plot(p[:,0],p[:,1],'k.-',label='Original local path (unchanged)')
    reference=profile.get('reference');result=profile.get('result') or {}
    if reference:
        p=np.array(reference['points']);ax.plot(p[:,0],p[:,1],'--',color='gray',label=f'Observed global route window {length}m')
    if row.get('ego'):
        x,y,yaw=row['ego'];ax.plot(x,y,'ks',label='Ego');ax.arrow(x,y,2*math.cos(yaw),2*math.sin(yaw),width=.04,color='k')
    for xy,radius in apf.objects(row['observed_tracks']):ax.add_patch(plt.Circle(xy,radius,color='orange',alpha=.3));ax.plot(*xy,'rx')
    for side,c in result.get('candidates',{}).items():
        if not c['points']:continue
        p=np.array(c['points']);color='tab:blue' if side=='left' else 'tab:green';selected=result.get('selected_side')==side
        ax.plot(p[:,0],p[:,1],color=color,linewidth=3 if selected else 1.5,label=side+(' SELECTED GEOMETRY ONLY' if selected else ''))
        s=np.linspace(0,length,len(p));curve=ContinuousReference(reference['points']);_,k,_,_=trajectory(curve,s,c['amplitude_m'],c['transition_length_m'],c['return_start_m'],c['transition_length_m']);axes[1].plot(s,k,color=color,label=side)
        ax.plot(*p[-1],'*',color=color,markersize=12,label=side+' return endpoint')
    force=row.get('force_at_ego')
    if force and force['magnitude']>0 and row.get('ego'):
        f=np.array(force['vector_map_xy'])/force['magnitude'];ax.arrow(*row['ego'][:2],*(2*f),color='purple',width=.05,label='APF direction normalized')
    ax.set_title(f"REAL sensor record | {length}m | SHADOW ONLY | policy STOP");ax.axis('equal');ax.grid();ax.legend(fontsize=8);ax.set_xlabel('map x [m]');ax.set_ylabel('map y [m]')
    axes[1].axhline(HARD_LIMIT,color='r');axes[1].axhline(-HARD_LIMIT,color='r');axes[1].grid();axes[1].set_xlim(0,length);axes[1].set_xlabel('Reference station [m]');axes[1].set_ylabel('Curvature [1/m]');axes[1].text(.01,.5,'; '.join(profile['rejection_reasons'])[:210],transform=axes[1].transAxes,wrap=True)
    fig.tight_layout();fig.savefig(target,dpi=140);plt.close(fig)


def main():
    p=argparse.ArgumentParser();p.add_argument('--capture',required=True);p.add_argument('--output',required=True);a=p.parse_args();src=Path(a.capture);out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
    snapshots=[json.loads(l) for l in (src/'snapshots.jsonl').read_text().splitlines()];rows=[];seen=set()
    for s in snapshots:
        # Keep each unique paired/detector source, not repeated diagnostic publications.
        key=s['latest'].get('person',{}).get('source_stamp_ns',s['now_s'])
        if key in seen:continue
        seen.add(key);rows.append(evaluate_snapshot(s))
    (out/'frames.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in rows))
    capture=json.loads((src/'capture_summary.json').read_text());events=[];fusion_events=[]
    # Unique inference count, including detector frames between recorder ticks.
    for line in (src/'events.jsonl').open():
        e=json.loads(line)
        if e['key']=='person':events.append(e['data'])
        elif e['key']=='fusion':fusion_events.append(e['data'])
    unique={e['source_stamp_ns']:e for e in events if e.get('source_stamp_ns')};detections=[e for e in unique.values() if e.get('detections')]
    first=next((r for r in rows if r['pedestrian_observations']),None)
    first_detection=min(detections,key=lambda e:e['source_stamp_ns']) if detections else None
    first_yolo_stamp=None if first_detection is None else first_detection['source_stamp_ns']
    first_yolo_associations=[t for f in fusion_events if f.get('fusion_detail',{}).get('camera_stamp_ns')==first_yolo_stamp and first_yolo_stamp is not None for t in f.get('tracks',[]) if t.get('pedestrian') is True and t.get('measurement_valid') is True]
    summary=dict(mode='SHADOW_ONLY',actuation_enabled=False,approved=False,policy_action='STOP',capture=str(src),source_sha256=hashlib.sha256((src/'snapshots.jsonl').read_bytes()).hexdigest(),actual_only=True,synthetic_obstacles_used=False,snapshots=len(snapshots),unique_evaluated_sources=len(rows),unique_inferences=len(unique),unique_inferences_with_person=len(detections),maximum_person_boxes=max((len(e.get('detections',[])) for e in unique.values()),default=0),paired_clouds=capture['paired_clouds'],first_yolo_source_stamp_ns=first_yolo_stamp,first_yolo_associated_distance_m=min((t['distance_m'] for t in first_yolo_associations if t.get('distance_m') is not None),default=None),first_observed_pedestrian_distance_m=None if first is None else first['pedestrian_observations'][0]['distance_m'],first_distance_status='UNKNOWN',first_detection_distance_note='Distance only available with associated LiDAR; no invented distance for image-only first detection',observation_rejections=dict(Counter(reason for r in rows for reason in r['observation_rejections'])),length_profiles={},latest_ego=capture['latest'].get('odom'),operating_planning={k:v for k,v in capture['latest'].items() if k.startswith('/planning/')},operating_trial=capture['latest'].get('/pedestrian_test/status'),operating_ctrl_cmd=capture['latest'].get('/ctrl_cmd'),operating_ego_status=capture['latest'].get('/ego_vehicle_status'),stage='INCOMPLETE_NO_VERIFIED_PEDESTRIAN_SCENE' if first is None else 'OBSERVED_GEOMETRY_ONLY_NO_ROAD_APPROVAL')
    for length in [30,40,50]:
        ps=[r['profiles'][str(length)] for r in rows];cs=[c for p in ps if p.get('result') for c in p['result']['candidates'].values()];pop=[c for c in cs if c['points']];refs=[p['reference'] for p in ps if p['reference']]
        summary['length_profiles'][str(length)]=dict(reference_available_frames=len(refs),actual_reference_length_m=length if refs else None,available_global_length_m=refs[-1]['available_global_length_m'] if refs else None,alignment_max_error_m=max((r['alignment_max_error_m'] for r in refs),default=None),generated_left=sum('left' in (p.get('result') or {}).get('candidates',{}) for p in ps),generated_right=sum('right' in (p.get('result') or {}).get('candidates',{}) for p in ps),geometry_pass=sum(c['geometry_feasible'] for c in cs),max_curvature_1pm=max((c['maximum_curvature_1pm'] for c in pop),default=None),minimum_clearance_m=min((c['minimum_clearance_m'] for c in pop),default=None),returns_to_reference=sum(c.get('returned_to_reference') is True and c['geometry_feasible'] for c in cs),rejections=dict(Counter(reason for p in ps for reason in p['rejection_reasons'])),candidate_rejections=dict(Counter(reason for c in cs for reason in c['rejection_reasons'])),road_approved=0)
    (out/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False));print(json.dumps(summary,indent=2))
    representative=next((r for r in rows if any((p.get('result') or {}).get('selected_side') for p in r['profiles'].values())),first or rows[-1])
    for length in [30,40,50]:plot(representative,length,out/f'comparison_{length}m.png')
if __name__=='__main__':main()

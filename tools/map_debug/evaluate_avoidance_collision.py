#!/usr/bin/env python3
"""Reuse offline avoidance scenes and existing LiDAR packets; never publish."""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
import time
from collections import Counter
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
for package in ('planning','perception'):sys.path.insert(0,str(ROOT/'ros2_ws/src'/('edgenode_'+package)))
from edgenode_planning.avoidance_collision import AvoidanceCollisionValidator
from edgenode_planning.lane_policy import map_fingerprint
from edgenode_perception.lidar_visibility import in_sensor_view
from edgenode_perception.lane_occupancy import simple_observed_cells
from edgenode_perception.avoidance_collision_inputs import validate_recorded_path
sys.path.insert(0,str(Path(__file__).resolve().parent))
import evaluate_offline_avoidance as generation
from audit_adjacent_occupancy_records import same_packet_sizes


def fixture(scene):
    """All data below are explicit synthetic inputs, not MORAI measurements."""
    scene=copy.deepcopy(scene)
    path=scene['result'];points=np.asarray(path['points_xyz']);heading=np.asarray(path['headings_rad'])
    arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(points[:,:2],axis=0),axis=1))]
    matrix=np.eye(4);matrix[2,3]=1.
    body={k.replace('_m','_extent_m'):v for k,v in path['design_model']['vehicle'].items() if k in ('front_m','rear_m','left_m','right_m')}
    q=dict(provenance='SYNTHETIC_TEST',sha256='SYNTHETIC_TEST_NOT_REAL_QUALIFICATION',issued_at_s=1.,valid_until_s=200.,
        actual_vehicle=body,max_ego_speed_mps=5.,prediction_horizon_s=30.,localization_xy_error_bound_m=.02,
        localization_yaw_error_bound_rad=.001,velocity_error_bound_mps=.002,uncertainty_growth_mps=.001,
        obstacle_acceleration_bound_mps2=.001,obstacle_yaw_rate_bound_radps=.0001,dynamic_prediction_verified=True,
        base_from_lidar=matrix.tolist(),lidar_frame='lidar',range_error_bound_m=.01,
        lidar_model=dict(horizontal_fov_deg=[-180,180],vertical_fov_deg=[-90,90],min_range_m=0.,max_effective_range_m=200.))
    cells=[[x,y] for x in range(-30,240) for y in range(-100,160)]
    packet=dict(provenance='SYNTHETIC_TEST',clock_id='SYNTHETIC_CLOCK',frame_id='map',stamp_s=100.,map_hash=scene['map_fingerprint']['digest'],
        tf_status='EXACT_STAMP',ego_map=scene['ego'],simple_qualification_sha256=q['sha256'],lidar_frame='lidar',matrix_base_from_lidar=matrix.tolist(),
        odometry_alignment=dict(before_stamp_s=99.99,after_stamp_s=100.01),simple_verified=True,simple_rejection_reasons=[],
        observed_cell_size_m=.5,simple_observed_cells_base=cells,simple_prediction_horizon_s=30.,
        ground_plane=dict(normal=[0.,0.,1.],offset_m=0.,stamp_s=100.),tracks=[])
    request=dict(scope='SYNTHETIC_TEST',clock_id='SYNTHETIC_CLOCK',map_hash=packet['map_hash'],path_stamp_s=100.,start_stamp_s=100.,receive_age_s=.01,
        time_profile=[[0.,0.],[float(arc[-1]),float(arc[-1]/5.)]],timing_error_bound_s=.005,tracking_error_bound_m=.05)
    return path,packet,request,q,arc


def track(key,xy,velocity,yaw,size=None):
    static=np.linalg.norm(velocity)<1e-9
    return dict(id=key,observed_map_xy_m=list(xy),observed_size_m=size or [4.,1.8,1.5],
        observed_yaw_map_rad=float(yaw),yaw_error_bound_rad=.001,orientation_valid=True,full_extent_verified=True,
        size_error_bound_m=.01,uncertainty_m=.02,measurement_uncertainty_valid=True,measurement_valid=True,
        visible=True,age_s=0.,velocity_valid=True,map_velocity_mps=list(velocity),association_reason='UNIQUE_ASSOCIATION',
        motion_classification='STATIC_VERIFIED' if static else 'MOVING',motion_candidate=dict(valid=True,velocity_uncertainty_mps=.002,span_s=1.2,samples=13))


def scenario(scene,kind):
    path,p,r,q,arc=fixture(scene);now=100.
    phases={v['name']:v for v in path['phases']};points=np.array(path['points_xyz']);headings=path['headings_rad']
    phase='ENTRY' if kind=='entry_blocked' else 'RETURN' if kind=='return_blocked' else 'PASS'
    row=phases[phase];index=(row['start_index']+row['end_index'])//2;target=points[index,:2];yaw=headings[index]
    if kind in ('entry_blocked','pass_static','return_blocked'):p['tracks'].append(track(2,target,[0.,0.],yaw))
    if kind in ('approaching','same_direction','lateral_approach'):
        v=np.array([math.cos(yaw),math.sin(yaw)])*(-3. if kind=='approaching' else 2.)
        if kind=='lateral_approach':v=np.array([-math.sin(yaw),math.cos(yaw)])*-1.
        time=arc[index]/5.;p['tracks'].append(track(2,target-v*time,v,yaw))
    if kind=='uncertain_tracking':
        p['tracks'].append(track(2,target,[0.,0.],yaw));p['tracks'][-1]['velocity_valid']=False
        p['tracks'][-1]['motion_classification']='UNKNOWN';p['tracks'][-1]['motion_candidate']['valid']=False
    if kind=='range_insufficient':q['lidar_model']['max_effective_range_m']=20.
    if kind=='occlusion':
        ego=p['ego_map'];c,s=math.cos(ego[2]),math.sin(ego[2]);local=(target-np.array(ego[:2]))@np.array([[c,-s],[s,c]])
        cell=np.floor(local/.5).astype(int);p['simple_observed_cells_base']=[c for c in p['simple_observed_cells_base'] if not (abs(c[0]-cell[0])<3 and abs(c[1]-cell[1])<3)]
    if kind=='delay':now=101.
    if kind=='empty_detections_no_support':p.update(tracks=[],simple_observed_cells_base=[])
    if kind=='source_obstacle_occlusion':
        ob=scene['obstacle'];p['tracks']=[track(1,ob['center_xy_m'],[0.,0.],ob.get('yaw_rad',0.),size=[*ob['size_m'],1.5])]
    # Exercise the same ground-support/obstacle-shadow filter as Perception.
    # Synthetic ground has four explicit returns per cell. No cells are filled
    # behind measured obstacles; even an empty neighboring lane may be UNKNOWN.
    cells=np.asarray(p['simple_observed_cells_base'],float).reshape(-1,2)
    xy=(cells[:,None,:]+np.array([[.1,.1],[.1,.4],[.4,.1],[.4,.4]])[None,:,:])*.5
    ground=np.c_[xy.reshape(-1,2),np.zeros(len(cells)*4)]
    c,s=math.cos(p['ego_map'][2]),math.sin(p['ego_map'][2]);rotation=np.array([[c,-s],[s,c]])
    objects=[dict(center=[*((np.asarray(t['observed_map_xy_m'])-p['ego_map'][:2])@rotation),0.],radius=math.hypot(*t['observed_size_m'][:2])/2) for t in p['tracks']]
    p['simple_observed_cells_base']=simple_observed_cells(ground,objects,model=q,plane=p['ground_plane'])
    validator=AvoidanceCollisionValidator(sensor_view=in_sensor_view)
    before=copy.deepcopy((path,p,r,q));result=validator.evaluate(path,p,r,now,synthetic_qualification=q)
    assert (path,p,r,q)==before
    return dict(kind=kind,provenance='SYNTHETIC_LIDAR_AND_TIME_PROFILE; '+scene['provenance'],
        source_scene=scene['name'],request=r,qualification=q,packet={k:v for k,v in p.items() if k!='simple_observed_cells_base'},
        result=result,observation_cell_count=len(p['simple_observed_cells_base']))


def evaluate(args):
    args.output.mkdir(parents=True,exist_ok=True);inventory=[];results=[]
    for source in sorted(args.paths.glob('*/scene.json')):
        scene=json.loads(source.read_text())
        directory=ROOT/'local_data/kcity_mgeo' if scene['name'].startswith('kcity') else args.paths/'synthetic_maps'/scene['name']
        _,analyzer=generation.context(directory)
        route=dict(points=scene['global_points'],link_ids=scene['route_link_ids'])
        local=analyzer.projector.extract(route['points'],*scene['ego'][:2],horizon_m=20.,resample_spacing_m=2.)
        key=scene['result']['current_link_id'];start=time.perf_counter()
        regenerated=generation.OfflineAvoidanceGenerator(analyzer,generation.ContinuousReference,generation.boundary_checker).generate(
            route,local,scene['ego'],key,scene['obstacle'],scene['model'])
        elapsed=time.perf_counter()-start
        if regenerated['generation_status']!=scene['result']['generation_status'] or regenerated['points_xyz']!=scene['result']['points_xyz']:
            raise ValueError('EXISTING_PATH_GENERATION_REGRESSION:'+scene['name'])
        inventory.append(dict(name=scene['name'],sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
            generation_status=regenerated['generation_status'],reason=regenerated['reason'],generation_elapsed_s=elapsed,
            source_generation_elapsed_s=scene['elapsed_s'],regenerated_path_identical=True,
            collision_validation='SYNTHETIC_SCENARIOS_BELOW' if regenerated['points_xyz'] else 'UNKNOWN_NO_GENERATED_PATH'))
        if scene['result']['generation_status']!='PATH_GENERATED':continue
        cases=['empty_adjacent']
        if scene['name']=='straight_2_lane':cases+=['entry_blocked','pass_static','approaching','same_direction','lateral_approach','return_blocked','range_insufficient','occlusion','source_obstacle_occlusion','delay','uncertain_tracking','empty_detections_no_support']
        for kind in cases:
            value=scenario(scene,kind);name=scene['name']+'__'+kind
            (args.output/(name+'.json')).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
            r=value['result'];results.append(dict(name=name,collision_status=r['collision_status'],coverage=r['observation_coverage'],reason=r['reason'],
                elapsed_s=r['elapsed_s'],minimum_gap_m=r['minimum_gap_m'],collision_samples=len(r['collisions']),
                collision_phases=sorted({h['phase'] for h in r['collisions']})))
            print(name,r['collision_status'],r['reason'],flush=True)
    records=json.loads(args.record.read_text());real=[];baseline=hashlib.sha256(args.record.read_bytes()).hexdigest()
    identity=map_fingerprint(ROOT/'local_data/kcity_mgeo')
    for i,p in enumerate(records):
        # No historical synthetic path is attached to a different recorded pose.
        request=dict(scope='REAL_RECORD',map_hash=identity['files']['link_set.json'],qualification_path='',receive_age_s=None)
        now=p.get('generated_stamp_s',p.get('stamp_s',0.))
        associations=same_packet_sizes(p);enriched=copy.deepcopy(p)
        for association in associations:
            t=enriched['tracks'][association['track_index']]
            t.setdefault('observed_size_m',copy.deepcopy(association['observed_size_m']))
            t['size_is_observed_extent']=True
        r=validate_recorded_path(None,enriched,request,now)
        real.append(dict(index=i,stamp_s=p.get('stamp_s'),tf_status=p.get('tf_status'),recorded_link=p.get('lanes',{}).get('current',{}).get('lane_id'),
            track_count=len(p.get('tracks',[])),simultaneous_path_available=False,
            track_inputs=[dict(id=t.get('id'),measurement_valid=t.get('measurement_valid'),velocity_valid=t.get('velocity_valid'),
                missing_fields=[k for k in ('observed_size_m','size_error_bound_m','measurement_uncertainty_valid','observed_yaw_map_rad','orientation_valid','full_extent_verified','association_reason') if k not in t]) for t in p.get('tracks',[])],
            same_scan_observed_extent_associations=associations,qualification_flags_unchanged=True,
            qualified_observed_cells_available='simple_observed_cells_base' in p,result=r))
    (args.output/'real_records.json').write_text(json.dumps(real,indent=2,allow_nan=False)+'\n')
    assert hashlib.sha256(args.record.read_bytes()).hexdigest()==baseline
    stamps=np.array(sorted({p['stamp_s'] for p in records if p.get('tf_status')=='EXACT_STAMP'}));periods=np.diff(stamps)
    summary=dict(mode='OFFLINE_ONLY_EXECUTION_NOT_AUTHORIZED',existing_path_cases=inventory,synthetic_results=results,
        actual_records=dict(file=str(args.record),sha256=baseline,count=len(real),states=dict(Counter(x['result']['collision_status'] for x in real)),
            same_scan_observed_extent_associations=sum(len(x['same_scan_observed_extent_associations']) for x in real),
            blockers=dict(Counter(reason for row in real for reason in row['result']['reason'])),
            same_session_avoidance_path_and_time_profile_available=False),
        ros_period_comparison=dict(existing_planning_period_s=.05,existing_lane_occupancy_period_s=.1,existing_adjacent_occupancy_period_s=.1,
            actual_record_unique_scans=len(stamps),actual_record_median_scan_period_s=float(np.median(periods)),
            actual_record_min_scan_period_s=float(min(periods)),actual_record_max_scan_period_s=float(max(periods)),
            limitation='OFFLINE_WALL_TIME_NOT_REALTIME_WCET; NO_BRAKING_OR_ACTUATION_ASSUMPTION'),ros_publishers_created=0)
    (args.output/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')


def plot(args):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    for file in sorted(args.output.glob('*__*.json')):
        v=json.loads(file.read_text());r=v['result'];scene=json.loads((args.paths/v['source_scene']/'scene.json').read_text())
        fig,(ax,detail,timeax)=plt.subplots(1,3,figsize=(19,7));path=scene['result'];points=np.asarray(path['points_xyz']);local=np.asarray(scene['local_points'])
        ax.plot(local[:,0],local[:,1],color='black',lw=4,alpha=.4,label='Original local path')
        colors=dict(ENTRY='#2563eb',PASS='#f97316',RETURN='#16a34a',ORIGINAL_FOLLOW='#a855f7')
        for phase in path['phases']:
            q=points[phase['start_index']:phase['end_index']+1];ax.plot(q[:,0],q[:,1],color=colors[phase['name']],label=phase['name'])
        for key,p in scene['adjacent_links'].items():
            a=np.asarray(p);ax.plot(a[:,0],a[:,1],ls='--',color='gray',alpha=.4,label='Adjacent '+key)
        samples=r['samples']
        for i,sample in enumerate(samples):
            hit=bool(sample['collision_track_ids']);missing=not sample['observed']
            if i%25==0 or hit and i%8==0:
                ax.add_patch(Polygon(sample['footprint_map_m'],closed=True,fill=False,edgecolor='red' if hit else '#334155',alpha=.35,lw=.8))
            if hit:ax.scatter(*sample['xy_m'],s=10,color='red')
            elif missing and i%4==0:ax.scatter(*sample['xy_m'],s=16,color='#ca8a04',marker='x')
        for tr in r['tracks']:
            ps=tr['predictions']
            if ps:
                xy=np.array([p['xy_m'] for p in ps]);ax.plot(xy[:,0],xy[:,1],ls=':',color='#b91c1c',label='Track '+str(tr['id'])+' predicted')
                for p in ps[::max(1,len(ps)//8)]:ax.add_patch(Polygon(p['footprint_map_m'],color='#dc2626',alpha=.12))
            for t in v['packet']['tracks']:
                if t['id']==tr['id']:ax.scatter(*t['observed_map_xy_m'],marker='s',color='#dc2626',s=45)
        if samples:
            timeax.scatter([s['time_s'] for s in samples],[s['path_arc_m'] for s in samples],c=['red' if s['collision_track_ids'] else '#ca8a04' if not s['observed'] else '#16a34a' for s in samples],s=7)
            for h in r['collisions'][:1]:timeax.annotate('First possible collision: '+h['phase'],(h['time_s'],h['path_arc_m']))
            selected=r['collisions'][0]['sample_index'] if r['collisions'] else len(samples)//2
            chosen=samples[selected];x,y=chosen['xy_m']
            detail.plot(points[:,0],points[:,1],color='#64748b',lw=1)
            detail.add_patch(Polygon(chosen['footprint_map_m'],closed=True,color='#2563eb',alpha=.25,label='Inflated ego body'))
            for tr in r['tracks']:
                if tr['predictions']:
                    pred=tr['predictions'][selected]
                    detail.add_patch(Polygon(pred['footprint_map_m'],closed=True,color='#dc2626',alpha=.25,label='Predicted track '+str(tr['id'])))
                    detail.scatter(*pred['xy_m'],color='#dc2626',s=10)
            detail.set_xlim(x-9,x+9);detail.set_ylim(y-9,y+9);detail.set_aspect('equal',adjustable='box')
            detail.set_title('Full footprints at t=%.2fs / %s'%(chosen['time_s'],chosen['phase']),fontsize=9)
            detail.legend(fontsize=7)
        else:detail.text(.05,.5,'UNKNOWN: no synchronized\nfull-body comparison',transform=detail.transAxes)
        detail.grid(alpha=.2);detail.set_xlabel('Map X (m)');detail.set_ylabel('Map Y (m)')
        timeax.set_xlabel('Explicit synthetic travel time (s)');timeax.set_ylabel('Path arc (m)');timeax.grid(alpha=.2)
        timeax.set_title(r['collision_status']+' / '+r['observation_coverage'])
        timeax.text(.02,.02,'\n'.join(r['reason']),transform=timeax.transAxes,fontsize=8,wrap=True)
        if not samples:timeax.text(.1,.6,'No time-aligned evaluation: UNKNOWN',transform=timeax.transAxes)
        ax.set_aspect('equal',adjustable='box');ax.legend(fontsize=7);ax.grid(alpha=.2);ax.set_xlabel('Map X (m)');ax.set_ylabel('Map Y (m)')
        fig.suptitle(file.stem+'\nSYNTHETIC OBSERVATIONS / NOT REAL DRIVING VALIDATION / EXECUTION_NOT_AUTHORIZED',fontsize=10)
        fig.tight_layout();fig.savefig(file.with_suffix('.png'),dpi=130);fig.savefig(file.with_suffix('.svg'));plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--paths',type=Path,default=ROOT/'local_data/offline_avoidance_20261111')
    parser.add_argument('--record',type=Path,default=ROOT/'local_data/apf_input_audit/occupancy_live_fixed.json')
    parser.add_argument('--output',type=Path,required=True);parser.add_argument('--plot',action='store_true');args=parser.parse_args()
    plot(args) if args.plot else evaluate(args)


if __name__=='__main__':main()

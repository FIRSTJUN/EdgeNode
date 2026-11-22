#!/usr/bin/env python3
"""Offline synthetic scenes and real K-City map previews. Publishes nothing."""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
import time
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'ros2_ws/src/edgenode_planning'))
sys.path.insert(0,str(ROOT/'ros2_ws/src/edgenode_perception'))
from edgenode_planning.map_matcher import MapMatcher
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.lane_structure import LaneStructureAnalyzer
from edgenode_planning.local_path_planner import LocalPathPlanner
from edgenode_planning.lane_policy import map_fingerprint
from edgenode_planning.offline_avoidance import OfflineAvoidanceGenerator,diagnostic_path_message
from edgenode_perception.apf_path_diagnostics import ContinuousReference


def boundary_checker(footprints,polygon):
    from shapely.geometry import Polygon
    area=Polygon(polygon)
    return area.is_valid and not area.is_empty and all(area.covers(Polygon(p)) for p in footprints)


def design():
    return dict(scope='OFFLINE_TEST_MODEL_NOT_ACTIVE_VEHICLE_APPROVAL',
        vehicle=dict(front_m=2.9,rear_m=2.9,left_m=1.4,right_m=1.4,wheelbase_m=2.84),
        minimum_turn_radius_m=8.,tail_m=5.,tracking_margin_m=.1,transition_lengths_m=[16.,18.,20.,24.,28.,32.])


def synthetic_map(directory,kind):
    directory.mkdir(parents=True,exist_ok=True)
    length=80. if kind=='no_return_horizon' else 140.
    x=np.linspace(0,length,int(length/2)+1);source=np.c_[x,np.zeros(len(x)),np.zeros(len(x))]
    adjacent=np.c_[x,np.full(len(x),3.5),np.zeros(len(x))]
    polygon=[[-5.,-1.75],[length+5.,-1.75],[length+5.,5.25],[-5.,5.25]]
    if kind=='curved_2_lane':
        theta=np.linspace(0,1.4,281)
        source=np.c_[100*np.sin(theta),100-100*np.cos(theta),np.zeros(len(theta))]
        adjacent=np.c_[96.5*np.sin(theta),100-96.5*np.cos(theta),np.zeros(len(theta))]
        outer=np.c_[101.75*np.sin(theta),100-101.75*np.cos(theta)]
        inner=np.c_[94.75*np.sin(theta),100-94.75*np.cos(theta)]
        polygon=np.vstack((outer,inner[::-1])).tolist()
    if kind in ('fork_parallel','fork_diverging'):
        adjacent[:,1]=np.minimum(x/20,1)*3.5
        if kind=='fork_diverging':adjacent[:,1]+=np.maximum(x-40,0)*.12
    if kind=='adjacent_disappears':adjacent=adjacent[x<=55]
    if kind=='opposite_direction':adjacent=adjacent[::-1]
    links=[dict(idx='source',points=source.tolist(),from_node_idx='sa',to_node_idx='sb',left_lane_change_dst_link_idx='adjacent' if kind!='one_lane' else None,right_lane_change_dst_link_idx=None)]
    if kind!='one_lane':links.append(dict(idx='adjacent',points=adjacent.tolist(),from_node_idx='sa' if kind.startswith('fork') else 'aa',to_node_idx='ab',left_lane_change_dst_link_idx=None,right_lane_change_dst_link_idx='source'))
    if kind=='intersection_preview':
        for link in links:link['is_intersection']=True
    nodes={}
    for link in links:
        link['link_length']=sum(math.dist(a[:2],b[:2]) for a,b in zip(link['points'],link['points'][1:]))
        for field,i in (('from_node_idx',0),('to_node_idx',-1)):nodes[link[field]]=dict(idx=link[field],point=link['points'][i])
    for name,data in (('node_set',list(nodes.values())),('link_set',links),('global_info',dict(provenance='SYNTHETIC_OFFLINE_TEST_ONLY'))):
        (directory/(name+'.json')).write_text(json.dumps(data))
    return polygon


def context(directory):
    matcher=MapMatcher(directory);planner=DijkstraPlanner(directory);local=LocalPathPlanner()
    return planner,LaneStructureAnalyzer(matcher,planner,local)


def run_scene(name,directory,route,key,start_s,obstacle_s,model,provenance,output):
    planner,a=context(directory);g=a.geometry;sample=g.sample(key,start_s)
    pose=[*sample['point'][:2],math.radians(sample['heading'])]
    local=a.projector.extract(route['points'],*pose[:2],horizon_m=20.,resample_spacing_m=2.)
    route_geom=type(g)({'route':dict(idx='route',points=route['points'])},{'route'})
    obstacle_sample=route_geom.sample('route',obstacle_s)
    obstacle=dict(center_xy_m=list(obstacle_sample['point'][:2]),size_m=[4.,1.8],yaw_rad=math.radians(obstacle_sample['heading']),route_station_m=obstacle_s,pass_clearance_m=.3,provenance='SYNTHETIC_OBSTACLE')
    before=copy.deepcopy((route,local,a.links,a.matcher.previous_link_id));start=time.perf_counter()
    result=OfflineAvoidanceGenerator(a,ContinuousReference,boundary_checker).generate(route,local,pose,key,obstacle,model)
    elapsed=time.perf_counter()-start
    if (route,local,a.links,a.matcher.previous_link_id)!=before:raise ValueError('OPERATING_REFERENCE_OR_MATCHER_MUTATION')
    scene=dict(name=name,provenance=provenance,map_fingerprint=map_fingerprint(directory),
        route_link_ids=route['link_ids'],global_points=route['points'],local_points=local['points'],ego=pose,
        obstacle=obstacle,adjacent_links={k:v['points'] for k,v in a.links.items() if k in [a.links[key].get(side+'_lane_change_dst_link_idx') for side in ('left','right')]},
        model=model,result=result,elapsed_s=elapsed,existing_references_unchanged=True,ros_publishers_created=0)
    target=output/name;target.mkdir(parents=True,exist_ok=True);(target/'scene.json').write_text(json.dumps(scene,indent=2,allow_nan=False)+'\n')
    if result['points_xyz']:
        from rosidl_runtime_py.convert import message_to_ordereddict
        path=diagnostic_path_message(result)
        (target/'path.nav_msgs.json').write_text(json.dumps(message_to_ordereddict(path),indent=2)+'\n')
    return dict(name=name,provenance=provenance,generation_status=result['generation_status'],geometry_status=result['geometry_status'],
        reason=result['reason'],direction=result.get('direction'),metrics=result.get('metrics'),phases=result['phases'],attempts=result['attempts'],
        boundary_status=result['boundary_status'],execution_authorized=result['execution_authorized'],elapsed_s=elapsed)


def evaluate(args):
    args.output.mkdir(parents=True,exist_ok=True);results=[]
    kinds=['straight_2_lane','curved_2_lane','one_lane','fork_parallel','fork_diverging','intersection_preview','near_link_end','too_close','adjacent_disappears','no_return_horizon','opposite_direction']
    for kind in kinds:
        directory=args.output/'synthetic_maps'/kind;polygon=synthetic_map(directory,kind);p,a=context(directory)
        route=p.plan('source','sb');model=design();model['road_polygon_m']=polygon
        ego_s,obs_s=20.,65.
        if kind=='fork_parallel':ego_s,obs_s=30.,75.
        if kind=='near_link_end':ego_s,obs_s=90.,115.
        if kind=='too_close':ego_s,obs_s=20.,28.
        if kind=='no_return_horizon':ego_s,obs_s=20.,60.
        results.append(run_scene(kind,directory,route,'source',ego_s,obs_s,model,'SYNTHETIC_MAP_EGO_OBSTACLE_AND_VEHICLE_MODEL',args.output))
        print(kind,results[-1]['generation_status'],results[-1]['reason'],flush=True)
    record=ROOT/'local_data/drive_diagnostics/continuous_route_20261108/verification.json'
    if record.is_file() and args.map_dir.is_dir():
        route=json.loads(record.read_text())['route'];p,a=context(args.map_dir);key='A219BS010404'
        sample=a.geometry.sample(key,18.);current=a.projector.extract(route['points'],*sample['point'][:2])
        global_start=current['progress_arc_m'];model=design();model['tail_m']=3.
        native=run_scene('kcity_404_left_preview',args.map_dir,route,key,18.,global_start+25.,model,
            'REAL_KCITY_MAP_RECORDED_GLOBAL_ROUTE; SYNTHETIC_EGO_OBSTACLE_AND_VEHICLE_MODEL',args.output)
        native['route_record_sha256']=hashlib.sha256(record.read_bytes()).hexdigest();results.append(native)
        print(native['name'],native['generation_status'],native['reason'],flush=True)
    summary=dict(mode='OFFLINE_ONLY_NO_LIDAR_OR_EXECUTION_APPROVAL',results=results,ros_publishers_created=0,
        existing_global_local_or_control_modified=False)
    (args.output/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')


def plot(args):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    for file in sorted(args.output.glob('*/scene.json')):
        scene=json.loads(file.read_text());r=scene['result'];fig,(ax,metric)=plt.subplots(1,2,figsize=(15,8))
        globalp=np.asarray(scene['global_points']);localp=np.asarray(scene['local_points']);pose=scene['ego']
        # Focus on local maneuver neighborhood; global points remain original.
        ax.plot(globalp[:,0],globalp[:,1],color='#64748b',lw=1,label='Original global route')
        ax.plot(localp[:,0],localp[:,1],color='#111827',lw=3,alpha=.5,label='Original 20m local path')
        for key,p in scene['adjacent_links'].items():
            q=np.asarray(p);ax.plot(q[:,0],q[:,1],ls='--',color='#eab308',label='MGeo adjacent '+key)
        ax.scatter(*pose[:2],marker='^',color='black',s=65,label='Synthetic ego')
        ob=scene['obstacle'];x,y=ob['center_xy_m'];length,width=ob['size_m']
        ax.scatter(x,y,marker='s',s=90,color='#dc2626',label='Synthetic obstacle center')
        angle=ob.get('yaw_rad')
        if angle is None:
            gp=globalp[:,:2];station=np.r_[0,np.cumsum(np.linalg.norm(np.diff(gp,axis=0),axis=1))]
            i=min(len(gp)-2,max(0,int(np.searchsorted(station,ob['route_station_m'])-1)))
            angle=math.atan2(*(gp[i+1]-gp[i])[::-1])
        c,s=math.cos(angle),math.sin(angle)
        corners=np.array([[1,1],[1,-1],[-1,-1],[-1,1]])*[length/2,width/2]
        corners=corners@np.array([[c,s],[-s,c]])+np.array([x,y])
        ax.add_patch(Polygon(corners,closed=True,color='#dc2626',alpha=.4))
        colors=dict(ENTRY='#2563eb',PASS='#f97316',RETURN='#16a34a',ORIGINAL_FOLLOW='#a855f7')
        if r['points_xyz']:
            q=np.asarray(r['points_xyz']);arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(q[:,:2],axis=0),axis=1))]
            for phase in r['phases']:
                lo,hi=phase['start_index'],phase['end_index'];ax.plot(q[lo:hi+1,0],q[lo:hi+1,1],lw=2.5,color=colors[phase['name']],label=phase['name'])
            from edgenode_planning.apf_path_selection import path_geometry
            from scipy.interpolate import CubicSpline
            curve=CubicSpline(arc,q[:,:2]);d=curve(arc,1);dd=curve(arc,2)
            k=(d[:,0]*dd[:,1]-d[:,1]*dd[:,0])/np.linalg.norm(d,axis=1)**3
            metric.plot(arc,k,label='Curvature (1/m)');metric.axhline(r['metrics']['curvature_limit_1pm'],ls='--',color='red');metric.axhline(-r['metrics']['curvature_limit_1pm'],ls='--',color='red')
            for phase in r['phases']:metric.axvline(arc[phase['end_index']],color=colors[phase['name']],alpha=.4)
            nearby=np.vstack((q[:,:2],np.array([pose[:2],ob['center_xy_m']])))
            ax.set_xlim(nearby[:,0].min()-12,nearby[:,0].max()+12);ax.set_ylim(nearby[:,1].min()-12,nearby[:,1].max()+12)
            metric.set_title('C2 joins + unchanged curvature/steering guards\nNot active vehicle or road approval')
        else:
            metric.axis('off');reasons=sorted({a.get('reason','') for a in r['attempts']}) or [r['reason']]
            metric.text(.02,.95,'GENERATION FAILED\n\n'+r['reason']+'\n\n'+'\n'.join(reasons),va='top',wrap=True,fontsize=10)
        polygon=scene['model'].get('road_polygon_m')
        if polygon is not None:
            p=np.vstack((polygon,polygon[0]));ax.plot(p[:,0],p[:,1],color='gray',ls=':',label='Synthetic test road boundary')
        ax.set_aspect('equal',adjustable='box');ax.set_xlabel('Map X (m)');ax.set_ylabel('Map Y (m)');ax.grid(alpha=.2);ax.legend(fontsize=8)
        metric.set_xlabel('Generated path arc (m)');metric.set_ylabel('Curvature (1/m)');metric.grid(alpha=.2)
        fig.suptitle(scene['name']+' — '+r['generation_status']+'\n'+scene['provenance']+'; EXECUTION_NOT_AUTHORIZED',fontsize=10)
        fig.tight_layout();fig.savefig(file.parent/'review.png',dpi=150);fig.savefig(file.parent/'review.svg');plt.close(fig)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--map-dir',type=Path,default=ROOT/'local_data/kcity_mgeo');p.add_argument('--plot',action='store_true');args=p.parse_args()
    plot(args) if args.plot else evaluate(args)


if __name__=='__main__':main()

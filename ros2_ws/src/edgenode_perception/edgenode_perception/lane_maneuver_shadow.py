"""Evidence-gated maneuver policy. All paths are SHADOW diagnostics, never commands."""
from dataclasses import dataclass, asdict
import math
import numpy as np
from . import apf_shadow as apf
from .pedestrian_logic import projection
from .lane_maneuver_context import fresh, valid_until, digest, xy_path

STATES=('NORMAL','AVOIDANCE_CHECK','LANE_CHANGE_OUT','ADJACENT_LANE_FOLLOW','LANE_RETURN','STOP','UNKNOWN')


@dataclass(frozen=True)
class OriginSnapshot:
    lane_id: str
    route_hash: str
    map_hash: str
    route_points: tuple
    local_points: tuple
    stamp_s: float
    station_m: float


def nearest(point,path):
    p=xy_path(path);v=np.diff(p,axis=0);length=np.linalg.norm(v,axis=1)
    u=np.clip(np.sum((np.asarray(point)-p[:-1])*v,axis=1)/length**2,0,1)
    hits=p[:-1]+u[:,None]*v;i=int(np.argmin(np.linalg.norm(hits-point,axis=1)))
    station=float(np.r_[0,np.cumsum(length)][i]+u[i]*length[i])
    tangent=v[i]/length[i];normal=np.array([-tangent[1],tangent[0]])
    return station,float((np.asarray(point)-hits[i])@normal),math.atan2(tangent[1],tangent[0])


def sample_from(path,station,length=40):
    p=xy_path(path);arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
    if station+length>arc[-1]:raise ValueError('INSUFFICIENT_ROUTE_HORIZON')
    s=np.linspace(station,station+length,round(length/.25)+1)
    return np.c_[np.interp(s,arc,p[:,0]),np.interp(s,arc,p[:,1])],s-station


def connect(origin,target,ego,length=24.,horizon=40.):
    """C2 Cartesian quintic into the actual target centerline, no return bump.

    Input polylines remain immutable. Only the candidate transition is fitted;
    every sampled footprint is subsequently checked against reviewed corridors.
    """
    station,_,heading=nearest(ego[:2],origin)
    yaw_error=(ego[2]-heading+math.pi)%(2*math.pi)-math.pi
    if abs(yaw_error)>.35:raise ValueError('INITIAL_HEADING_OUTSIDE_CONNECTION_LIMIT')
    if not 1<length<horizon:raise ValueError('INVALID_CONNECTION_LENGTH')
    q,_=sample_from(origin,station,length)
    target_station,_,_=nearest(q[-1],target)
    follow,_=sample_from(target,target_station,horizon-length)
    p=xy_path(target);arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
    first=np.gradient(p,arc,axis=0);second=np.gradient(first,arc,axis=0)
    tangent=np.array([np.interp(target_station,arc,first[:,i]) for i in (0,1)])
    tangent/=np.linalg.norm(tangent)
    curvature=(first[:,0]*second[:,1]-first[:,1]*second[:,0])/np.maximum(np.linalg.norm(first,axis=1),1e-6)**3
    k=float(np.interp(target_station,arc,curvature));normal=np.array([-tangent[1],tangent[0]])
    p0=np.asarray(ego[:2]);v0=length*np.array([math.cos(ego[2]),math.sin(ego[2])])
    p1=follow[0];v1=length*tangent;a1=length**2*k*normal
    rhs=np.vstack((p1-p0-v0,v1-v0,a1))
    c3,c4,c5=np.linalg.solve(np.array([[1,1,1],[3,4,5],[6,12,20]],float),rhs)
    u=np.linspace(0,1,round(length/.25)+1)[:,None]
    transition=p0+v0*u+c3*u**3+c4*u**4+c5*u**5
    return np.vstack((transition,follow[1:]))


class LaneManeuverPolicy:
    def __init__(self):
        self.state='NORMAL';self.origin=None;self.target=None;self.blocker_ids=()
        self.last_now=None;self.invalidated=False;self.entry_time=0.;self.settle_count=0;self.last_pose_stamp=None
        self.events=[];self.resume_state=None;self.previous_side=None

    def transition(self,state,now,reason):
        if state!=self.state:
            self.events.append(dict(from_state=self.state,to_state=state,stamp_s=now,reason=reason))
            self.events=self.events[-32:];self.entry_time=now;self.settle_count=0;self.last_pose_stamp=None
        self.state=state

    def result(self,frame,reasons=(),selected=None,candidates=None,apf_result=None):
        # approved never becomes true, including fully evidenced synthetic trials.
        holding=self.state in ('STOP','UNKNOWN','AVOIDANCE_CHECK')
        return dict(schema=1,mode='SHADOW_ONLY',actuation_enabled=False,approved=False,
            state=self.state,stamp_s=frame.get('now',0.),provenance=frame.get('provenance','UNKNOWN'),
            rejection_reasons=list(reasons),shadow_feasible=selected is not None and self.state not in ('STOP','UNKNOWN'),
            candidate_kind='SAFE_STOP_CANDIDATE' if holding else self.state,
            stop_candidate=dict(hold_xy_m=list(frame.get('ego',[0.,0.])[:2]),target_speed_mps=0.,command_emitted=False) if holding else None,
            selected_points=[] if selected is None else np.asarray(selected).tolist(),candidates=candidates or {},
            apf=apf_result,original_lane_id=None if self.origin is None else self.origin.lane_id,
            target_lane_id=None if self.target is None else self.target['lane_id'],
            current_lane_id=frame.get('context',{}).get('current_lane_id'),lane_context=frame.get('context',{}),
            projection_status=frame.get('projection',{}).get('status','UNCALIBRATED'),
            origin_snapshot=None if self.origin is None else asdict(self.origin),events=list(self.events))

    def reject(self,f,reasons,state='UNKNOWN'):
        if self.state in ('LANE_CHANGE_OUT','ADJACENT_LANE_FOLLOW','LANE_RETURN'):self.resume_state=self.state
        now=f.get('now',0.)
        if not isinstance(now,(int,float)) or not math.isfinite(now):f=dict(f,now=0.);now=0.
        self.transition(state,now,reasons[0]);return self.result(f,reasons)

    def gates(self,f):
        errors=[];now=f['now']
        if f.get('frame_id')!='map':errors.append('FRAME_MISMATCH')
        for key in ('odom','local_path','global_path','lane','fusion','occupancy'):
            if not fresh(f.get('stamps',{}).get(key),now) or not f.get('receive_fresh',{}).get(key,False):errors.append(key.upper()+'_STALE_OR_MISSING')
        stamps=[f.get('stamps',{}).get(k) for k in ('odom','lane','fusion','occupancy')]
        if all(isinstance(x,(int,float)) for x in stamps) and max(stamps)-min(stamps)>.1:errors.append('SENSOR_TIME_SKEW')
        if f.get('projection',{}).get('status')!='VERIFIED':errors.append('UNCALIBRATED')
        if f.get('context',{}).get('status')!='VERIFIED':errors.append('LANE_ID_OR_MAP_CAMERA_UNKNOWN')
        fusion=f.get('fusion',{})
        if fusion.get('risk_valid') is not True or fusion.get('calibration_verified') is not True:errors.append('FUSION_RISK_UNVERIFIED')
        occ=f.get('occupancy',{})
        if occ.get('verified') is not True or not occ.get('evidence') or occ.get('frame_id')!='map':errors.append('OCCUPANCY_UNVERIFIED')
        e=f.get('evidence',{})
        if e.get('map_hash')!=f.get('context',{}).get('map_hash') or e.get('alignment_verified') is not True or not e.get('evidence') or not valid_until(e,now):errors.append('MAP_EVIDENCE_UNVERIFIED')
        if f.get('map_hash')!=e.get('map_hash'):errors.append('MAP_VERSION_MISMATCH')
        vehicle=e.get('vehicle_model',{})
        if vehicle.get('verified') is not True or not vehicle.get('evidence') or any(abs(vehicle.get(k,0)-v)>1e-6 for k,v in [('half_length_m',2.9),('half_width_m',1.4),('wheelbase_m',2.84)]):errors.append('VEHICLE_MODEL_UNVERIFIED')
        if f.get('lane',{}).get('lane_status')!='CONFIRMED_PIXEL_PAIR' or not .6<=f.get('lane',{}).get('confidence',0)<=1:errors.append('LANE_CONFIDENCE_UNKNOWN')
        return errors

    def check_path(self,points,f,from_lane=None,to_lane=None,follow_lane=None):
        reasons=[];q=xy_path(points,5);ds=np.linalg.norm(np.diff(q,axis=0),axis=1);s=np.r_[0.,np.cumsum(ds)]
        if np.linalg.norm(q[0]-np.asarray(f['ego'][:2]))>.35:reasons.append('PATH_START_NOT_AT_EGO')
        progress=np.array([nearest(point,f['global_path'])[0] for point in q])
        if np.any(np.diff(progress)<-.01):reasons.append('NO_FORWARD_PROGRESS')
        first=np.gradient(q,s,axis=0);second=np.gradient(first,s,axis=0);speed=np.linalg.norm(first,axis=1)
        k=(first[:,0]*second[:,1]-first[:,1]*second[:,0])/np.maximum(speed,1e-6)**3
        curvature=float(np.max(abs(k)));jump=float(np.max(abs(np.diff(k))))
        if np.any(speed<.5):reasons.append('PATH_REVERSAL_OR_DEGENERACY')
        if curvature>apf.LIMIT:reasons.append('STEERING_LIMIT')
        if jump>.04:reasons.append('CURVATURE_DISCONTINUITY')
        preview_speed=max(1.,min(3.,float(f.get('speed_mps',0.))))
        duration=float(s[-1]/preview_speed)
        # Steering-rate check uses curvature derivative and a conservative preview speed.
        steering=np.arctan(2.84*k)
        if np.max(abs(np.diff(steering))/np.maximum(np.diff(s)/preview_speed,1e-6))>.3:reasons.append('STEERING_RATE_LIMIT')
        e=f['evidence'];occ=f['occupancy']
        try:
            road=e['road']
            if road.get('verified') is not True or not road.get('evidence') or road.get('frame_id')!='map' or not apf.road_contains(q,road['polygon_m']):reasons.append('ROAD_CORRIDOR_UNVERIFIED_OR_EXIT')
            if occ.get('map_hash')!=f['map_hash'] or not apf.road_contains(q,occ['coverage_polygon_m']):reasons.append('OCCUPANCY_COVERAGE_INSUFFICIENT')
            prediction=occ.get('prediction_horizon_s',0)
            if not isinstance(prediction,(int,float)) or not math.isfinite(prediction) or prediction<duration:reasons.append('OCCUPANCY_PREDICTION_HORIZON')
            if to_lane:
                permissions=[p for p in e.get('permissions',[]) if p.get('from_lane')==from_lane and p.get('to_lane')==to_lane and p.get('verified') is True and p.get('allowed') is True and p.get('evidence') and p.get('valid_until_s',0)>=f['now']]
                if not any(apf.road_contains(q,p['region_polygon_m']) for p in permissions):reasons.append('LANE_CHANGE_PERMISSION_UNKNOWN_OR_REGION_EXIT')
            destination=follow_lane or to_lane
            if destination:
                corridor=e['corridors'][destination]
                segment=q if follow_lane else q[-5:]
                if corridor.get('verified') is not True or not corridor.get('evidence') or corridor.get('frame_id')!='map' or not apf.road_contains(segment,corridor['polygon_m']):reasons.append('TARGET_LANE_CORRIDOR_EXIT')
        except (KeyError,ValueError,TypeError):reasons.append('ROAD_OR_PERMISSION_GEOMETRY_MISSING')
        tracks=f['fusion'].get('tracks',[])+occ.get('tracks',[])
        if len(tracks)>64:raise ValueError('OBSTACLE_BUDGET_EXCEEDED')
        for t in tracks:
            try:
                if t.get('measurement_valid') is not True or not 0<=t.get('age_s',1)<=.5 or t.get('velocity_valid') is not True:raise ValueError('OCCUPANCY_TRACK_UNVERIFIED')
                velocity=np.asarray(t['map_velocity_mps'],float)
                if velocity.shape!=(2,) or not np.isfinite(velocity).all():raise ValueError('INVALID_OBSTACLE_VELOCITY')
                obs=apf.objects([t])[0]
                clearance=apf.footprint_clearance(q,[obs])
                if clearance<=0:reasons.append('KNOWN_OBSTACLE_COLLISION')
                # Constant-velocity reachable envelope, inflated for bounded growth.
                growth=float(t.get('uncertainty_growth_mps',math.inf))
                if not math.isfinite(growth) or growth<0:raise ValueError('OBSTACLE_PREDICTION_UNVERIFIED')
                time=s/preview_speed;centers=obs[0]+time[:,None]*velocity
                delta=centers-q;tangent=first/np.maximum(speed[:,None],1e-9);normal=np.c_[-tangent[:,1],tangent[:,0]]
                dx=np.maximum(abs(np.sum(delta*tangent,axis=1))-2.9,0);dy=np.maximum(abs(np.sum(delta*normal,axis=1))-1.4,0)
                if np.any(np.hypot(dx,dy)<=obs[1]+growth*time+.1):reasons.append('PREDICTED_OBSTACLE_COLLISION')
            except (ValueError,KeyError,TypeError) as exc:reasons.append(str(exc))
        return dict(points=q.tolist(),geometry_feasible=not reasons,rejection_reasons=sorted(set(reasons)),max_curvature_1pm=curvature,curvature_jump_1pm=jump,preview_duration_s=duration,approved=False)

    def settled(self,f,lane_id,path):
        _,lateral,heading=nearest(f['ego'][:2],path)
        error=abs((f['ego'][2]-heading+math.pi)%(2*math.pi)-math.pi)
        good=f['context'].get('current_lane_id')==lane_id and abs(lateral)<.35 and error<.08
        stamp=f['stamps']['odom']
        if stamp!=self.last_pose_stamp:
            self.settle_count=self.settle_count+1 if good else 0;self.last_pose_stamp=stamp
        return good and self.settle_count>=3 and f['now']-self.entry_time>=.3

    def evaluate(self,frame):
        try:return self._evaluate(frame)
        except (ValueError,KeyError,TypeError,IndexError,np.linalg.LinAlgError) as exc:return self.reject(frame,['INVALID_INPUT: '+str(exc)])

    def _evaluate(self,f):
        now=float(f['now'])
        if not math.isfinite(now):raise ValueError('INVALID_CLOCK')
        if self.last_now is not None and now<self.last_now:self.invalidated=True
        self.last_now=now
        if self.invalidated:return self.reject(f,['MANEUVER_EPOCH_INVALIDATED'])
        errors=self.gates(f)
        if errors:return self.reject(f,errors)
        ego=np.asarray(f['ego'],float)
        if ego.shape!=(3,) or not np.isfinite(ego).all():raise ValueError('INVALID_EGO')
        route=xy_path(f['global_path'],5);local=xy_path(f['local_path'],5)
        route_hash=digest(route.tolist())
        if self.origin and (self.origin.route_hash!=route_hash or self.origin.map_hash!=f['map_hash']):
            self.invalidated=True;return self.reject(f,['ORIGIN_ROUTE_OR_MAP_CHANGED'])
        speed=float(f.get('speed_mps',0.))
        if not math.isfinite(speed) or not 0<=speed<=20:raise ValueError('INVALID_EGO_SPEED')
        tracks=f['fusion'].get('tracks',[])
        if len(tracks)>64:raise ValueError('OBSTACLE_BUDGET_EXCEEDED')
        blockers=[]
        reference=route if self.origin is None else np.asarray(self.origin.route_points)
        ego_s,_,_=nearest(ego[:2],reference)
        local_alignment=[nearest(point,reference)[:2] for point in local]
        if any(abs(d)>.35 for _,d in local_alignment) or any(b[0]<a[0]-.01 for a,b in zip(local_alignment,local_alignment[1:])):
            return self.reject(f,['LOCAL_GLOBAL_REFERENCE_MISMATCH'])
        # Keep the operating 20m local path unchanged, but inspect its verified
        # global continuation early enough to finish a 24m lane change.
        conflict_horizon=max(40.,float(np.sum(np.linalg.norm(np.diff(local,axis=0),axis=1))))
        for t in tracks:
            if t.get('measurement_valid') is not True or not 0<=t.get('age_s',1)<=.5:return self.reject(f,['FUSION_TRACK_STALE_OR_UNVERIFIED'])
            point=t['observed_map_xy_m'];distance,station=projection(point,reference)
            if ego_s-3<=station<=ego_s+conflict_horizon and distance<=1.4+float(t.get('radius_m',.35))+float(t['uncertainty_m'])+.8:
                if t.get('pedestrian') is not True or apf.motion(t)!='STATIONARY' or t.get('velocity_valid') is not True or t.get('distance_accuracy_validated') is not True or t.get('velocity_accuracy_validated') is not True:return self.reject(f,['BLOCKER_NOT_CONFIRMED_STATIONARY_PEDESTRIAN'],'STOP')
                blockers.append(t)
        if self.origin is None:
            # Existing rolling local path remains first choice, never overwritten.
            if not blockers:
                normal=self.check_path(local,f,follow_lane=f['context']['current_lane_id'])
                if not normal['geometry_feasible']:return self.reject(f,normal['rejection_reasons'],'STOP')
                self.transition('NORMAL',now,'ORIGINAL_LOCAL_PATH_CLEAR');return self.result(f,selected=local)
            self.origin=OriginSnapshot(f['context']['current_lane_id'],route_hash,f['map_hash'],tuple(map(tuple,route)),tuple(map(tuple,local)),now,ego_s)
            self.blocker_ids=tuple(t['id'] for t in blockers)
            self.transition('AVOIDANCE_CHECK',now,'STATIONARY_PEDESTRIAN_BLOCKS_ORIGINAL_PATH')
            return self.result(f,['ASSESSING_EVIDENCE_NO_PATH_SELECTED'])
        retained={t['id']:t for t in tracks}
        if any(i not in retained for i in self.blocker_ids):return self.reject(f,['BLOCKER_DISAPPEARED_NOT_PASS_PROOF'])
        if any(apf.motion(retained[i])!='STATIONARY' for i in self.blocker_ids):return self.reject(f,['BLOCKER_MOTION_CHANGED'],'STOP')
        if self.target is None:
            candidates={};reasons=[]
            # Reuse the existing repulsive optimization for side ranking only.
            # Its built-in return bump is never the adjacent-follow trajectory.
            total=float(np.sum(np.linalg.norm(np.diff(reference,axis=0),axis=1)))
            apf_reference,_=sample_from(reference,ego_s,min(80.,total-ego_s))
            apf_result=apf.generate(apf_reference.tolist(),[retained[i] for i in self.blocker_ids],ego=ego[:2].tolist())
            for side,neighbor in f['context']['neighbors'].items():
                if neighbor.get('status')!='VERIFIED' or neighbor.get('permission')!='EVIDENCED_REGION_REQUIRED':
                    reasons.extend([side.upper()+':'+r for r in neighbor.get('reasons',['ADJACENT_LANE_UNKNOWN'])]);continue
                try:
                    points=connect(reference,neighbor['center_path_m'],ego)
                    c=self.check_path(points,f,self.origin.lane_id,neighbor['lane_id'])
                    c.update(lane_id=neighbor['lane_id'],apf_side_cost=apf_result.get('candidates',{}).get(side,{}).get('score'))
                    # Transition must finish BEFORE the blocker, not beside it.
                    first_block=min(projection(retained[i]['observed_map_xy_m'],reference)[1] for i in self.blocker_ids)
                    if ego_s+24+3>first_block:
                        c['geometry_feasible']=False;c['rejection_reasons'].append('INSUFFICIENT_CHANGE_DISTANCE_BEFORE_BLOCKER')
                    if c['apf_side_cost'] is None:
                        c['geometry_feasible']=False;c['rejection_reasons'].append('APF_SIDE_RANKING_UNAVAILABLE')
                    candidates[side]=c
                except ValueError as exc:reasons.append(side.upper()+':'+str(exc))
            viable=[(side,c) for side,c in candidates.items() if c['geometry_feasible']]
            if not viable:
                reasons+= [side+':'+r for side,c in candidates.items() for r in c['rejection_reasons']]
                self.transition('STOP',now,'NO_SAFE_ADJACENT_CANDIDATE');return self.result(f,reasons or ['NO_ADJACENT_LANE'],candidates=candidates,apf_result=apf_result)
            side,c=min(viable,key=lambda pair:pair[1]['apf_side_cost'])
            self.target=dict(f['context']['neighbors'][side]);self.previous_side=side
            self.transition('LANE_CHANGE_OUT',now,'EVIDENCED_SHADOW_CANDIDATE');return self.result(f,selected=c['points'],candidates=candidates,apf_result=apf_result)
        # During a maneuver, the observed lane must be origin or chosen target.
        if f['context']['current_lane_id'] not in (self.origin.lane_id,self.target['lane_id']):return self.reject(f,['UNEXPECTED_CURRENT_LANE'])
        if self.state in ('UNKNOWN','STOP'):
            self.transition(self.resume_state or ('ADJACENT_LANE_FOLLOW' if f['context']['current_lane_id']==self.target['lane_id'] else 'LANE_CHANGE_OUT'),now,'RECHECK_AFTER_HOLD')
            self.resume_state=None
        if self.state=='LANE_CHANGE_OUT':
            if self.settled(f,self.target['lane_id'],self.target['center_path_m']):self.transition('ADJACENT_LANE_FOLLOW',now,'TARGET_LANE_ID_AND_POSE_SETTLED')
            else:
                c=self.check_path(connect(reference,self.target['center_path_m'],ego),f,self.origin.lane_id,self.target['lane_id'])
                if not c['geometry_feasible']:return self.reject(f,c['rejection_reasons'],'STOP')
                return self.result(f,selected=c['points'],candidates={'out':c})
        if self.state=='ADJACENT_LANE_FOLLOW':
            fully_passed=all(ego_s-2.9>projection(retained[i]['observed_map_xy_m'],reference)[1]+float(retained[i].get('radius_m',.35))+float(retained[i]['uncertainty_m'])+2. for i in self.blocker_ids)
            if fully_passed:
                c=self.check_path(connect(reference,reference,ego),f,self.target['lane_id'],self.origin.lane_id)
                if c['geometry_feasible']:
                    self.transition('LANE_RETURN',now,'REAR_CLEAR_AND_RETURN_REVALIDATED');return self.result(f,selected=c['points'],candidates={'return':c})
                # No return permission/space: stay in the verified adjacent lane.
                pending=['RETURN_REJECTED:'+r for r in c['rejection_reasons']]
            else:pending=['WAITING_FOR_REAR_CLEARANCE']
            station,_,_=nearest(ego[:2],self.target['center_path_m']);follow,_=sample_from(self.target['center_path_m'],station,30.)
            if np.linalg.norm(follow[0]-ego[:2])>.35:return self.reject(f,['ADJACENT_CENTER_TRACKING_LOST'])
            c=self.check_path(follow,f,follow_lane=self.target['lane_id'])
            if not c['geometry_feasible']:return self.reject(f,c['rejection_reasons'],'STOP')
            return self.result(f,pending,selected=c['points'],candidates={'follow':c})
        if self.state=='LANE_RETURN':
            if self.settled(f,self.origin.lane_id,reference):
                normal=self.check_path(local,f,follow_lane=self.origin.lane_id)
                if not normal['geometry_feasible']:return self.reject(f,normal['rejection_reasons'],'STOP')
                # Preserve the completed immutable record in the result before reset.
                self.transition('NORMAL',now,'ORIGINAL_LANE_AND_LOCAL_PATH_REACQUIRED')
                result=self.result(f,selected=local);result['completed_origin_snapshot']=result['origin_snapshot']
                result['target_lane_id']=self.origin.lane_id
                self.origin=None;self.target=None;self.blocker_ids=();return result
            c=self.check_path(connect(reference,reference,ego),f,self.target['lane_id'],self.origin.lane_id)
            if not c['geometry_feasible']:return self.reject(f,c['rejection_reasons'],'STOP')
            return self.result(f,selected=c['points'],candidates={'return':c})
        return self.reject(f,['UNEXPECTED_STATE'])

"""Evidence-gated MORAI test policy; no ROS, no commands, no automatic reset."""
import copy,math
import numpy as np
from scipy.interpolate import CubicSpline
from .apf_bounded_search import circle_curvature
from . import apf_shadow as apf
from .apf_curvature_trajectory import generate_curvature_constrained,HARD_LIMIT
from .apf_live_reference import observed_route_window
from .lane_maneuver_shadow import LaneManeuverPolicy,nearest
from .lane_maneuver_context import digest,xy_path


class DrivePolicy:
    def __init__(self,speed_kmh=2.):
        if not math.isfinite(speed_kmh) or not 0<speed_kmh<=3:raise ValueError('SPEED_MUST_BE_IN_0_3_KMH')
        self.speed_kmh=speed_kmh;self.checker=LaneManeuverPolicy();self.armed=False;self.stopped=False;self.reason=[];self.plan=None;self.origin=None;self.last_now=None;self.completed=False;self.qualification=None

    def stop(self,reason):
        self.stopped=True;self.armed=False;self.reason=[reason] if isinstance(reason,str) else list(reason)
        return self.result('STOP',reasons=self.reason)

    def result(self,state,points=(),reasons=(),**extra):
        return dict(state=state,armed=self.armed,stop_latched=self.stopped,target_speed_kmh=self.speed_kmh if self.armed and points else 0.,selected_points=list(points),rejection_reasons=list(reasons),**extra)

    def gates(self,f):
        errors=self.checker.gates(f)+list(f.get('input_source_errors',[]))
        speed=f.get('speed_mps')
        if not isinstance(speed,(float,int)) or not math.isfinite(speed) or speed<0 or speed*3.6>3:errors.append('SPEED_OUTSIDE_TEST_LIMIT')
        if self.last_now is not None and f['now']<self.last_now:errors.append('CLOCK_REWIND')
        route=xy_path(f['global_path'],5);local=xy_path(f['local_path'],5)
        align=[nearest(point,route)[:2] for point in local]
        if any(abs(d)>.35 for _,d in align) or any(b[0]<a[0]-.01 for a,b in zip(align,align[1:])):errors.append('LOCAL_GLOBAL_REFERENCE_MISMATCH')
        for t in f['fusion'].get('tracks',[]):
            if t.get('measurement_valid') is not True or not 0<=t.get('age_s',1)<=.5:errors.append('FUSION_TRACK_UNKNOWN')
        ego=np.asarray(f['ego'],float)
        actual=np.array([ego[:2],ego[:2]+.001*np.array([math.cos(ego[2]),math.sin(ego[2])])])
        if not errors:
            if not apf.road_contains(actual,f['evidence']['road']['polygon_m']):errors.append('ACTUAL_EGO_FOOTPRINT_OUTSIDE_ROAD')
            if not apf.road_contains(actual,f['occupancy']['coverage_polygon_m']):errors.append('ACTUAL_EGO_FOOTPRINT_OUTSIDE_COVERAGE')
        return sorted(set(errors))

    def audit(self,points,f,follow_lane=None):
        q=np.asarray(points);s=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))]
        # Reuse non-geometric evidence gates on a coarse view; independently
        # inspect the entire dense path below. No geometry threshold is relaxed.
        indices=np.unique(np.linspace(0,len(q)-1,max(5,math.ceil(s[-1]/.5)+1)).astype(int))
        result=self.checker.check_path(q[indices].tolist(),f,follow_lane=follow_lane)
        spline=CubicSpline(s,q);first=spline(s,1);second=spline(s,2);norm=np.linalg.norm(first,axis=1)
        curvature=(first[:,0]*second[:,1]-first[:,1]*second[:,0])/np.maximum(norm,1e-9)**3
        peak=max(float(max(abs(curvature))),float(max(abs(circle_curvature(q)))))
        replaced={'STEERING_LIMIT','CURVATURE_DISCONTINUITY','STEERING_RATE_LIMIT','PATH_REVERSAL_OR_DEGENERACY'}
        result['rejection_reasons']=[r for r in result['rejection_reasons'] if r not in replaced]
        if peak>HARD_LIMIT:result['rejection_reasons'].append('CURVATURE_HARD_LIMIT')
        if np.any(norm<.5):result['rejection_reasons'].append('PATH_REVERSAL_OR_DEGENERACY')
        if max(abs(np.diff(curvature)))>.04:result['rejection_reasons'].append('CURVATURE_DISCONTINUITY')
        if max(abs(np.diff(np.arctan(2.84*curvature)))/np.diff(s))*max(1.,min(3.,f.get('speed_mps',0.)))>.3:result['rejection_reasons'].append('STEERING_RATE_LIMIT')
        route=xy_path(f['global_path']);rv=np.diff(route,axis=0);rl=np.linalg.norm(rv,axis=1);rs=np.r_[0.,np.cumsum(rl)];progress=[]
        for offset in range(0,len(q),128):
            delta=q[offset:offset+128,None,:]-route[None,:-1,:];u=np.clip(np.sum(delta*rv[None,:,:],axis=2)/rl[None,:]**2,0,1);distance=np.linalg.norm(delta-u[:,:,None]*rv[None,:,:],axis=2);i=np.argmin(distance,axis=1)
            progress.extend(rs[i]+u[np.arange(len(i)),i]*rl[i])
        if np.any(np.diff(progress)<-.01):result['rejection_reasons'].append('NO_FORWARD_PROGRESS')
        if not apf.road_contains(q,f['evidence']['road']['polygon_m']):result['rejection_reasons'].append('DENSE_ROAD_CORRIDOR_EXIT')
        if not apf.road_contains(q,f['occupancy']['coverage_polygon_m']):result['rejection_reasons'].append('DENSE_OCCUPANCY_COVERAGE_EXIT')
        if follow_lane and not apf.road_contains(q,f['evidence']['corridors'][follow_lane]['polygon_m']):result['rejection_reasons'].append('DENSE_CURRENT_LANE_CORRIDOR_EXIT')
        result.update(max_curvature_1pm=peak,curvature_jump_1pm=float(max(abs(np.diff(curvature)))))
        # Existing checker previews >=1m/s. Recheck at actual lower test speed.
        time=s/(self.speed_kmh/3.6)
        reasons=list(result['rejection_reasons'])
        if result['max_curvature_1pm']>HARD_LIMIT:reasons.append('CURVATURE_HARD_LIMIT')
        if f['occupancy'].get('prediction_horizon_s',0)<time[-1]:reasons.append('TEST_SPEED_OCCUPANCY_HORIZON_INSUFFICIENT')
        first=np.gradient(q,axis=0);tangent=first/np.maximum(np.linalg.norm(first,axis=1)[:,None],1e-9);normal=np.c_[-tangent[:,1],tangent[:,0]]
        clearance=[]
        all_tracks=f['fusion'].get('tracks',[])+f['occupancy'].get('tracks',[])
        if all_tracks and apf.footprint_clearance(q,apf.objects(all_tracks))<=0:reasons.append('DENSE_KNOWN_OBSTACLE_COLLISION')
        for t in f['fusion'].get('tracks',[])+f['occupancy'].get('tracks',[]):
            xy,radius=apf.objects([t])[0];velocity=np.asarray(t['map_velocity_mps']);growth=t.get('uncertainty_growth_mps',math.inf)
            if not math.isfinite(growth) or growth<0:reasons.append('OBSTACLE_PREDICTION_UNVERIFIED');continue
            centers=xy+time[:,None]*velocity;delta=centers-q
            dx=np.maximum(abs(np.sum(delta*tangent,axis=1))-apf.HALF_LENGTH_M,0);dy=np.maximum(abs(np.sum(delta*normal,axis=1))-apf.HALF_WIDTH_M,0)
            clear=np.hypot(dx,dy)-radius-growth*time-.1;clearance.append(float(min(clear)))
            if min(clear)<=0:reasons.append('TEST_SPEED_PREDICTED_COLLISION')
        result.update(geometry_feasible=not reasons,rejection_reasons=sorted(set(reasons)),minimum_predicted_clearance_m=min(clearance) if clearance else None,test_duration_s=float(time[-1]));return result

    def permissions(self,q,station,f,origin,target,out_end,return_start):
        reasons=[];e=f['evidence'];now=f['now']
        for a,b,mask in [(origin,target,station<=out_end),(target,origin,station>=return_start)]:
            if not np.any(mask):continue
            matching=[p for p in e.get('permissions',[]) if p.get('from_lane')==a and p.get('to_lane')==b and p.get('verified') is True and p.get('allowed') is True and p.get('evidence') and p.get('valid_until_s',0)>=now]
            if not any(apf.road_contains(q[mask],p['region_polygon_m']) for p in matching):reasons.append('LANE_CHANGE_PERMISSION_OR_REGION:'+a+'>'+b)
        mask=(station>=out_end)&(station<=return_start)
        if np.any(mask):
            corridor=e.get('corridors',{}).get(target,{})
            if corridor.get('verified') is not True or not corridor.get('evidence') or corridor.get('frame_id')!='map' or not apf.road_contains(q[mask],corridor['polygon_m']):reasons.append('ADJACENT_CORRIDOR_NOT_CONTAINED')
        end=e.get('corridors',{}).get(origin,{})
        if end.get('verified') is not True or not apf.road_contains(q[-5:],end['polygon_m']):reasons.append('ORIGINAL_CORRIDOR_RETURN_UNKNOWN')
        return reasons

    def proposal(self,f):
        errors=self.gates(f)
        if errors:return self.result('DISARMED',reasons=errors,candidates={})
        blockers=[];route=f['global_path'];ego_s=nearest(f['ego'][:2],route)[0]
        for t in f['fusion'].get('tracks',[]):
            station,lateral,_=nearest(t['observed_map_xy_m'],route)
            if ego_s-3<=station<=ego_s+50 and abs(lateral)<=apf.HALF_WIDTH_M+apf.objects([t])[0][1]:
                if not (t.get('pedestrian') is True and apf.motion(t)=='STATIONARY' and t.get('velocity_valid') is True and t.get('distance_accuracy_validated') is True and t.get('velocity_accuracy_validated') is True):return self.result('DISARMED',reasons=['BLOCKER_NOT_VERIFIED_STATIONARY_PERSON'],candidates={})
                blockers.append(t)
        if not blockers:return self.result('DISARMED',reasons=['REAL_STATIONARY_PERSON_PREFLIGHT_REQUIRED'],candidates={})
        candidates={};origin=f['context']['current_lane_id']
        for length in (30,40,50):
            try:ref=observed_route_window(dict(frame_id='map',points=f['local_path']),dict(frame_id='map',points=route),f['ego'],length)
            except ValueError as exc:candidates[str(length)]=dict(rejection_reasons=[str(exc)]);continue
            generated=generate_curvature_constrained(ref['points'],f['fusion']['tracks'],f['ego'])
            for side,representative in generated['candidates'].items():
                neighbor=f['context'].get('neighbors',{}).get(side,{})
                # Retain all existing generator attempts; inspect each without
                # changing APF cost or treating a representative as road approval.
                for number,c in enumerate(representative['attempts']):
                    entry=copy.deepcopy({k:v for k,v in c.items() if k!='attempts'});reasons=list(c['rejection_reasons'])
                    if neighbor.get('status')!='VERIFIED' or neighbor.get('permission')!='EVIDENCED_REGION_REQUIRED':reasons.append('ADJACENT_LANE_UNKNOWN_OR_PERMISSION_MISSING')
                    if c['geometry_feasible'] and not reasons:
                        q=np.asarray(c['points']);station=np.linspace(0,length,len(q))
                        reasons+=self.permissions(q,station,f,origin,neighbor['lane_id'],c['transition_length_m'],c['return_start_m'])
                        if not reasons:
                            audit=self.audit(q.tolist(),f);reasons+=audit['rejection_reasons'];entry['audit']=audit
                    entry.update(road_feasible=not reasons,rejection_reasons=sorted(set(reasons)),side=side,reference=ref,target_lane_id=neighbor.get('lane_id'),origin_lane_id=origin)
                    candidates[f'{length}/{side}/{number}']=entry
        viable=[c for c in candidates.values() if c.get('road_feasible')]
        if not viable:return self.result('DISARMED',reasons=['NO_FULLY_VERIFIED_FRENET_PATH'],candidates=candidates)
        chosen=min(viable,key=lambda c:c['objective'])
        self.qualification=dict(stamp_s=f['now'],route_hash=digest(f['global_path']),map_hash=f['map_hash'],provenance=f.get('provenance'))
        return self.result('PREFLIGHT_READY',points=chosen['points'],chosen=chosen,candidates=candidates,blocker_ids=[t['id'] for t in blockers])

    def arm(self,f):
        if self.stopped:return self.result('STOP',reasons=self.reason+['MANUAL_NEW_SESSION_REQUIRED'])
        if f.get('speed_mps',math.inf)>.02:return self.stop('ARM_REQUIRES_STOPPED_VEHICLE')
        try:r=self.proposal(f)
        except (ValueError,KeyError,TypeError,IndexError) as exc:return self.stop('INVALID_PREFLIGHT:'+str(exc))
        if r['state']!='PREFLIGHT_READY':
            qualified=self.qualification
            if (r['rejection_reasons']==['REAL_STATIONARY_PERSON_PREFLIGHT_REQUIRED'] and qualified
                    and 0<=f['now']-qualified['stamp_s']<=60 and qualified['route_hash']==digest(f['global_path'])
                    and qualified['map_hash']==f['map_hash'] and qualified['provenance']==f.get('provenance')):
                c=self.audit(f['local_path'],f,follow_lane=f['context']['current_lane_id'])
                if not c['geometry_feasible']:return self.stop(c['rejection_reasons'])
                self.origin=dict(route_hash=digest(f['global_path']),map_hash=f['map_hash'],local_path=copy.deepcopy(f['local_path']),blocker_ids=[])
                self.armed=True;self.completed=True;self.last_now=f['now']
                return self.result('NORMAL',points=f['local_path'],audit=c)
            return self.stop(r['rejection_reasons'])
        self.plan=copy.deepcopy(r['chosen']);self.origin=dict(route_hash=digest(f['global_path']),map_hash=f['map_hash'],local_path=copy.deepcopy(f['local_path']),blocker_ids=r['blocker_ids']);self.armed=True;self.last_now=f['now']
        return self.result('LANE_CHANGE_OUT',points=self.plan['points'],chosen=self.plan)

    def evaluate(self,f):
        if self.stopped:return self.result('STOP',reasons=self.reason)
        if not self.armed:
            try:return self.proposal(f)
            except (ValueError,KeyError,TypeError,IndexError) as exc:return self.result('DISARMED',reasons=['INVALID_PREFLIGHT:'+str(exc)],candidates={})
        try:return self._follow(f)
        except (ValueError,KeyError,TypeError,IndexError) as exc:return self.stop('INVALID_FOLLOW:'+str(exc))

    def _follow(self,f):
        errors=self.gates(f);self.last_now=f['now']
        if digest(f['global_path'])!=self.origin['route_hash'] or f['map_hash']!=self.origin['map_hash']:errors.append('IMMUTABLE_ORIGIN_CHANGED')
        if errors:return self.stop(errors)
        if self.completed:
            proposed=self.proposal(f)
            if proposed['state']=='PREFLIGHT_READY':
                self.plan=copy.deepcopy(proposed['chosen']);self.origin=dict(route_hash=digest(f['global_path']),map_hash=f['map_hash'],local_path=copy.deepcopy(f['local_path']),blocker_ids=proposed['blocker_ids']);self.completed=False
                return self.result('LANE_CHANGE_OUT',points=self.plan['points'],chosen=self.plan)
            if proposed['rejection_reasons']!=['REAL_STATIONARY_PERSON_PREFLIGHT_REQUIRED']:return self.stop(proposed['rejection_reasons'])
            c=self.audit(f['local_path'],f,follow_lane=f['context']['current_lane_id'])
            if not c['geometry_feasible']:return self.stop(c['rejection_reasons'])
            return self.result('NORMAL',points=f['local_path'],audit=c)
        plan=self.plan;full=np.asarray(plan['points']);arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(full,axis=0),axis=1))]
        progress,lateral,heading=nearest(f['ego'][:2],full)
        if abs(lateral)>.35 or abs(math.atan2(math.sin(f['ego'][2]-heading),math.cos(f['ego'][2]-heading)))>.15:return self.stop('TRACKING_POSITION_OR_HEADING_LOST')
        current=f['context']['current_lane_id']
        if current not in (plan['origin_lane_id'],plan['target_lane_id']):return self.stop('UNEXPECTED_CURRENT_LANE')
        nearest_index=int(np.argmin(np.linalg.norm(full-f['ego'][:2],axis=1)));reference_station=nearest_index/(len(full)-1)*plan['reference']['requested_length_m']
        retained={t['id']:t for t in f['fusion']['tracks']}
        if any(i not in retained or apf.motion(retained[i])!='STATIONARY' for i in self.origin['blocker_ids']):return self.stop('BLOCKER_MISSING_OR_MOTION_UNKNOWN')
        state='LANE_CHANGE_OUT' if reference_station<plan['transition_length_m'] else 'ADJACENT_LANE_FOLLOW' if reference_station<plan['return_start_m'] else 'LANE_RETURN'
        if state=='ADJACENT_LANE_FOLLOW' and current!=plan['target_lane_id']:return self.stop('ADJACENT_LANE_ID_NOT_CONFIRMED')
        if state=='LANE_RETURN':
            ego_station=nearest(f['ego'][:2],f['global_path'])[0]
            for i in self.origin['blocker_ids']:
                t=retained[i];obs_s=nearest(t['observed_map_xy_m'],f['global_path'])[0]
                if ego_station-apf.HALF_LENGTH_M<=obs_s+apf.objects([t])[0][1]+.2:return self.stop('REAR_NOT_FULLY_CLEAR')
        if arc[-1]-progress<.5 and current==plan['origin_lane_id']:
            self.completed=True;return self._follow(f)
        grid=np.linspace(progress,arc[-1],max(5,math.ceil((arc[-1]-progress)/.1)+1));remaining=np.c_[np.interp(grid,arc,full[:,0]),np.interp(grid,arc,full[:,1])]
        c=self.audit(remaining.tolist(),f)
        remaining_station=np.interp(grid,arc,np.linspace(0,plan['reference']['requested_length_m'],len(full)))
        errors=c['rejection_reasons']+self.permissions(remaining,remaining_station,f,plan['origin_lane_id'],plan['target_lane_id'],plan['transition_length_m'],plan['return_start_m'])
        if errors:return self.stop(errors)
        return self.result(state,points=remaining.tolist(),chosen=plan,audit=c,reference_station_m=reference_station,origin_snapshot=self.origin)

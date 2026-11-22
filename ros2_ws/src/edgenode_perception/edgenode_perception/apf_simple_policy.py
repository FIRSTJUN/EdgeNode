"""Lane-independent, LiDAR-qualified path policy for controlled MORAI only."""
import copy
import math
import numpy as np
from edgenode_planning.apf_path_selection import path_geometry, path_hash
from . import apf_shadow as apf
from .apf_curvature_trajectory import generate_curvature_constrained
from .apf_live_reference import observed_route_window
from .lane_maneuver_shadow import nearest
from .lane_maneuver_context import fresh
from .apf_simple_evidence import runtime_evidence_errors


class SimpleManeuverPolicy:
    def __init__(self, evidence, evidence_errors=(), speed_kmh=2.):
        self.evidence, self.evidence_errors = evidence, list(evidence_errors)
        self.speed_kmh = speed_kmh
        self.core = self
        self.stopped = False
        self.reasons = []
        self.pending = False
        self.plan = self.origin = None
        self.last_now = None
        self.progress = 0.

    def result(self, state, points=(), reasons=(), **extra):
        return dict(state=state, selected_points=list(points), rejection_reasons=list(reasons), **extra)

    def stop(self, reasons):
        self.stopped = True
        self.reasons = list(dict.fromkeys(self.reasons+list(reasons)))
        return self.result('STOP', reasons=self.reasons)

    def gates(self, f):
        errors = list(self.evidence_errors) + list(f.get('input_source_errors', []))
        now = f['now']; e = self.evidence; o = f.get('occupancy', {})
        errors+=runtime_evidence_errors(e,now)
        for key in ('odom','local_path','global_path','occupancy'):
            if not fresh(f.get('stamps',{}).get(key),now) or not f.get('receive_fresh',{}).get(key,False):
                errors.append(key.upper()+'_STALE_OR_MISSING')
        odom_stamp=f.get('stamps',{}).get('odom'); lidar_stamp=f.get('stamps',{}).get('occupancy')
        if isinstance(odom_stamp,(int,float)) and isinstance(lidar_stamp,(int,float)) and abs(odom_stamp-lidar_stamp)>.1:
            aligned=o.get('odometry_alignment',{})
            before=aligned.get('before_stamp_s',math.inf);after=aligned.get('after_stamp_s',-math.inf)
            if not before<=lidar_stamp<=after or not 0<=after-before<=.1:errors.append('SIMPLE_SENSOR_TIME_SKEW')
        if o.get('frame_id')!='map' or o.get('tf_status')!='EXACT_STAMP':
            errors.append('SIMPLE_LIDAR_TF_UNVERIFIED')
        if e and o.get('simple_qualification_sha256')!=e.get('sha256'):
            errors.append('SIMPLE_OCCUPANCY_QUALIFICATION_MISMATCH')
        if o.get('simple_verified') is not True:
            errors.append('SIMPLE_LIDAR_COVERAGE_OR_MEASUREMENT_UNVERIFIED')
        if self.last_now is not None and now<self.last_now:
            errors.append('CLOCK_REWIND')
        speed=f.get('speed_mps',math.inf)
        if not isinstance(speed,(int,float)) or not math.isfinite(speed) or not 0<=speed<=3/3.6:
            errors.append('SIMPLE_SPEED_OUTSIDE_LIMIT')
        for t in o.get('tracks',[]):
            if t.get('simple_measurement_valid') is not True or t.get('motion_classification')!='STATIC_VERIFIED' or not fresh(now-t.get('age_s',math.inf),now) or t.get('motion_candidate',{}).get('valid') is not True:
                errors.append('SIMPLE_TRACK_UNVERIFIED')
            measured=np.asarray(t.get('map_velocity_mps',[]),float)
            if t.get('motion_classification')=='MOVING' or (e and measured.shape==(2,) and np.isfinite(measured).all() and np.linalg.norm(measured)>.05):
                errors.append('SIMPLE_NONSTATIC_OBSTACLE')
            elif e and (measured.shape!=(2,) or not np.isfinite(measured).all() or np.linalg.norm(measured)+e['velocity_error_bound_mps']>.05):
                errors.append('SIMPLE_TRACK_UNVERIFIED')
        return sorted(set(errors))

    def covered(self, q, f):
        o=f['occupancy']; pose=np.asarray(o['ego_map'],float)
        if pose.shape!=(3,) or not np.isfinite(pose).all() or o.get('observed_cell_size_m')!=.5:
            return False
        c,s=math.cos(pose[2]),math.sin(pose[2]); rotation=np.array([[c,-s],[s,c]])
        p=(np.asarray(q)-pose[:2])@rotation
        cells={tuple(cell) for cell in o.get('simple_observed_cells_base',[])}
        # Conservative bounding boxes of the entire body, not just centerline.
        headings=np.arctan2(np.diff(p[:,1]),np.diff(p[:,0]));headings=np.r_[headings,headings[-1]]
        for xy,h in zip(p,headings):
            a,b=abs(math.cos(h)),abs(math.sin(h))
            # Include the allowed .35 m tracking and .15 rad heading error.
            dx,dy=3.5*a+2.2*b,3.5*b+2.2*a
            lo=np.floor((xy-[dx,dy])/.5).astype(int);hi=np.floor((xy+[dx,dy])/.5).astype(int)
            for x in range(lo[0],hi[0]+1):
                for y in range(lo[1],hi[1]+1):
                    # Only cells wholly inside the known current ego body are
                    # exempt; no unobserved region ahead/aside is called free.
                    body=self.evidence.get('actual_vehicle',{})
                    own=bool(body) and (-body['rear_extent_m']<=x*.5 and (x+1)*.5<=body['front_extent_m'] and -body['right_extent_m']<=y*.5 and (y+1)*.5<=body['left_extent_m'])
                    if not own and (x,y) not in cells:
                        self.coverage_detail=dict(first_missing_cell_base=[x,y],cell_size_m=.5)
                        return False
        self.coverage_detail=dict(fully_observed=True)
        return True

    def audit(self, points, f):
        q, peak=path_geometry(points)
        arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))]
        grid=np.linspace(0,arc[-1],max(5,math.ceil(arc[-1]/.1)+1))
        dense=np.c_[np.interp(grid,arc,q[:,0]),np.interp(grid,arc,q[:,1])]
        errors=[]
        if not self.covered(dense,f):errors.append('SIMPLE_FULL_FOOTPRINT_UNOBSERVED')
        duration=float(arc[-1]/(self.speed_kmh/3.6))
        if duration>f['occupancy'].get('simple_prediction_horizon_s',0):errors.append('SIMPLE_PREDICTION_HORIZON_INSUFFICIENT')
        objects=apf.objects(f['occupancy'].get('tracks',[])); clear=None
        if objects:
            clear=float(np.min(apf.footprint_clearances(dense,objects)))
            if clear<=0:errors.append('SIMPLE_FOOTPRINT_COLLISION')
            growth=self.evidence['uncertainty_growth_mps']+self.evidence['velocity_error_bound_mps']+max(np.linalg.norm(t['map_velocity_mps']) for t in f['occupancy']['tracks'])
            # Static assumption still has a validated growing uncertainty bound.
            source_age=max(0.,f['now']-f.get('stamps',{}).get('occupancy',f['now']))
            if clear<=growth*(duration+source_age):errors.append('SIMPLE_PREDICTED_COLLISION')
        stop=f['speed_mps']*max(1.3,self.evidence['latency_s'])+f['speed_mps']**2/(2*self.evidence['decel_mps2'])
        if arc[-1]<stop+3.5:errors.append('SIMPLE_STOPPING_PREVIEW_INSUFFICIENT')
        if np.linalg.norm(q[0]-np.asarray(f['ego'][:2]))>.35:errors.append('SIMPLE_PATH_START_LOST')
        return dict(geometry_feasible=not errors,rejection_reasons=errors,max_curvature_1pm=peak,minimum_predicted_clearance_m=clear,coverage=getattr(self,'coverage_detail',{}))

    def evaluate(self,f):
        if self.stopped:return self.result('STOP',reasons=self.reasons)
        try:return self._evaluate(f)
        except (ValueError,KeyError,TypeError,IndexError) as exc:return self.stop(['SIMPLE_INVALID_INPUT:'+str(exc)])

    def _evaluate(self,f):
        errors=self.gates(f)
        if errors:return self.stop(errors)
        self.last_now=f['now']
        hint=f.get('preview_speed_kmh',self.speed_kmh)
        if not isinstance(hint,(int,float)) or not 0<hint<=3:return self.stop(['SIMPLE_INVALID_SPEED'])
        self.speed_kmh=min(hint,self.evidence.get('max_ego_speed_mps',3/3.6)*3.6)
        if self.plan:return self.follow(f)
        route=f['global_path'];ego_s=nearest(f['ego'][:2],route)[0]
        tracks=f['occupancy']['tracks'];blockers=[]
        for t in tracks:
            station,lateral,_=nearest(t['observed_map_xy_m'],route)
            if ego_s-3<=station<=ego_s+50 and abs(lateral)<=1.4+apf.objects([t])[0][1]:blockers.append(t)
        if not blockers:
            if self.pending:return self.stop(['SIMPLE_BLOCKER_LOST_DURING_CHECK'])
            audit=self.audit(f['local_path'],f)
            if not audit['geometry_feasible']:return self.stop(audit['rejection_reasons'])
            return self.result('NORMAL',points=f['local_path'],audit=audit)
        if not self.pending:
            stop=f['speed_mps']*max(1.3,self.evidence['latency_s'])+f['speed_mps']**2/(2*self.evidence['decel_mps2'])
            gap=min(nearest(t['observed_map_xy_m'],route)[0]-ego_s-2.9-apf.objects([t])[0][1] for t in blockers)
            if gap<=stop:return self.stop(['SIMPLE_STOPPING_DISTANCE_UNSAFE'])
            self.pending=True
            return self.result('AVOIDANCE_CHECK',reasons=['SIMPLE_EVALUATING_CANDIDATES'])
        if f['speed_mps']>=.1:return self.result('AVOIDANCE_CHECK',reasons=['WAITING_FOR_MEASURED_STOP'])
        candidates={}
        generator_tracks=[dict(t,measurement_valid=t['simple_measurement_valid'],pedestrian_risk=dict(motion='STATIONARY')) for t in tracks]
        for length in (30,40,50):
            try:ref=observed_route_window(dict(frame_id='map',points=f['local_path']),dict(frame_id='map',points=route),f['ego'],length)
            except ValueError as exc:
                candidates[str(length)]=dict(road_feasible=False,rejection_reasons=[str(exc)])
                continue
            generated=generate_curvature_constrained(ref['points'],generator_tracks,f['ego'])
            for side,item in generated['candidates'].items():
                for index,c in enumerate(item['attempts']):
                    entry=copy.deepcopy(c);entry['side']=side
                    if c['geometry_feasible']:
                        try:audit=self.audit(c['points'],f)
                        except ValueError as exc:audit=dict(geometry_feasible=False,rejection_reasons=[str(exc)])
                        entry['audit']=audit
                        entry['rejection_reasons']=audit['rejection_reasons']
                    entry['road_feasible']=c['geometry_feasible'] and not entry['rejection_reasons']
                    entry['reference']=ref;candidates[f'{length}/{side}/{index}']=entry
        viable=[c for c in candidates.values() if c['road_feasible']]
        if not viable:return self.stop(['SIMPLE_NO_OBSERVED_COLLISION_FREE_RETURN_PATH']) | dict(candidates=candidates)
        self.plan=copy.deepcopy(min(viable,key=lambda c:c['objective']))
        self.origin=dict(route_hash=path_hash(route),local_path=copy.deepcopy(f['local_path']),blocker_ids=[t['id'] for t in blockers])
        self.progress=0.
        return self.result('LANE_CHANGE_OUT',points=self.plan['points'],audit=self.plan['audit'],chosen=self.plan,candidates=candidates)

    def follow(self,f):
        if path_hash(f['global_path'])!=self.origin['route_hash']:return self.stop(['SIMPLE_ORIGINAL_ROUTE_CHANGED'])
        full=np.asarray(self.plan['points']);arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(full,axis=0),axis=1))]
        progress,lateral,heading=nearest(f['ego'][:2],full)
        if abs(lateral)>.35 or abs(math.atan2(math.sin(f['ego'][2]-heading),math.cos(f['ego'][2]-heading)))>.15 or progress<self.progress-.2:
            return self.stop(['SIMPLE_TRACKING_LOST'])
        self.progress=progress
        retained={t['id']:t for t in f['occupancy']['tracks']}
        if any(i not in retained for i in self.origin['blocker_ids']):return self.stop(['SIMPLE_BLOCKER_OBSERVATION_LOST'])
        index=int(np.argmin(np.linalg.norm(full-f['ego'][:2],axis=1)))
        station=index/(len(full)-1)*self.plan['reference']['requested_length_m']
        state='LANE_CHANGE_OUT' if station<self.plan['transition_length_m'] else 'ADJACENT_LANE_FOLLOW' if station<self.plan['return_start_m'] else 'LANE_RETURN'
        if state=='LANE_RETURN':
            ego_s=nearest(f['ego'][:2],f['global_path'])[0]
            if any(ego_s-2.9<=nearest(retained[i]['observed_map_xy_m'],f['global_path'])[0]+apf.objects([retained[i]])[0][1]+.2 for i in self.origin['blocker_ids']):
                return self.stop(['SIMPLE_REAR_NOT_CLEAR'])
        if arc[-1]-progress<.5:
            _,offset,_=nearest(f['ego'][:2],f['global_path'])
            if abs(offset)>.35:return self.stop(['SIMPLE_RETURN_ALIGNMENT_LOST'])
            self.plan=None;self.pending=False
            return self._evaluate(f)
        grid=np.linspace(progress,arc[-1],max(5,math.ceil((arc[-1]-progress)/.1)+1))
        remaining=np.c_[np.interp(grid,arc,full[:,0]),np.interp(grid,arc,full[:,1])]
        audit=self.audit(remaining.tolist(),f)
        if not audit['geometry_feasible']:return self.stop(audit['rejection_reasons'])
        return self.result(state,points=remaining.tolist(),audit=audit,chosen=self.plan)

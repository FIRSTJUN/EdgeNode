"""D-owned motion model: directly observed position axes only.

A partial interval containing the predicted centre never pulls its mean toward
the interval midpoint. D37 actual paired-sensor data exposed that bias. Hidden
axes remain uncertain until directly supported by the fixed HDL64 view.
Support intervals constrain association but are not noisy point measurements.
Repeated clipping to an interval edge must not invent precise motion evidence.
"""
import math
import numpy as np
from scipy.optimize import linear_sum_assignment
from edgenode_dynamic_tracking.kinematics import Track

def measurement(observation,state):
    axes=getattr(observation,'point_axes',None)
    if axes is None:return np.array(((1.,0.,0.,0.),(0.,1.,0.,0.))),np.asarray(observation.center_xy)
    rows=[];values=[]
    for axis in axes:rows.append((*axis,0.,0.));values.append(float(np.asarray(axis)@np.asarray(observation.center_xy)))
    for axis,low,high in observation.interval_axes:
        predicted=float(np.asarray(axis)@state[:2])
        if predicted<low or predicted>high:rows.append((*axis,0.,0.));values.append(max(low,min(high,predicted)))
    return np.asarray(rows,dtype=float).reshape((-1,4)),np.asarray(values,dtype=float)

def point_measurement(observation,state):
    axes=getattr(observation,'point_axes',None)
    if axes is None:return measurement(observation,state)
    return (np.asarray([(*axis,0.,0.) for axis in axes],dtype=float).reshape((-1,4)),
            np.asarray([float(np.asarray(axis)@np.asarray(observation.center_xy)) for axis in axes]))

class RoadObstacleTracking:
    def __init__(self,measurement_std_m=.3,acceleration_std_mps2=1.5,max_missed_s=1.2,*,lateral_std_mps2=.15,heading_provider=None):
        self.lateral_var=lateral_std_mps2**2;self.heading_provider=heading_provider
        if any(isinstance(v,bool) or not math.isfinite(v) or v<=0 for v in
               (measurement_std_m,acceleration_std_mps2,max_missed_s)):raise ValueError('positive finite tracking limits required')
        self.measurement_var=measurement_std_m**2;self.acceleration_var=acceleration_std_mps2**2
        self.max_missed_ns=round(max_missed_s*1e9);self.reset()

    def reset(self):self.tracks={};self.source_ns=None;self._next_id=1;self.process_modes={};self.axis_histories={}

    def predict_track(self,track,source_ns):
        """Return the exact non-mutating prediction used by ``update``."""
        if (type(source_ns)is not int or source_ns<=0 or
                (self.source_ns is not None and source_ns<=self.source_ns)):
            raise ValueError('strictly ordered source prediction required')
        dt=(source_ns-self.source_ns)/1e9 if self.source_ns is not None else 0.
        transition=np.eye(4);transition[0,2]=transition[1,3]=dt
        gain=np.array(((dt*dt/2,0.),(0.,dt*dt/2),(dt,0.),(0.,dt)))
        process=np.eye(2)*self.acceleration_var;conditioned=False
        heading=self.heading_provider(track.state[:2]) if self.heading_provider is not None else None
        if heading is not None and track.motion=='MOVING' and track.speed_mps>.7:
            forward=np.array((math.cos(heading),math.sin(heading)));left=np.array((-forward[1],forward[0]))
            velocity=track.state[2:];alignment=float(velocity@forward)/max(.1,track.speed_mps)
            if alignment>math.cos(.15) and abs(float(velocity@left))<.3:
                process=self.acceleration_var*np.outer(forward,forward)+self.lateral_var*np.outer(left,left);conditioned=True
        return (transition@track.state,
                transition@track.covariance@transition.T+gain@process@gain.T,
                conditioned)

    def original_gate(self,track,source_ns,observation):
        """Evaluate the unchanged KF gate without advancing filter state."""
        state,covariance,conditioned=self.predict_track(track,source_ns)
        H,z=measurement(observation,state)
        if len(z)!=2:return math.inf,conditioned
        innovation=H@covariance@H.T+np.eye(2)*self.measurement_var
        residual=z-H@state
        return float(residual@np.linalg.inv(innovation)@residual),conditioned

    def fit_observed_axis_motion(self,track,observation,stamp):
        axes=getattr(observation,'point_axes',None)
        if axes is None or self.heading_provider is None:return
        heading=self.heading_provider(track.state[:2])
        if heading is None:return
        forward=np.array((math.cos(heading),math.sin(heading)))
        candidates=[]
        for axis in axes:
            axis=np.asarray(axis)
            alignment=float(axis@forward)
            if abs(alignment)>math.cos(.05):
                # A measured line axis has no physical sign.  Normalize it
                # to the native road direction before accumulating motion;
                # otherwise the same face is discarded solely because its
                # polygon vertices arrived in the opposite winding order.
                candidates.append(axis if alignment>=0. else -axis)
        if not candidates:return
        observed=candidates[0];record=self.axis_histories.get(track.identifier)
        if record is None or float(record['axis']@observed)<math.cos(.05):
            record=dict(axis=observed,rows=[]);self.axis_histories[track.identifier]=record
        axis=record['axis'];angle_bound=.5*(observation.model_length_m or 5.)*abs(float(axis[0]*observed[1]-axis[1]*observed[0]))
        record['rows'].append((stamp,float(axis@np.asarray(observation.center_xy)),angle_bound));record['rows']=record['rows'][-20:]
        rows=record['rows']
        if len(rows)<5 or stamp-rows[0][0]<400_000_000:return
        ts=np.array([(ns-rows[0][0])/1e9 for ns,_,_ in rows]);ts-=ts.mean();denominator=float(ts@ts)
        position=np.array([p for _,p,_ in rows]);position-=position.mean();velocity=float(ts@position)/denominator
        residual=position-ts*velocity
        variance=max(self.measurement_var+max(b*b for _,_,b in rows),float(residual@residual)/max(1,len(rows)-2));sigma=math.sqrt(variance/denominator)
        evidence=dict(basis='OBSERVED_POSITION_AXIS_DISPLACEMENT_NOT_FULL_2D_POINT',axis=axis.tolist(),sources=len(rows),span_s=(stamp-rows[0][0])/1e9,speed_component_mps=velocity,sigma_mps=sigma,unobserved_axis_can_never_prove_static=True)
        previous=getattr(track,'axis_motion_evidence',None);track.axis_motion_evidence=evidence
        if len(axes)==2 and len(track.history)>=5:return # retain complete 2-D evidence
        if abs(velocity)-2*sigma>.3 and track.speed_mps>.3:
            track.motion_velocity=velocity*axis;track.motion_sigma=sigma
        elif previous is not None:
            track.motion_sigma=math.inf # absence of 1-D motion is not a static proof

    def update(self,source_ns,observations,*,source_owners=None):
        self.source_part_associations=[]
        if type(source_ns) is not int or source_ns<=0 or (self.source_ns is not None and source_ns<=self.source_ns):
            raise ValueError('strictly ordered source observations required')
        if any(len(o.center_xy)!=2 or not all(math.isfinite(v) for v in o.center_xy) for o in observations):
            raise ValueError('finite map-frame object centers required')
        if source_owners is not None and (len(source_owners)!=len(observations)
                or any(owner is not None and type(owner)is not int for owner in source_owners)):
            raise ValueError('current source owner metadata must match observations')
        eligible_prior_owners=({key for key,t in self.tracks.items()
            if 0<=source_ns-t.observed_ns<=600_000_000 and t.frames>=5 and t.motion=='MOVING'}
            if source_owners is not None and getattr(self,'source_support_association',False) else set())
        self.tracks={key:t for key,t in self.tracks.items() if source_ns-t.observed_ns<=self.max_missed_ns}
        self.axis_histories={key:value for key,value in self.axis_histories.items() if key in self.tracks}
        tracks=list(self.tracks.values())
        for t in tracks:
            state,covariance,conditioned=self.predict_track(t,source_ns)
            self.process_modes[t.identifier]=conditioned
            t.state=state;t.covariance=covariance
        self.source_ns=source_ns
        cost=np.full((len(tracks),len(observations)),1e9);systems={}
        for i,t in enumerate(tracks):
            for j,o in enumerate(observations):
                # The unchanged covariance gate also covers an initially
                # unobserved position axis. A fixed 3m mean-distance gate
                # contradicts that uncertainty when a face becomes visible.
                H,z=measurement(o,t.state);systems[i,j]=(H,z)
                if len(z):
                    R=np.eye(len(z))*self.measurement_var;S=H@t.covariance@H.T+R;delta=z-H@t.state;distance=float(delta@np.linalg.inv(S)@delta)
                    if distance<=(6.635 if len(z)==1 else 9.21):cost[i,j]=distance
                else:cost[i,j]=float(np.linalg.norm(np.asarray(o.center_xy)-t.state[:2]))*.01
        matched=set()
        if cost.size:
            for i,j in zip(*linear_sum_assignment(cost)):
                if cost[i,j]>=1e9:continue
                t=tracks[i];o=observations[j];H,z=point_measurement(o,t.state)
                if len(z):
                    R=np.eye(len(z))*self.measurement_var;K=t.covariance@H.T@np.linalg.inv(H@t.covariance@H.T+R)
                    t.state=t.state+K@(z-H@t.state)
                    A=np.eye(4)-K@H;t.covariance=A@t.covariance@A.T+K@R@K.T
                t.observed_ns=source_ns;t.frames+=1;t.observation=o;matched.add(j)
                if len(z)==2:
                    t.history.append((source_ns,tuple(np.linalg.solve(H[:,:2],z))));t.history=t.history[-20:]
                    variances=dict(getattr(t,'motion_history_variances',()))
                    variances[source_ns]=self.measurement_var
                    t.motion_history_variances=[(ns,variances[ns])for ns,_ in t.history if ns in variances]
                    t.fit_motion(self.measurement_var)
                self.fit_observed_axis_motion(t,o,source_ns)
        # Two fully measured end-face hypotheses claiming one source owner are
        # ambiguous.  Do not let loop order absorb both into one car: each
        # retains its independent hypothesis.  Partial-view ownership keeps
        # its completed C/D contract and is not broadened by this rule.
        full_face_candidates={}
        if source_owners is not None and getattr(self,'source_support_association',False):
            for j,o in enumerate(observations):
                owner_id=source_owners[j]
                owner_index=next((i for i,t in enumerate(tracks)
                                  if t.identifier==owner_id),None)
                if (j not in matched and owner_id in eligible_prior_owners
                        and owner_index is not None and cost[owner_index,j]<1e9
                        and len(getattr(o,'point_axes',()))==2
                        and not getattr(o,'interval_axes',())):
                    full_face_candidates.setdefault(owner_id,[]).append(j)
        for j,o in enumerate(observations):
            if j in matched:continue
            if getattr(self,'source_support_association',False):
                owner_id=source_owners[j] if source_owners is not None else None
                owner_index=next((i for i,t in enumerate(tracks) if t.identifier==owner_id),None)
                ambiguous_full_face=(len(getattr(o,'point_axes',()))==2 and
                    len(full_face_candidates.get(owner_id,()))>1)
                if (owner_id in eligible_prior_owners and owner_index is not None
                        and cost[owner_index,j]<1e9
                        and (len(getattr(o,'point_axes',()))!=2
                             or len(full_face_candidates.get(owner_id,()))==1)):
                    from .prior_owned_view import attach_prior_owned_view
                    ownership=attach_prior_owned_view(o,tracks[owner_index],source_ns,self.heading_provider,self.process_modes)
                    if ownership:
                        self.source_part_associations.append(dict(source_ns=source_ns,owner=owner_id,
                            kind=ownership,
                            original_statistical_gate_cost=float(cost[owner_index,j]),
                            original_statistical_gate_retained=True,strict_current_body_containment=True,
                            prior_expansion_m=0.,original_collision_parts_preserved=True,
                            covariance_state_and_motion_history_unchanged_by_ownership=True))
                        continue
                from .source_association import attach_unmatched_body_part
                owner=(None if ambiguous_full_face else attach_unmatched_body_part(
                    o,self.tracks.values(),source_ns,self.heading_provider,self.process_modes))
                if owner is not None:
                    self.source_part_associations.append(dict(source_ns=source_ns,owner=owner,
                        kind='FRESH_MOVING_BODY_CONTAINS_UNMATCHED_SMALL_SURFACE',prior_expansion_m=0.,
                        original_collision_parts_preserved=True,covariance_unchanged_by_ownership=True))
                    continue
            key=self._next_id;self._next_id+=1
            covariance=np.diag((self.measurement_var,self.measurement_var,9.,9.))
            for axis,low,high in getattr(o,'interval_axes',()):
                a=np.asarray(axis);covariance[:2,:2]+=max(0.,((high-low)/2)**2-self.measurement_var)*np.outer(a,a)
            observed=getattr(o,'point_axes',None)
            history=[(source_ns,o.center_xy)] if observed is None or len(observed)==2 else []
            self.tracks[key]=Track(key,np.array((*o.center_xy,0.,0.),dtype=float),covariance,source_ns,source_ns,1,o,history=history)
            self.tracks[key].motion_history_variances=[(source_ns,self.measurement_var)]if history else []
            self.fit_observed_axis_motion(self.tracks[key],o,source_ns)
        return tuple(self.tracks.values())

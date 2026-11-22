"""Pure Pursuit steering candidates, independent of ROS and longitudinal PID."""
from dataclasses import dataclass
from bisect import bisect_right
import math


def clamp(v,lo,hi):return max(lo,min(hi,v))


def cumulative(points):
    result=[0.]
    for a,b in zip(points,points[1:]):result.append(result[-1]+math.hypot(b[0]-a[0],b[1]-a[1]))
    return result


def point_at(points,arcs,arc):
    arc=clamp(arc,0.,arcs[-1]);i=min(len(points)-2,bisect_right(arcs,arc)-1)
    while i<len(points)-2 and arcs[i+1]-arcs[i]<=1e-9:i+=1
    t=clamp((arc-arcs[i])/max(1e-9,arcs[i+1]-arcs[i]),0.,1.)
    return [a+(b-a)*t for a,b in zip(points[i],points[i+1])]


def spatial_curvature(points,current_arc,base_lookahead):
    """Max 3-point curvature on uniform 2m samples, not raw vertex spacing."""
    arcs=cumulative(points);end=min(arcs[-1],current_arc+max(8.,2*base_lookahead))
    samples=[];arc=current_arc
    while arc<end:
        samples.append(point_at(points,arcs,arc));arc+=2.
    samples.append(point_at(points,arcs,end))
    values=[]
    for a,b,c in zip(samples,samples[1:],samples[2:]):
        ab=math.dist(a[:2],b[:2]);bc=math.dist(b[:2],c[:2]);ac=math.dist(a[:2],c[:2])
        if min(ab,bc,ac)>1e-6:
            cross=(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
            values.append(abs(2*cross/(ab*bc*ac)))
    return max(values,default=0.)


def corner_preview(points,current_arc,horizon):
    """Signed first-bend preview; do not steer toward a later opposite S bend."""
    arcs=cumulative(points);start=max(0.,current_arc-2.);end=min(arcs[-1],current_arc+horizon)
    sample_arcs=[];a=start
    while a<end:sample_arcs.append(a);a+=2.
    sample_arcs.append(end)
    samples=[point_at(points,arcs,a) for a in sample_arcs];values=[]
    for i,(a,b,c) in enumerate(zip(samples,samples[1:],samples[2:]),1):
        ab=math.dist(a[:2],b[:2]);bc=math.dist(b[:2],c[:2]);ac=math.dist(a[:2],c[:2])
        if min(ab,bc,ac)>1e-6:
            k=2*((b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]))/(ab*bc*ac)
            values.append((max(0.,sample_arcs[i]-current_arc),k))
    bends=[(d,k) for d,k in values if abs(k)>=.003]
    if not bends:return dict(weighted_curvature=0.,lead_curvature=0.,bend_distance_m=None,current_curvature=0.,bend_exit_distance_m=None)
    distance,first=bends[0];cluster=[(d,k) for d,k in bends if d<=distance+6. and k*first>0]
    lead=max(cluster,key=lambda row:abs(row[1]))[1]
    weighted=max(abs(k)*max(0.,1-d/horizon)**2 for d,k in cluster)
    # Planning normally starts the local path at the current projection.
    # Without rear samples, use the nearest forward triplet (0..4m) rather
    # than incorrectly treating every apex as a straight approach.
    current=min(values,key=lambda row:row[0])[1] if values and values[0][0]<=2.+1e-9 else 0.
    # The first forward triplet is centered ~2m ahead. Fully developed near
    # curvature means we are already in the bend, not 2m before a new bend.
    if distance<=2.+1e-9 and current*lead>0 and abs(current)>=.8*abs(lead):distance=0.
    exit_distance=None;seen=False
    for i,(d,k) in enumerate(values):
        if abs(k)>=.003 and k*first>0:seen=True;continue
        if not seen:continue
        if abs(k)>=.003 and k*first<0:break  # an S-bend is not a straight exit
        if i+1<len(values) and abs(k)<.003 and abs(values[i+1][1])<.003:
            exit_distance=d;break
    return dict(weighted_curvature=weighted,lead_curvature=lead,bend_distance_m=distance,current_curvature=current,
        bend_exit_distance_m=exit_distance)


@dataclass
class SteeringDynamicsConfig:
    straight_lookahead_factor: float = 1.4
    curvature_lookahead_gain_m: float = 4.
    lookahead_filter_tau_sec: float = .25
    rate_low_speed_per_sec: float = 3.
    rate_high_speed_per_sec: float = 1.2
    speed_transition_kmh: float = 30.
    filter_tau_high_speed_sec: float = .20

    # Zero disables new approach behavior, preserving the previous C reference.
    corner_preview_distance_m: float = 0.
    corner_response_gain_m: float = 0.

    def valid(self):
        zero_allowed={'corner_preview_distance_m','corner_response_gain_m'}
        try:valid=all(isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v)
            and (v>=0 if k in zero_allowed else v>0) for k,v in vars(self).items())
        except OverflowError:return False
        return (valid
            and self.straight_lookahead_factor>=1. and self.rate_low_speed_per_sec>=self.rate_high_speed_per_sec)


class SteeringDynamics:
    """A: adaptive preview; B: A + slew; C: A + progress continuity + filter.

    C's progress lock is intentionally limited to an identical path polyline.
    Sliding local paths use existing interpolation without reusing stale indices.
    The offline comparison evaluates this limitation explicitly.
    """
    def __init__(self,config=None):self.config=config or SteeringDynamicsConfig();self.reset()

    def reset(self):
        self.lookahead=None;self.filtered_curvature=None;self.command=0.
        self.path_key=None;self.progress=None
        self.approach_curvature=0.;self.lead_curvature=0.;self.bend_distance=None;self.current_curvature=0.

    def preview(self,points,projection,base,minimum,maximum,dt):
        c=self.config
        if not c.valid() or not math.isfinite(dt):return None
        dt=max(0.,dt);alpha=-math.expm1(-dt/c.lookahead_filter_tau_sec)
        curve=spatial_curvature(points,projection['current_arc_m'],base)
        features=dict(weighted_curvature=0.,lead_curvature=0.,bend_distance_m=None,current_curvature=0.,bend_exit_distance_m=None)
        if c.corner_preview_distance_m>0:
            features=corner_preview(points,projection['current_arc_m'],c.corner_preview_distance_m)
            # Do not shrink all the way to the apex preview as soon as any
            # bend enters the horizon. A longer approach target starts PP
            # steering earlier; the full curvature reduction belongs near apex.
            transition=max(6.,2*base)
            distance=features['bend_distance_m']
            proximity=max(0.,1-distance/transition) if distance is not None else 0.
            exit_distance=features['bend_exit_distance_m']
            release=clamp(exit_distance/transition,0.,1.) if exit_distance is not None else 1.
            curve=abs(features['lead_curvature'])*proximity*proximity*release
        self.lead_curvature=features['lead_curvature'];self.bend_distance=features['bend_distance_m']
        self.current_curvature=features['current_curvature']
        if self.filtered_curvature is None:self.filtered_curvature=curve
        else:self.filtered_curvature+=alpha*(curve-self.filtered_curvature)
        fade=1-clamp(abs(self.current_curvature)/max(1e-9,abs(self.lead_curvature)),0.,1.)
        self.approach_curvature=features['weighted_curvature']*fade if c.corner_preview_distance_m>0 else 0.
        factor=c.straight_lookahead_factor/(1+c.curvature_lookahead_gain_m*self.filtered_curvature)
        desired=clamp(base*clamp(factor,.65,c.straight_lookahead_factor),minimum,maximum)
        if self.lookahead is None:self.lookahead=desired
        else:self.lookahead+=alpha*(desired-self.lookahead)
        self.lookahead=clamp(self.lookahead,minimum,maximum)
        return dict(lookahead_m=self.lookahead,path_curvature=curve,filtered_path_curvature=self.filtered_curvature,
            requested_lookahead_m=desired,curvature_factor=factor,
            corner_preview_horizon_m=c.corner_preview_distance_m,**features)

    def continuous_compute(self,pp,points,pose,lookahead):
        key=tuple(tuple(p) for p in points)
        if key!=self.path_key:self.progress=None;self.path_key=key
        result=pp.compute(points,*pose,lookahead_distance_m=lookahead)
        if result is None:return None
        if self.progress is not None and result['current_arc_m']<self.progress:
            true_path_error=result['nearest_distance_m']
            arcs=cumulative(points);start=point_at(points,arcs,self.progress)
            i=min(len(points)-2,bisect_right(arcs,self.progress)-1)
            subset=[start]+list(points[i+1:])
            result=pp.compute(subset,*pose,lookahead_distance_m=lookahead)
            if result is None:return None
            result['current_arc_m']+=self.progress;result['target_arc_m']+=self.progress
            result['nearest_segment_index']+=i;result['target_segment_index']+=i
            result['nearest_distance_m']=true_path_error
        self.progress=result['current_arc_m']
        return result

    def shape(self,raw,speed_kmh,curvature,dt,candidate='B'):
        c=self.config
        if not c.valid() or not all(math.isfinite(v) for v in (raw,speed_kmh,curvature,dt)) or speed_kmh<0:return None
        dt=max(0.,dt)
        blend=1/(1+(speed_kmh/c.speed_transition_kmh)**2)
        rate=c.rate_high_speed_per_sec+(c.rate_low_speed_per_sec-c.rate_high_speed_per_sec)*blend
        before=self.command;tau=None
        if candidate=='B':self.command+=clamp(raw-self.command,-rate*dt,rate*dt)
        elif candidate=='C':
            # Do not let a noisy PP correction shorten tau more than the
            # underlying road geometry warrants. Existing C is unchanged when
            # the new preview is disabled.
            response_curvature=min(abs(curvature),self.filtered_curvature or 0.) if c.corner_preview_distance_m>0 and c.corner_response_gain_m>0 else abs(curvature)
            tau=c.filter_tau_high_speed_sec*(.25+.75*(1-blend))/(1+2*c.curvature_lookahead_gain_m*response_curvature+c.corner_response_gain_m*self.approach_curvature)
            self.command+=(-math.expm1(-dt/tau))*(raw-self.command)
        else:self.command=raw
        return dict(command=self.command,raw_command=raw,command_delta=self.command-before,
            rate_limit_per_sec=rate if candidate=='B' else None,
            rate_limited=candidate=='B' and abs(self.command-raw)>1e-12,
            filtered=candidate=='C' and abs(self.command-raw)>1e-12,filter_tau_sec=tau)

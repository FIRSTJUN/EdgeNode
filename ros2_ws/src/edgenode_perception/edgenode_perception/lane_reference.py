"""Evidence-based reference, expiring observed width, and bounded normal offsets.

Existing detections are never replaced by an inferred boundary. Pixel-plane
normal distances remain relative hypotheses, not an uncalibrated road scale.
"""
import math
import time
import numpy as np


def empty_reference(reason='NO_REFERENCE'):
    return dict(state='UNKNOWN',reason=reason,reference=None,reference_candidates=[],
                width=dict(status='UNAVAILABLE',units=None,source=None,confidence=0.,default_width_used=False),
                virtual_boundary=None,observed_centerline_px=[],inferred_centerline_px=[],
                inferred_centerline_base_m=[],center_source='NONE',actuation_enabled=False,
                confidence_is_probability=False,semantic_verified=False)


def _curve(points):
    """Monotonic first coordinate; no extrapolation or folding through support."""
    p=np.asarray(points,float)
    if p.ndim!=2 or p.shape[1]!=2 or len(p)<6 or not np.all(np.isfinite(p)):return None
    ds=np.diff(p[:,0]);ds=ds[np.abs(ds)>1e-5]
    if len(ds)<3 or (np.any(ds>0) and np.any(ds<0)):return None
    p=p[np.argsort(p[:,0])];p=p[np.r_[True,np.diff(p[:,0])>1e-5]]
    return p if len(p)>=6 else None


def _longest_run(valid):
    indices=np.flatnonzero(valid)
    if not len(indices):return indices
    return max(np.split(indices,np.flatnonzero(np.diff(indices)>1)+1),key=len)


def normal_offset(points,profile,sign,max_curvature_product=.7):
    """Offset samples along local normals, restricted to measured width support.

    Inputs are (forward,left) plane coordinates in explicit caller units. In the
    pixel plane this is (-image_y,-image_x), a pixel isometry, not a BEV calibration.
    """
    p=_curve(points);profile=np.asarray(profile,float)
    if p is None or profile.ndim!=2 or profile.shape[1]!=2 or len(profile)<6:return None,'INSUFFICIENT_SUPPORT'
    profile=profile[np.argsort(profile[:,0])]
    lo=max(p[0,0],profile[0,0]);hi=min(p[-1,0],profile[-1,0])
    keep=(p[:,0]>=lo)&(p[:,0]<=hi);indices=np.flatnonzero(keep)
    if len(indices)<6:return None,'NO_COMMON_WIDTH_SUPPORT'
    slope=np.gradient(p[:,1],p[:,0],edge_order=2);curvature=np.abs(np.gradient(slope,p[:,0],edge_order=2))/(1+slope*slope)**1.5
    at=p[indices];width=np.interp(at[:,0],profile[:,0],profile[:,1])
    if np.any(width<=0):return None,'NONPOSITIVE_WIDTH'
    valid=np.isfinite(width)&(width*curvature[indices]<max_curvature_product)
    run=_longest_run(valid)
    if len(run)<6:return None,'OFFSET_CURVATURE_UNSAFE'
    indices=indices[run];at=p[indices];width=width[run];normal=np.column_stack((-slope[indices],np.ones(len(indices))))
    normal/=np.linalg.norm(normal,axis=1)[:,None]
    virtual=at+sign*width[:,None]*normal
    # Offset singularities/folds are not repaired by sorting or extension.
    if np.any(np.diff(virtual[:,0])<=1e-5):return None,'FOLDED_OFFSET'
    return dict(reference=at,virtual=virtual,center=(at+virtual)/2,width=width),''


def _normal_profile(left,right):
    """Batch the same 25 observed-polyline normal intersections as stage 3."""
    left=_curve(left);right=_curve(right)
    if left is None or right is None:return [],[],'INSUFFICIENT_GROUND_SUPPORT'
    lo=max(left[0,0],right[0,0]);hi=min(left[-1,0],right[-1,0])
    if hi-lo<.3:return [],[],'SHORT_COMMON_GROUND_SUPPORT'
    at=np.linspace(lo,hi,25);step=max(.01,(hi-lo)/100);a=np.maximum(lo,at-step);b=np.minimum(hi,at+step)
    center=lambda s:(np.interp(s,left[:,0],left[:,1])+np.interp(s,right[:,0],right[:,1]))/2
    slope=(center(b)-center(a))/(b-a);normal=np.column_stack((-slope,np.ones(len(at))))/np.sqrt(1+slope*slope)[:,None]
    origin=np.column_stack((at,center(at)));hits=[];found=[]
    cross=lambda x,y:x[...,0]*y[...,1]-x[...,1]*y[...,0]
    for side,positive in ((left,True),(right,False)):
        start=side[:-1];delta=side[1:]-start;denom=cross(normal[:,None,:],delta[None,:,:]);difference=start[None,:,:]-origin[:,None,:]
        lam=np.divide(cross(difference,delta[None,:,:]),denom,out=np.full(denom.shape,np.nan),where=np.abs(denom)>1e-9)
        u=np.divide(cross(difference,normal[:,None,:]),denom,out=np.full(denom.shape,np.nan),where=np.abs(denom)>1e-9)
        valid=np.isfinite(lam)&(u>=-1e-8)&(u<=1+1e-8)&((lam>0) if positive else (lam<0))
        index=np.argmin(np.where(valid,np.abs(lam),np.inf),axis=1)
        hits.append(lam[np.arange(len(at)),index]);found.append(np.any(valid,axis=1))
    valid=found[0]&found[1];widths=hits[0][valid]-hits[1][valid]
    return widths.tolist(),at[valid].tolist(),'' if len(widths)>=6 else 'INSUFFICIENT_NORMAL_INTERSECTIONS'


def _opposite_distance(points,target):
    """Point-to-observed-polyline distances for validating an offset hypothesis."""
    a=target[:-1];d=target[1:]-a;denom=np.sum(d*d,axis=1)
    v=points[:,None,:]-a[None,:,:]
    u=np.divide(np.sum(v*d,axis=2),denom[None,:],out=np.zeros(v.shape[:2]),where=denom[None,:]>1e-12)
    closest=a[None,:,:]+np.clip(u,0,1)[:,:,None]*d[None,:,:]
    return np.min(np.linalg.norm(points[:,None,:]-closest,axis=2),axis=1)


def reference_normal_profile(reference, opposite, sign):
    """Measure along the reference normal at the REFERENCE station.

    A center-normal width indexed by center station is not a reference-normal
    distance at that same station, particularly in perspective or a bend.
    Intersections must lie on observed opposite segments; no extrapolation.
    """
    p=_curve(reference); target=_curve(opposite)
    if sign not in (-1,1) or p is None or target is None:
        return None,dict(status='INSUFFICIENT_SUPPORT',intersection_count=0)
    slope=np.gradient(p[:,1],p[:,0],edge_order=2)
    normal=sign*np.column_stack((-slope,np.ones(len(p))))/np.sqrt(1+slope*slope)[:,None]
    start=target[:-1]; delta=np.diff(target,axis=0)
    cross=lambda a,b:a[...,0]*b[...,1]-a[...,1]*b[...,0]
    denom=cross(normal[:,None,:],delta[None,:,:]); diff=start[None,:,:]-p[:,None,:]
    lam=np.divide(cross(diff,delta[None,:,:]),denom,out=np.full(denom.shape,np.nan),where=np.abs(denom)>1e-9)
    u=np.divide(cross(diff,normal[:,None,:]),denom,out=np.full(denom.shape,np.nan),where=np.abs(denom)>1e-9)
    valid=np.isfinite(lam)&(lam>0)&(u>=0)&(u<=1)
    found=np.any(valid,axis=1); index=np.argmin(np.where(valid,lam,np.inf),axis=1)
    run=_longest_run(found)
    evidence=dict(status='VALID' if len(run)>=6 else 'NO_OBSERVED_NORMAL_INTERSECTION_SUPPORT',
        intersection_count=int(np.count_nonzero(found)),contiguous_count=len(run),
        reference_sample_count=len(p),normal_max_unit_error=float(np.max(np.abs(np.linalg.norm(normal,axis=1)-1))),
        station_definition='REFERENCE_FORWARD',extrapolation_used=False)
    if len(run)<6:return None,evidence
    profile=np.column_stack((p[run,0],lam[run,index[run]]))
    evidence['support_forward']=profile[[0,-1],0].tolist()
    return profile,evidence


class LaneReferenceBuilder:
    def __init__(self):self.reset()

    def reset(self):
        self.history={};self.selected=None;self.model=None;self.pending=None;self.suspended=False
        self.context=None;self.last_time=None;self.last_clock=None

    def _candidates(self,report,params):
        w,h=report['image_size'];current={};candidates=[];ed=report.get('edlines_evidence',{})
        fusion=report.get('edlines_comparison',{});suspicious={s['side'] for s in fusion.get('nonroad_edge_suspicions',[])}
        for side in ('left','right'):
            b=report[side]
            if b is None:continue
            fit=np.asarray(b.get('raw_polynomial_x_of_y_px',b['polynomial_x_of_y_px']),float)
            low,high=b['support_y_px'];yy=np.linspace(low,high,24);xx=np.polyval(fit,yy)
            angles=np.degrees(np.arctan(np.polyval(np.polyder(fit),yy)))
            prior=self.history.get(side);hits=1;shift=turn=None
            if prior is not None:
                lo=max(low,prior['low']);hi=min(high,prior['high'])
                if hi-lo>=h*.04:
                    y=np.linspace(lo,hi,12);shift=float(np.sqrt(np.mean((np.polyval(fit,y)-np.polyval(prior['fit'],y))**2)))
                    turn=float(np.median(np.abs(np.degrees(np.arctan(np.polyval(np.polyder(fit),y)))-np.degrees(np.arctan(np.polyval(np.polyder(prior['fit']),y))))))
                    if shift<=w*.025 and turn<=12:hits=prior['hits']+1
            current[side]=dict(fit=fit.copy(),low=low,high=high,hits=hits)
            comparison=fusion.get('side_comparison',{}).get(side,{})
            quality=b.get('boundary_evidence_score');quality=float(quality) if quality is not None else 0.
            chain_score=float(comparison.get('chain_score',0.));reasons=[];mark_overlap=0.
            for region in ed.get('marking_regions',[]):
                x0,y0,x1,y1=region['box_px'];overlap=float(np.mean((xx>=x0)&(xx<=x1)&(yy>=y0)&(yy<=y1)))
                if region['kind']!='TRANSVERSE_MARK_SUSPECT':mark_overlap=max(mark_overlap,overlap)
                if region['kind']=='DIAMOND_LIKE_SUSPECT' and overlap>.65 and region['edlines_support']>=3:reasons.append('CLOSED_MARK_EVIDENCE')
            if not b.get('observed') or b.get('observation_age_frames',0)!=0:reasons.append('NOT_CURRENT_OBSERVATION')
            if high-low<h*params.get('reference_min_span_ratio',.08):reasons.append('SHORT_OBSERVATION')
            if quality<.35:reasons.append('WEAK_PAINT_RIDGE')
            if ed.get('status')!='OK' or comparison.get('status')!='AGREES' or chain_score<.2:reasons.append('INSUFFICIENT_EDLINES_EVIDENCE')
            if comparison.get('common_support_fraction',0)<.35:reasons.append('SHORT_EDLINES_SUPPORT')
            if abs(fit[0])*(high-low)**2>w*.15 and np.ptp(angles)>70:reasons.append('INCONSISTENT_CURVATURE')
            if side in suspicious:reasons.append('NONROAD_EDGE_WITH_EDLINES_DISAGREEMENT')
            if hits<int(params.get('reference_confirmation_frames',2)):reasons.append('TEMPORALLY_UNCONFIRMED')
            # Mark suspicion is a recorded penalty, not a blanket rejection.
            score=math.sqrt(max(0.,quality*chain_score))*min(1.,(high-low)/(h*.16))*(1-.5*mark_overlap)
            feature=dict(side=side,status='ELIGIBLE' if not reasons else 'UNKNOWN',reasons=reasons,
                score=score,paint_score=quality,edlines_score=chain_score,support_y_px=[low,high],
                temporal_hits=hits,temporal_shift_px=shift,temporal_direction_change_deg=turn,
                marking_overlap=mark_overlap,nonroad_suspected=side in suspicious,
                edlines_chain_id=comparison.get('matched_chain_id'),edlines_position_rms_px=comparison.get('rms_distance_px'),
                edlines_direction_difference_deg=comparison.get('direction_difference_deg'),
                angular_swing_deg=float(np.ptp(angles)),quadratic_bend_px=float(abs(fit[0])*(high-low)**2),
                accepted_evidence=['CURRENT_PAINT_OBSERVATION','SUPPORTED_SPAN','EDLINES_AGREEMENT','DIRECTION_CURVATURE','TEMPORAL_CONTINUITY'] if not reasons else [],
                observation_confidence=b['confidence'],confidence_is_probability=False)
            candidates.append(feature)
        self.history=current
        eligible=[c for c in candidates if c['status']=='ELIGIBLE']
        chosen=max(eligible,key=lambda c:c['score']) if eligible else None
        previous=next((c for c in eligible if c['side']==self.selected),None)
        if previous is not None and chosen['score']<previous['score']*1.2:chosen=previous
        self.selected=None if chosen is None else chosen['side']
        return chosen,candidates

    @staticmethod
    def _plane_curves(report,projector,metric):
        curves={}
        for side in ('left','right'):
            b=report[side]
            if b is None:continue
            if metric:
                raw=report.get('ground_boundaries_base_m',{}).get(side,[])
                if len(raw)<6:continue
                points=(np.asarray(raw)-projector.origin)@np.column_stack((projector.forward,projector.left))
            else:
                if len(b['points_px'])<6:continue
                points=-np.asarray(b['points_px'])[:,::-1]
            curve=_curve(points)
            if curve is not None:curves[side]=curve
        return curves

    @staticmethod
    def _profile_change(old,new):
        a=np.asarray(old);b=np.asarray(new);lo=max(a[0,0],b[0,0]);hi=min(a[-1,0],b[-1,0])
        if hi<=lo:return None
        at=np.linspace(lo,hi,16);previous=np.interp(at,a[:,0],a[:,1]);current=np.interp(at,b[:,0],b[:,1])
        return float(np.median(np.abs(current-previous)/np.maximum(previous,1e-6)))

    def update(self,report,projector,params,frame_index,timestamp_s=None,frame_id=None):
        result=empty_reference();now=time.monotonic() if timestamp_s is None else float(timestamp_s)
        clock='MONOTONIC_REPLAY' if timestamp_s is None else 'IMAGE_STAMP'
        if not np.isfinite(now):self.reset();return empty_reference('INVALID_TIME')
        metric=(report.get('bev_status')=='VALID' and report.get('calibration_verified') and projector.calibration is not None)
        context=(tuple(report['image_size']),frame_id,report.get('bev',{}).get('calibration_sha256'),bool(metric))
        if context!=self.context or self.last_clock!=clock or (self.last_time is not None and now<self.last_time):self.reset()
        self.context=context;self.last_time=now;self.last_clock=clock
        units='METERS' if metric else 'PIXELS_RELATIVE';chosen,candidates=self._candidates(report,params)
        result['reference_candidates']=candidates;curves=self._plane_curves(report,projector,metric)
        max_frames=int(params.get('reference_width_max_age_frames',12));max_seconds=params.get('reference_width_max_age_s',.6)
        expired=self.model is not None and (frame_index-self.model['frame']>max_frames or now-self.model['time']>max_seconds)
        if expired:self.model=None;self.pending=None
        status='EXPIRED' if expired else 'NO_VALID_OBSERVED_WIDTH';update_status='NO_UPDATE';change=None
        pair=report['left'] is not None and report['right'] is not None
        geometry=report.get('lane_width_validation',{}).get('status','')
        pair_geometry_ok=geometry==('METRIC_GEOMETRY_CONSISTENT' if metric else 'RELATIVE_PIXEL_CONSISTENT')
        if pair and not pair_geometry_ok:self.suspended=True;update_status='HELD_INCONSISTENT_PAIR'
        pair_eligible=all(any(c['side']==s and c['status']=='ELIGIBLE' for c in candidates) for s in ('left','right'))
        pair_paint_ready=all(any(c['side']==s and not (set(c['reasons'])-{'TEMPORALLY_UNCONFIRMED'}) for c in candidates) for s in ('left','right'))
        if pair and pair_geometry_ok and pair_paint_ready and len(curves)==2:
            values,at,reason=_normal_profile(curves['left'],curves['right'])
            if not reason:
                profile=np.column_stack((at,values));profile=profile[np.argsort(profile[:,0])]
                if np.all(profile[:,1]>0):
                    change=self._profile_change(self.model['profile'],profile) if self.model is not None else None
                    accept=pair_eligible
                    if self.model is not None and (change is None or change>params.get('reference_width_max_change_ratio',.15)):
                        pending_change=self._profile_change(self.pending['profile'],profile) if self.pending is not None else None
                        stable=pending_change is not None and pending_change<.05 and self.pending['last_frame']==frame_index-1
                        count=self.pending['count']+1 if stable else 1;self.pending=dict(profile=profile.copy(),count=count,last_frame=frame_index)
                        accept=pair_eligible and count>=int(params.get('reference_width_change_confirmation_frames',3))
                        update_status='CONFIRMED_NEW_WIDTH_AFTER_HOLD' if accept else 'HELD_SUDDEN_CHANGE'
                    else:self.pending=None;update_status='UPDATED_FROM_OBSERVED_PAIR' if accept else 'REFERENCE_TEMPORALLY_UNCONFIRMED'
                    if accept:
                        score=min(c['score'] for c in candidates if c['status']=='ELIGIBLE')
                        permitted={};offset_errors={};normal_profiles={};normal_validation={}
                        for side,sign in (('left',-1),('right',1)):
                            target=curves['right' if side=='left' else 'left']
                            side_profile,evidence=reference_normal_profile(curves[side],target,sign)
                            normal_validation[side]=evidence
                            if side_profile is None:continue
                            normal_profiles[side]=side_profile.copy()
                            offset,why=normal_offset(curves[side],side_profile,sign)
                            if offset is not None:
                                error=float(np.median(_opposite_distance(offset['virtual'],target)/offset['width']))
                                offset_errors[side]=error
                                evidence['reproduction_error_ratio']=error
                                if error<=.15:permitted[side]=True
                                else:evidence['status']='REPRODUCTION_ERROR_EXCEEDED'
                            else:evidence['status']=why
                        self.model=dict(frame=frame_index,time=now,profile=profile.copy(),score=score,units=units,
                            source='OBSERVED_PAIR_CENTERLINE_NORMAL_PROFILE',permitted=permitted,offset_errors=offset_errors,
                            normal_profiles=normal_profiles,normal_validation=normal_validation,
                            reference_curves={s:p.copy() for s,p in curves.items()})
                        self.pending=None;self.suspended=False
        elif self.pending is not None:update_status='WIDTH_CHANGE_UNCONFIRMED'
        if self.model is not None:
            age=frame_index-self.model['frame'];age_s=now-self.model['time']
            held=self.pending is not None or self.suspended
            result['width']=dict(status='HELD_CHANGE' if held else 'VALID',units=units,
                source=self.model['source'],source_frame_index=self.model['frame'],age_frames=age,age_s=age_s,clock_source=clock,
                confidence=float(self.model['score']*max(0.,1-age/(max_frames+1))*max(0.,1-age_s/max_seconds)),
                profile=self.model['profile'].tolist(),median=float(np.median(self.model['profile'][:,1])),
                support_forward=self.model['profile'][[0,-1],0].tolist(),default_width_used=False,
                normal_offset_reference_sides=list(self.model['permitted']),offset_reproduction_error_ratio=self.model['offset_errors'],
                normal_offset_validation=self.model['normal_validation'],
                normal_offset_profile_source='OBSERVED_PAIR_REFERENCE_NORMAL_INTERSECTIONS',
                normal_offset_profile_units=units,
                reference_normal_profiles={s:p.tolist() for s,p in self.model['normal_profiles'].items()},
                update_status=update_status,change_ratio=change,semantic_verified=False)
        else:result['width'].update(status=status,units=None,update_status=update_status,change_ratio=change)
        pair_ok=pair and pair_geometry_ok
        if pair_ok:
            result.update(state='OBSERVED_PAIR',reason='CURRENT_OBSERVED_PAIR',center_source='OBSERVED_PAIR',observed_centerline_px=report['centerline_px'])
        if chosen is None:
            if not pair_ok:result['reason']='INSUFFICIENT_MULTICUE_REFERENCE_EVIDENCE'
            return result
        side=chosen['side'];boundary=report[side]
        result['reference']=dict(side=side,observed=True,status='OBSERVED',points_px=boundary['points_px'],
            support_y_px=boundary['support_y_px'],selection_evidence=chosen,confidence_is_probability=False)
        if pair_ok:return result
        result.update(state='SINGLE_REFERENCE',reason='NO_VALID_WIDTH',center_source='NONE')
        if self.model is None:result['reason']='WIDTH_'+status;return result
        if self.pending is not None or self.suspended:result['reason']='WIDTH_CHANGE_UNCONFIRMED';return result
        if side not in self.model['permitted']:result['reason']='REFERENCE_NORMAL_OFFSET_NOT_SUPPORTED_BY_OBSERVED_PAIR';return result
        if side not in curves:result['reason']='NO_VALID_REFERENCE_PLANE_SUPPORT';return result
        curve=curves[side];old=self.model['reference_curves'][side];lo=max(curve[0,0],old[0,0]);hi=min(curve[-1,0],old[-1,0])
        if hi<=lo:result['reason']='WIDTH_REFERENCE_SUPPORT_MISMATCH';return result
        at=np.linspace(lo,hi,12);shift=np.median(np.abs(np.interp(at,curve[:,0],curve[:,1])-np.interp(at,old[:,0],old[:,1])))
        limit=.5 if metric else report['image_size'][0]*.04
        if shift>limit:result['reason']='WIDTH_REFERENCE_GEOMETRY_CHANGED';return result
        offset,why=normal_offset(curve,self.model['normal_profiles'][side],-1 if side=='left' else 1)
        if offset is None:result['reason']=why;return result
        w,h=report['image_size'];polygon=np.asarray(report['roi_diagnostics']['polygon_px'])
        if metric:
            def xyz(p):return projector.origin+p[:,0,None]*projector.forward+p[:,1,None]*projector.left
            virtual_xyz=xyz(offset['virtual']);center_xyz=xyz(offset['center'])
            virtual_px,v=projector.ground_to_image(virtual_xyz,(w,h),frame_id,polygon)
            center_px,c=projector.ground_to_image(center_xyz,(w,h),frame_id,polygon)
            reference_px,r=projector.ground_to_image(xyz(offset['reference']),(w,h),frame_id,polygon);valid=v&c&r
        else:
            import cv2
            virtual_px=-offset['virtual'][:,::-1];center_px=-offset['center'][:,::-1];reference_px=-offset['reference'][:,::-1]
            valid=np.ones(len(virtual_px),bool)
            for points in (virtual_px,center_px,reference_px):
                valid &= np.all(np.isfinite(points),axis=1)&(points[:,0]>=0)&(points[:,0]<w)&(points[:,1]>=0)&(points[:,1]<h)
                valid &= np.array([cv2.pointPolygonTest(polygon.astype(np.float32),(float(x),float(y)),False)>=0 for x,y in points])
        run=_longest_run(valid)
        if len(run)<6:result['reason']='OFFSET_OUTSIDE_CURRENT_VALID_ROI';return result
        result.update(state='INFERRED_PAIR',reason='CURRENT_REFERENCE_WITH_VALID_OBSERVED_WIDTH',center_source='INFERRED_PAIR',
            inferred_centerline_px=center_px[run].tolist(),
            virtual_boundary=dict(side='right' if side=='left' else 'left',status='INFERRED',observed=False,
                points_px=virtual_px[run].tolist(),reference_points_px=reference_px[run].tolist(),
                units=units,width_source_frame_index=self.model['frame'],limited_to_current_reference_support=True,
                width_profile_definition='REFERENCE_NORMAL_INTERSECTION',
                hypothesis_only=not metric,confidence_is_probability=False))
        if metric:
            result['virtual_boundary']['points_base_m']=virtual_xyz[run].tolist();result['inferred_centerline_base_m']=center_xyz[run].tolist()
        return result

"""Relative pixel geometry and calibrated normal-distance lane-width checks.

Geometric consistency is not lane identity or road truth. Inferred/default widths
are never measurements, and uncalibrated BEV cannot authorize a metric result.
"""
import math
import numpy as np


def compare_boundary(boundary,chains,image_size):
    if boundary is None:return dict(status='NO_LEGACY_OBSERVATION',score=0.,matched_chain_id=None)
    h=image_size[1];scale=image_size[0]/640;fit=boundary.get('raw_polynomial_x_of_y_px',boundary['polynomial_x_of_y_px'])
    choices=[]
    for chain in chains:
        low=max(boundary['support_y_px'][0],chain['support_y_px'][0]);high=min(boundary['support_y_px'][1],chain['support_y_px'][1])
        if high-low<h*.02:continue
        yy=np.linspace(low,high,12);other=chain['polynomial_x_of_y_px']
        distance=float(np.sqrt(np.mean((np.polyval(fit,yy)-np.polyval(other,yy))**2)))
        angles=np.degrees(np.arctan(np.polyval(np.polyder(fit),yy)))-np.degrees(np.arctan(np.polyval(np.polyder(other),yy)))
        direction=float(np.median(np.abs(angles)));coverage=(high-low)/max(1,boundary['support_y_px'][1]-boundary['support_y_px'][0])
        score=chain['score']*math.exp(-distance/max(1,8*scale))*math.exp(-direction/20)*min(1.,coverage/.5)
        agrees=distance<=max(5*scale,chain['paint_width_px']*.65) and direction<=15 and coverage>=.25
        choices.append(dict(status='AGREES' if agrees else 'DISAGREES',score=score,matched_chain_id=chain['id'],rms_distance_px=distance,direction_difference_deg=direction,common_support_fraction=coverage,chain_score=chain['score']))
    return max(choices,key=lambda c:(c['status']=='AGREES',c['score'])) if choices else dict(status='NO_EDLINES_SUPPORT',score=0.,matched_chain_id=None)


def independent_pair(chains,image_size,lookahead):
    w,h=image_size;options=[]
    for i,a in enumerate(chains):
        for b in chains[i+1:]:
            lo=max(a['support_y_px'][0],b['support_y_px'][0]);hi=min(a['support_y_px'][1],b['support_y_px'][1])
            if hi-lo<h*.025:continue
            yy=np.linspace(lo,hi,16);af=a['polynomial_x_of_y_px'];bf=b['polynomial_x_of_y_px']
            if np.polyval(af,(lo+hi)/2)>np.polyval(bf,(lo+hi)/2):a_left,b_right=b,a;lf,rf=bf,af
            else:a_left,b_right=a,b;lf,rf=af,bf
            widths=np.polyval(rf,yy)-np.polyval(lf,yy);y=float(np.clip(lookahead,lo,hi))
            if np.any(widths<=w*.08) or np.any(widths>w*.8):continue
            if not np.polyval(lf,y)-w*.05<w/2<np.polyval(rf,y)+w*.05:continue
            trend=np.polyval(np.polyfit(yy,widths,1),yy);residual=float(np.max(np.abs(widths-trend))/np.median(widths))
            curvature=float(abs(lf[0]-rf[0])*(hi-lo)**2/np.median(widths))
            if residual>.15 or curvature>.4:continue
            score=math.sqrt(a['score']*b['score'])*math.exp(-residual-curvature)
            options.append(dict(left_chain_id=a_left['id'],right_chain_id=b_right['id'],score=score,width_px=float(np.polyval(rf,y)-np.polyval(lf,y)),at_y_px=y,width_trend_residual_ratio=residual,curvature_disagreement=curvature))
    return max(options,key=lambda o:o['score']) if options else None


def normal_widths(left,right,minimum_samples=6):
    """Intersect local centerline normals with OBSERVED piecewise-linear sides.

    Inputs are 2D plane (forward,left) points, not image pixels. No extrapolation
    beyond either observed side; nonmonotonic curves remain unsupported.
    """
    sides=[]
    for raw in (left,right):
        p=np.asarray(raw,float)
        if p.ndim!=2 or p.shape[1]!=2 or len(p)<3 or not np.all(np.isfinite(p)):return [],[],'INSUFFICIENT_GROUND_SUPPORT'
        ds=np.diff(p[:,0]);nonzero=ds[np.abs(ds)>1e-5]
        if len(nonzero)<2 or (np.any(nonzero>0) and np.any(nonzero<0)):return [],[],'NONMONOTONIC_GROUND_BOUNDARY'
        p=p[np.argsort(p[:,0])];p=p[np.r_[True,np.diff(p[:,0])>1e-5]];sides.append(p)
    left,right=sides;lo=max(left[0,0],right[0,0]);hi=min(left[-1,0],right[-1,0])
    if hi-lo<.3:return [],[],'SHORT_COMMON_GROUND_SUPPORT'
    def cross(a,b):return a[...,0]*b[...,1]-a[...,1]*b[...,0]
    widths=[];positions=[]
    for s in np.linspace(lo,hi,25):
        step=max(.01,(hi-lo)/100);a=max(lo,s-step);b=min(hi,s+step)
        center=lambda x:(np.interp(x,left[:,0],left[:,1])+np.interp(x,right[:,0],right[:,1]))/2
        slope=(center(b)-center(a))/(b-a);normal=np.array([-slope,1.])/math.sqrt(1+slope*slope);origin=np.array([s,center(s)])
        hits=[]
        for side,positive in ((left,True),(right,False)):
            start=side[:-1];delta=side[1:]-start;denom=cross(normal,delta)
            lam=np.divide(cross(start-origin,delta),denom,out=np.full(len(delta),np.nan),where=np.abs(denom)>1e-9)
            u=np.divide(cross(start-origin,normal),denom,out=np.full(len(delta),np.nan),where=np.abs(denom)>1e-9)
            good=np.isfinite(lam)&(u>=-1e-8)&(u<=1+1e-8)&((lam>0) if positive else (lam<0))
            vals=lam[good]
            hits.append(float(vals[np.argmin(np.abs(vals))]) if len(vals) else None)
        if all(v is not None for v in hits):widths.append(hits[0]-hits[1]);positions.append(float(s))
    return widths,positions,'' if len(widths)>=minimum_samples else 'INSUFFICIENT_NORMAL_INTERSECTIONS'


class LaneGeometryValidator:
    def __init__(self):
        self.previous_width=None

    def validate(self,report,projector,params):
        result=dict(scope='GEOMETRY_ONLY_NOT_LANE_IDENTITY',status='INSUFFICIENT_OBSERVED_PAIR',
                    pixel_profile=[],metric_profile_m=[],metric_width_m=None,metric_authorized=False,
                    default_width_used=False,reasons=[],confidence_is_probability=False)
        if report['left'] is None or report['right'] is None:
            self.previous_width=None;return result
        left,right=report['left'],report['right'];lo=max(left['support_y_px'][0],right['support_y_px'][0]);hi=min(left['support_y_px'][1],right['support_y_px'][1])
        if hi-lo<report['image_size'][1]*.025:
            result['reasons']=['SHORT_COMMON_SUPPORT'];self.previous_width=None;return result
        yy=np.linspace(lo,hi,25);lf=left['polynomial_x_of_y_px'];rf=right['polynomial_x_of_y_px'];widths=np.polyval(rf,yy)-np.polyval(lf,yy)
        median=float(np.median(widths));trend=np.polyval(np.polyfit(yy,widths,1),yy)
        residual=float(np.max(np.abs(widths-trend))/max(median,1e-9));curvature=float(abs(lf[0]-rf[0])*(hi-lo)**2/max(median,1e-9))
        result.update(pixel_profile=[[float(y),float(v)] for y,v in zip(yy,widths)],pixel_median_px=median,
                      perspective_width_residual_ratio=residual,curvature_disagreement=curvature,
                      pixel_definition='OBSERVED_HORIZONTAL_SEPARATION_WITH_PERSPECTIVE_TREND',temporal_width_change_ratio=None)
        if np.any(widths<=0):result['reasons'].append('CROSSING_BOUNDARIES')
        if residual>params.get('lane_geometry_max_width_residual',.15):result['reasons'].append('INCONSISTENT_PERSPECTIVE_WIDTH')
        if curvature>.4:result['reasons'].append('INCONSISTENT_BOUNDARY_CURVATURE')
        if self.previous_width is not None:
            oldlo,oldhi,oldfit=self.previous_width;low=max(lo,oldlo);high=min(hi,oldhi)
            if high-low>=report['image_size'][1]*.025:
                y=np.linspace(low,high,12);old=np.polyval(oldfit,y);new=np.polyval(np.asarray(rf)-np.asarray(lf),y)
                result['temporal_width_change_ratio']=float(np.median(np.abs(new-old)/np.maximum(np.abs(old),1)))
        result['status']='RELATIVE_PIXEL_INCONSISTENT' if result['reasons'] else 'RELATIVE_PIXEL_CONSISTENT'
        if result['temporal_width_change_ratio'] is not None and result['temporal_width_change_ratio']>.2 and not result['reasons']:result['status']='RELATIVE_PIXEL_TEMPORALLY_UNCONFIRMED'
        self.previous_width=(lo,hi,np.asarray(rf)-np.asarray(lf)) if not result['reasons'] else None
        if report.get('bev_status')!='VALID' or not report.get('calibration_verified') or projector.calibration is None:return result
        ground=report.get('ground_boundaries_base_m',{})
        if not all(len(ground.get(s,[]))>=3 for s in ('left','right')):
            result['metric_reason']='INSUFFICIENT_GROUND_SUPPORT';return result
        basis=np.column_stack((projector.forward,projector.left))
        local={s:(np.asarray(ground[s])-projector.origin)@basis for s in ('left','right')}
        values,positions,reason=normal_widths(local['left'],local['right'])
        if reason:
            result.update(status='METRIC_GEOMETRY_UNCONFIRMED',metric_reason=reason);return result
        values=np.asarray(values);median=float(np.median(values));variation=float(np.median(np.abs(values-median))/max(median,1e-9))
        metric_bad=bool(result['reasons']) or np.any(values<params.get('lane_geometry_min_width_m',1.)) or np.any(values>params.get('lane_geometry_max_width_m',8.)) or variation>.15
        result.update(status='METRIC_GEOMETRY_INCONSISTENT' if metric_bad else 'METRIC_GEOMETRY_CONSISTENT',
            metric_profile_m=[[float(s),float(width)] for s,width in zip(positions,values)],
            metric_definition='CENTERLINE_NORMAL_INTERSECTIONS_WITH_OBSERVED_GROUND_POLYLINES',metric_mad_ratio=variation,
            metric_authorized=not metric_bad,metric_width_m=None if metric_bad else median,
            metric_bounds_m=[params.get('lane_geometry_min_width_m',1.),params.get('lane_geometry_max_width_m',8.)])
        return result


def combine_evidence(report,edlines,params):
    """Annotate agreement; only positive multi-cue symbol evidence can veto.

    Lack of EDLines support, backend failure, isolated parallel lines, or temporal
    mismatch alone never discards a legacy observation.
    """
    legacy={k:report[k] for k in ('detection_mode','confidence','center_x_px','lane_status','left','right')}
    sides={s:compare_boundary(report[s],edlines['chains'],report['image_size']) for s in ('left','right')}
    pair=independent_pair(edlines['chains'],report['image_size'],report['image_size'][1]*params['lookahead_y_ratio'])
    fusion=dict(action='RETAIN_LEGACY',legacy_result=legacy,side_comparison=sides,edlines_pair=pair,
                edlines_score=max([c['score'] for c in edlines['chains']],default=0.),semantic_verified=False,
                reasons=[],confidence_is_probability=False)
    fusion['candidate_comparison']=[dict(legacy_candidate_index=i,legacy_quality=c['quality'],selection_reason=c['reason'],comparison=compare_boundary(dict(polynomial_x_of_y_px=c['fit'],support_y_px=c['support_y']),edlines['chains'],report['image_size'])) for i,c in enumerate(report.get('candidate_decisions',[]))]
    fusion['nonroad_edge_suspicions']=[]
    for side in ('left','right'):
        b=report[side]
        if b is None:continue
        fit=b.get('raw_polynomial_x_of_y_px',b['polynomial_x_of_y_px']);lo,hi=b['support_y_px'];yy=np.linspace(lo,hi,12);xx=np.polyval(fit,yy)
        angle=float(np.median(np.abs(np.degrees(np.arctan(np.polyval(np.polyder(fit),yy))))))
        if sides[side]['status']=='DISAGREES' and angle>65 and (np.max(xx)>report['image_size'][0]*.9 or np.min(xx)<report['image_size'][0]*.1):
            fusion['nonroad_edge_suspicions'].append(dict(side=side,kind='OUTER_CURB_OR_ROAD_EDGE_SUSPECT',reasons=['EDLINES_DISAGREEMENT','OUTER_LOCATION','OBLIQUE_EDGE'],semantic_verified=False))
    if edlines['status']!='OK':fusion['reasons']=[edlines['status']];return fusion
    if all(report[s] is not None and sides[s]['status']=='AGREES' for s in ('left','right')):fusion['action']='AGREEMENT_ADDS_GEOMETRIC_EVIDENCE'
    elif any(sides[s]['status']=='DISAGREES' for s in ('left','right')):fusion['action']='RETAIN_LEGACY_DISAGREEMENT'
    # A positive closed-mark shape AND >=3 actual EDLines around that shape,
    # covering a weak single boundary, are required. Stopline/text suspicion
    # alone is diagnostic because road paint may legitimately intersect a lane.
    if params.get('edlines_reject_closed_marks',True) and report['detection_mode']=='SINGLE_INFERRED_CENTER' and report['confidence']<.55:
        boundary=report['left'] or report['right'];points=np.asarray(boundary.get('raw_points_px',boundary['points_px']))
        for region in edlines['marking_regions']:
            if region['kind']!='DIAMOND_LIKE_SUSPECT' or region['edlines_support']<3 or not len(points):continue
            x0,y0,x1,y1=region['box_px'];inside=np.mean((points[:,0]>=x0)&(points[:,0]<=x1)&(points[:,1]>=y0)&(points[:,1]<=y1))
            if inside>=.7:
                fusion.update(action='REJECT_CLOSED_MARK',reasons=['POSITIVE_CLOSED_SHAPE_AND_EDLINES_SUPPORT'],rejected_region=region);break
    return fusion

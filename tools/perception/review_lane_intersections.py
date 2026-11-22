#!/usr/bin/env python3
"""Finite observed-support audit; mathematical line extensions are never lanes."""
import argparse
import hashlib
import json
from collections import Counter
from pathlib import Path
import cv2
import numpy as np
from edgenode_perception.lane_pipeline import LanePipeline,KCITY


def ray_audit(reference,target,sign,segment_keep=None):
    p=np.asarray(reference,float); p=p[np.argsort(p[:,0])]
    q=np.asarray(target,float); q=q[np.argsort(q[:,0])]
    slope=np.gradient(p[:,1],p[:,0],edge_order=2)
    n=sign*np.column_stack((-slope,np.ones(len(p))))/np.sqrt(1+slope*slope)[:,None]
    a=q[:-1]; d=np.diff(q,axis=0)
    cross=lambda x,y:x[...,0]*y[...,1]-x[...,1]*y[...,0]
    den=cross(n[:,None,:],d[None,:,:]); diff=a[None,:,:]-p[:,None,:]
    lam=np.divide(cross(diff,d[None,:,:]),den,out=np.full(den.shape,np.nan),where=np.abs(den)>1e-9)
    u=np.divide(cross(diff,n[:,None,:]),den,out=np.full(den.shape,np.nan),where=np.abs(den)>1e-9)
    valid_segment=np.ones(len(d),bool) if segment_keep is None else np.asarray(segment_keep,bool)
    finite=np.isfinite(lam)&valid_segment[None,:]
    inside=(u>=0)&(u<=1); forward=lam>0
    hits=finite&inside&forward
    chosen=np.argmin(np.where(hits,lam,np.inf),axis=1); good=np.any(hits,axis=1)
    contacts=p[good]+lam[np.flatnonzero(good),chosen[good],None]*n[good]
    return dict(reference_samples=len(p),target_observed_segments=int(valid_segment.sum()),
        forward_ray_hit_samples=int(good.sum()),
        backward_ray_hit_samples=int(np.any(finite&inside&(lam<0),axis=1).sum()),
        positive_line_extension_only_samples=int(np.any(finite&~inside&forward,axis=1).sum()),
        negative_line_extension_only_samples=int(np.any(finite&~inside&(lam<0),axis=1).sum()),
        normal_median_image_dxdy=np.median(-n[:,::-1],axis=0).tolist(),
        normal_unit_max_error=float(np.max(np.abs(np.linalg.norm(n,axis=1)-1))),
        observed_contacts_px=(-contacts[:,::-1]).tolist(),
        reference_points_px=(-p[:,::-1]).tolist(),normal_image_vectors=(-n[:,::-1]).tolist(),
        extrapolation_accepted=False)


def boundary_evidence(r,side):
    b=r[side]
    if b is None:return dict(status='NOT_OBSERVED')
    samples=np.asarray(b['observed_samples_px'],float); fit=b.get('raw_polynomial_x_of_y_px',b['polynomial_x_of_y_px'])
    residual=samples[:,0]-np.polyval(fit,samples[:,1])
    current=samples[:,0]-np.polyval(b['polynomial_x_of_y_px'],samples[:,1])
    polygon=np.asarray(r['roi_diagnostics']['polygon_px'],np.float32)
    distances=np.array([cv2.pointPolygonTest(polygon,(float(x),float(y)),True) for x,y in samples])
    return dict(status='OBSERVED_RIDGE_SAMPLES_NOT_SEMANTIC_TRUTH',support_y_px=b['support_y_px'],
        ridge_y_range_px=[float(samples[:,1].min()),float(samples[:,1].max())],ridge_samples=len(samples),
        raw_fit_ridge_rms_px=float(np.sqrt(np.mean(residual**2))),
        stabilized_fit_ridge_rms_px=float(np.sqrt(np.mean(current**2))),
        max_fit_ridge_abs_px=float(np.max(np.abs(current))),
        roi_border_within_2px_samples=int(np.count_nonzero(distances<=2)),
        roi_min_sample_distance_px=float(distances.min()),
        ridge_gaps_over_one_row_step=int(np.count_nonzero(np.diff(samples[:,1])>4.5)),
        true_lane_fit_error_px=None,semantic_verified=False)


def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--manifest',required=True); ap.add_argument('--output',required=True); a=ap.parse_args()
    out=Path(a.output); out.mkdir(parents=True,exist_ok=False)
    pipe=LanePipeline(dict(KCITY,illumination_enabled=True,dynamic_roi_enabled=True,stabilization_enabled=True,
        bev_enabled=True,bev_debug_mosaic=True,lane_edlines_enabled=True,lane_geometry_validation_enabled=True,
        lane_reference_enabled=True,edlines_roi_only=True))
    all_reports=[]; cases=[]; paths=[]; mismatch=0; exact_mismatch=0; max_delta={'center_x_px':0.,'confidence':0.}
    for i,line in enumerate(Path(a.manifest).read_text().splitlines()):
        original=json.loads(line); path=Path(original['image_path']); data=path.read_bytes()
        if hashlib.sha256(data).hexdigest()!=original['sha256']:raise ValueError('IMAGE_HASH_MISMATCH')
        image=cv2.imdecode(np.frombuffer(data,np.uint8),1); r,_=pipe.process(image,False,timestamp_s=1+i/30)
        all_reports.append(r); paths.append(path)
        prior=original['results']['after']
        exact_mismatch+=any(r[k]!=prior[k] for k in ('detection_mode','center_x_px','confidence'))
        different=r['detection_mode']!=prior['detection_mode']
        for key in max_delta:
            if r[key] is None or prior[key] is None:different|=r[key]!=prior[key]
            else:
                delta=abs(r[key]-prior[key]); max_delta[key]=max(max_delta[key],delta)
                different|=delta>1e-9
        mismatch+=different
        ref=r['lane_reference']
        if ref['state']!='SINGLE_REFERENCE':continue
        source=ref['width']['source_frame_index']-1; pair=all_reports[source]
        evidence={s:boundary_evidence(pair,s) for s in ('left','right')}
        lo=max(pair[s]['support_y_px'][0] for s in ('left','right'))
        hi=min(pair[s]['support_y_px'][1] for s in ('left','right'))
        at=np.linspace(lo,hi,24)
        tangents={s:np.column_stack((np.polyval(np.polyder(pair[s]['polynomial_x_of_y_px']),at),np.ones(len(at)))) for s in ('left','right')}
        cosine=np.sum(tangents['left']*tangents['right'],axis=1)/(np.linalg.norm(tangents['left'],axis=1)*np.linalg.norm(tangents['right'],axis=1))
        opening=float(np.median(np.rad2deg(np.arccos(np.clip(cosine,-1,1)))))
        rays={}; ridge_rays={}
        for side,sign in [('left',-1),('right',1)]:
            target='right' if side=='left' else 'left'
            p=-np.asarray(pair[side]['points_px'])[:,::-1]; q=-np.asarray(pair[target]['points_px'])[:,::-1]
            rays[side]=ray_audit(p,q,sign)
            observed=-np.asarray(pair[target]['observed_samples_px'])[:,::-1]
            observed=observed[np.argsort(observed[:,0])]
            ridge_rays[side]=ray_audit(p,observed,sign,segment_keep=np.diff(observed[:,0])<=4.5)
        case=dict(index=i,image_path=str(path),sha256=original['sha256'],source_index=source,
            source_image_path=str(paths[source]),current_boundaries={s:boundary_evidence(r,s) for s in ('left','right')},
            source_boundaries=evidence,source_common_y_px=[lo,hi] if hi>=lo else None,
            source_boundary_tangent_opening_deg=opening,
            current_common_y_px=None,current_opposite_observation_available=False,
            source_roi=pair['roi_diagnostics'],current_roi=r['roi_diagnostics'],
            bev_status=pair['bev_status'],bev_projection_applied=False,bev_observation_loss_samples=0,
            fitted_polyline_ray_audit=rays,observed_ridge_segment_ray_audit=ridge_rays,
            causes=['CURRENT_OPPOSITE_BOUNDARY_NOT_OBSERVED','NO_POSITIVE_NORMAL_INTERSECTION_IN_SOURCE_OBSERVED_SUPPORT'],
            roi_outside_paint_ground_truth='UNKNOWN',true_lane_fit_error_px=None,
            normal_width_status='UNKNOWN',virtual_boundary=None)
        cases.append(case)
        # Draw only measured support and short normal arrows, never polynomial extension.
        for label,scene,frame in [('current',r,image),('source',pair,cv2.imread(str(paths[source])))]:
            picture=frame.copy(); cv2.polylines(picture,[np.asarray(scene['roi_diagnostics']['polygon_px'],np.int32)],True,(180,100,180),1)
            for side,color in [('left',(255,130,0)),('right',(0,230,0))]:
                b=scene[side]
                if b is None:continue
                cv2.polylines(picture,[np.rint(b['points_px']).astype(np.int32)],False,color,2)
                for x,y in b['observed_samples_px']:cv2.circle(picture,(round(x),round(y)),2,(0,255,255),-1)
                points=-np.asarray(b['points_px'])[:,::-1]; points=points[np.argsort(points[:,0])]
                slope=np.gradient(points[:,1],points[:,0],edge_order=2)
                n=(-1 if side=='left' else 1)*np.column_stack((-slope,np.ones(len(points))))/np.sqrt(1+slope*slope)[:,None]
                for j in range(2,len(points),7):
                    uv=-points[j,::-1]; end=uv-18*n[j,::-1]
                    cv2.arrowedLine(picture,tuple(np.rint(uv).astype(int)),tuple(np.rint(end).astype(int)),(0,0,255),1,tipLength=.25)
            cv2.putText(picture,f'{i:04d} {label} UNKNOWN; arrows=normals',(5,25),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,0,255),1)
            cv2.imwrite(str(out/f'{i:04d}_{label}.jpg'),picture)
    (out/'cases.json').write_text(json.dumps(cases,indent=2,allow_nan=False))
    summary=dict(frames=len(all_reports),single_frames=len(cases),raw_detection_mismatches=mismatch,
        exact_float_mismatch_frames=exact_mismatch,max_absolute_float_difference=max_delta,
        numerical_replay_comparison_tolerance=1e-9,
        common_source_support_frames=sum(c['source_common_y_px'] is not None for c in cases),
        current_opposite_missing_frames=len(cases),
        source_fitted_normal_hit_counts={s:[c['fitted_polyline_ray_audit'][s]['forward_ray_hit_samples'] for c in cases] for s in ('left','right')},
        source_ridge_normal_hit_counts={s:[c['observed_ridge_segment_ray_audit'][s]['forward_ray_hit_samples'] for c in cases] for s in ('left','right')},
        actual_virtual_successes=0,real_lane_accuracy=None,actuation_enabled=False)
    (out/'summary.json').write_text(json.dumps(summary,indent=2)); print(json.dumps(summary,indent=2))


if __name__=='__main__':main()

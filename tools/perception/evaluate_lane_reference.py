#!/usr/bin/env python3
"""Deterministic synthetic reference/occlusion/jump/expiry replay with pixel truth.

Fixture labels/geometry apply only to generated images, not to recorded MORAI.
"""
import argparse,importlib.util,json,sys,time
from collections import Counter
from pathlib import Path
import cv2,numpy as np
from edgenode_perception.lane_pipeline import LanePipeline,KCITY
from edgenode_perception.lane_reference import _opposite_distance


def main():
    p=argparse.ArgumentParser();p.add_argument('--baseline',required=True);p.add_argument('--output',required=True);p.add_argument('--baseline-reference',action='store_true');a=p.parse_args()
    out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
    base=Path(a.baseline)/'edgenode_perception';spec=importlib.util.spec_from_file_location('reference_before',base/'__init__.py',submodule_search_locations=[str(base)])
    mod=importlib.util.module_from_spec(spec);sys.modules[spec.name]=mod;spec.loader.exec_module(mod)
    from reference_before.lane_pipeline import LanePipeline as Before,KCITY as BeforeKCITY
    shared=dict(illumination_enabled=True,dynamic_roi_enabled=True,stabilization_enabled=True,bev_enabled=True,bev_debug_mosaic=True,lane_edlines_enabled=True,lane_geometry_validation_enabled=True)
    rows=[]
    for kind in ('straight','curve'):
        before_shared=dict(shared,lane_reference_enabled=True,edlines_roi_only=True) if a.baseline_reference else shared
        pipes=dict(before=Before(dict(BeforeKCITY,**before_shared)),after=LanePipeline(dict(KCITY,**shared,lane_reference_enabled=True,edlines_roi_only=True)))
        program=[('both',120,4),('left',120,5),('right',120,5),('blank',120,2),('both',120,4),('partial_left',120,3),('both',180,5),('left',180,16),('pavement',180,3)]
        frame=0
        for scenario,width,count in program:
            for repeat in range(count):
                im=np.full((480,640,3),65,np.uint8);yy=np.linspace(195,337,160)
                leftx=240+( .001*(yy-265)**2 if kind=='curve' else np.zeros(len(yy)))
                slope=.002*(yy-265) if kind=='curve' else np.zeros(len(yy));den=np.sqrt(1+slope*slope)
                truth=dict(left=np.column_stack((leftx,yy)),right=np.column_stack((leftx+width/den,yy-width*slope/den)))
                if scenario not in ('blank','pavement'):
                    for side,color in [('left',(20,200,230)),('right',(240,240,240))]:
                        if scenario in ('left','partial_left') and side=='right':continue
                        if scenario=='right' and side=='left':continue
                        cv2.polylines(im,[np.rint(truth[side]).astype(np.int32)],False,color,9)
                    if scenario=='partial_left':im[225:250,:]=65
                if scenario=='pavement':cv2.rectangle(im,(430,200),(639,330),(240,240,240),-1)
                results={}
                for name,pipe in pipes.items():
                    started=time.perf_counter()
                    r,picture=pipe.process(im,True,timestamp_s=1+frame/30) if name=='after' else pipe.process(im,True)
                    r['wall_processing_ms']=(time.perf_counter()-started)*1000;results[name]=r
                    if repeat in (0,count-1):
                        cv2.putText(picture,'SYNTHETIC '+kind+' '+scenario,(8,450),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,150,255),2)
                        cv2.imwrite(str(out/f'{kind}_{frame:03d}_{scenario}_{name}.jpg'),picture)
                ref=results['after']['lane_reference'];virtual=ref['virtual_boundary'];error=None
                if virtual is not None:
                    target=truth[virtual['side']]
                    error=float(np.median(_opposite_distance(np.asarray(virtual['points_px']),target)))
                before_virtual=results['before'].get('lane_reference',{}).get('virtual_boundary')
                before_error=None if before_virtual is None else float(np.median(_opposite_distance(
                    np.asarray(before_virtual['points_px']),truth[before_virtual['side']])))
                rows.append(dict(kind=kind,scenario=scenario,frame=frame,truth_scope='SYNTHETIC_PIXEL_GEOMETRY_ONLY',
                    known_width_relative_pixels=width,virtual_to_latent_boundary_median_px=error,
                    before_virtual_to_latent_boundary_median_px=before_error,results=results));frame+=1
    summary=dict(frames=len(rows),real_accuracy_claim=False,actuation_enabled=False,groups={})
    for kind in ('straight','curve'):
        for scenario in {r['scenario'] for r in rows}:
            group=[r for r in rows if r['kind']==kind and r['scenario']==scenario]
            errors=[r['virtual_to_latent_boundary_median_px'] for r in group if r['virtual_to_latent_boundary_median_px'] is not None]
            before_errors=[r['before_virtual_to_latent_boundary_median_px'] for r in group if r['before_virtual_to_latent_boundary_median_px'] is not None]
            summary['groups'][kind+'/'+scenario]=dict(frames=len(group),legacy_modes=dict(Counter(r['results']['before']['detection_mode'] for r in group)),
                current_modes=dict(Counter(r['results']['after']['detection_mode'] for r in group)),
                reference_states=dict(Counter(r['results']['after']['lane_reference']['state'] for r in group)),
                reasons=dict(Counter(r['results']['after']['lane_reference']['reason'] for r in group)),
                width_states=dict(Counter(r['results']['after']['lane_reference']['width']['status'] for r in group)),
                before_reference_states=dict(Counter(r['results']['before'].get('lane_reference',{}).get('state','UNAVAILABLE') for r in group)),
                before_synthetic_median_distance_px=float(np.median(before_errors)) if before_errors else None,
                inferred_frames=len(errors),synthetic_median_distance_px=float(np.median(errors)) if errors else None)
    (out/'frames.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in rows))
    (out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
if __name__=='__main__':main()

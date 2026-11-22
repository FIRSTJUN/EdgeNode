"""Camera/mask/observations/BEV diagnostic mosaic; never invents a ground scale."""
import cv2
import numpy as np


def title(image,text):
    cv2.rectangle(image,(0,0),(image.shape[1]-1,30),(15,15,15),-1)
    cv2.putText(image,text,(8,21),cv2.FONT_HERSHEY_SIMPLEX,.47,(255,255,255),1)
    return image


def bev_panel(image,bev,valid,state,report,projector,frame_id,polygon):
    h,w=image.shape[:2]
    if bev is None or state['status']!='VALID':
        panel=np.zeros_like(image)
        title(panel,'BEV: UNCALIBRATED - NO METRIC GEOMETRY')
        text=state.get('reason','NO_VERIFIED_CALIBRATION')
        for i in range(0,len(text),65):cv2.putText(panel,text[i:i+65],(8,65+i//65*23),cv2.FONT_HERSHEY_SIMPLEX,.43,(0,170,255),1)
        return panel
    picture=bev.copy()
    g=projector.grid;m=g['meters_per_pixel']
    def raster(s,t):return np.array([(g['left_max_m']-t)/m-.5,(g['forward_max_m']-s)/m-.5])
    for s in np.arange(np.ceil(g['forward_min_m']/5)*5,g['forward_max_m']+.001,5):
        y=round(raster(s,0)[1]);cv2.line(picture,(0,y),(picture.shape[1]-1,y),(65,65,65),1)
        cv2.putText(picture,f'F={s:g}m',(3,max(12,y-2)),cv2.FONT_HERSHEY_SIMPLEX,.32,(200,200,200),1)
    for t in np.arange(np.ceil(g['left_min_m']),g['left_max_m']+.001,1):
        x=round(raster(0,t)[0]);cv2.line(picture,(x,0),(x,picture.shape[0]-1),(50,50,50),1)
    # base_link origin projected onto the validated plane basis, not guessed road height.
    vehicle=(-projector.origin)@np.column_stack((projector.forward,projector.left))
    v=raster(*vehicle)
    if 0<=v[0]<picture.shape[1] and 0<=v[1]<picture.shape[0]:
        cv2.drawMarker(picture,tuple(np.rint(v).astype(int)),(255,255,255),cv2.MARKER_CROSS,12,2)
    else:cv2.putText(picture,'base_link origin outside raster',(3,picture.shape[0]-8),cv2.FONT_HERSHEY_SIMPLEX,.31,(255,255,255),1)
    # Historical calibration controls are landmarks only in their identified source image.
    evidence=projector.calibration['validation']
    matched=bool(evidence.get('reference_image_sha256')) and report.get('source_image_sha256')==evidence['reference_image_sha256']
    if matched:
        controls=np.asarray(evidence['ground_control_base_m'])
        local=(controls-projector.origin)@np.column_stack((projector.forward,projector.left))
        for i,(s,t) in enumerate(local):
            u=raster(s,t)
            if 0<=u[0]<picture.shape[1] and 0<=u[1]<picture.shape[0]:
                at=tuple(np.rint(u).astype(int));cv2.drawMarker(picture,at,(255,0,255),cv2.MARKER_CROSS,8,1)
                cv2.putText(picture,str(i),at,cv2.FONT_HERSHEY_SIMPLEX,.3,(255,0,255),1)
    contours,_=cv2.findContours(valid,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(picture,contours,-1,(0,200,0),1)
    for side,color in [('left',(0,255,255)),('right',(255,128,0))]:
        b=report[side]
        if b is None or not b['points_px']:continue
        uv,good=projector.image_to_bev(b['points_px'],(w,h),frame_id,polygon)
        # Draw only contiguous valid runs; do not bridge rejected/invalid points.
        start=None
        for index in range(len(good)+1):
            if index<len(good) and good[index] and start is None:start=index
            if start is not None and (index==len(good) or not good[index]):
                if index-start>=2:cv2.polylines(picture,[np.round(uv[start:index]).astype(np.int32)],False,color,2)
                start=None
    reference=report.get('lane_reference',{})
    virtual=reference.get('virtual_boundary')
    if virtual and virtual.get('units')=='METERS':
        uv,good=projector.image_to_bev(virtual['points_px'],(w,h),frame_id,polygon)
        for run in np.split(np.flatnonzero(good),np.flatnonzero(np.diff(np.flatnonzero(good))>1)+1):
            if len(run)>=2:_dashed(picture,uv[run],(0,140,255))
    width=report.get('lane_width_m')
    label='width UNKNOWN' if width is None else f'normal width {width:.3f}m'
    cv2.putText(picture,label,(3,80),cv2.FONT_HERSHEY_SIMPLEX,.33,(255,255,255),1)
    if not matched:cv2.putText(picture,'No controls matched to this image',(3,96),cv2.FONT_HERSHEY_SIMPLEX,.3,(180,180,180),1)
    scale=min(w/picture.shape[1],h/picture.shape[0])
    scaled=cv2.resize(picture,(max(1,round(picture.shape[1]*scale)),max(1,round(picture.shape[0]*scale))),interpolation=cv2.INTER_AREA)
    panel=np.zeros_like(image);x=(w-scaled.shape[1])//2;y=(h-scaled.shape[0])//2
    panel[y:y+scaled.shape[0],x:x+scaled.shape[1]]=scaled
    scope='SYNTHETIC TEST' if state.get('calibration_scope')=='SYNTHETIC_TEST' else 'VALID'
    return title(panel,f"BEV {scope} native {projector.grid['meters_per_pixel']:.3f} m/px; green=valid")


def edlines_overlay(picture,report):
    """Magenta tracker curves, cyan EDLines edges, green paint chains, red suspects."""
    out=picture.copy();h,w=out.shape[:2]
    for c in report.get('candidate_decisions',[]):
        yy=np.linspace(*c['support_y'],24);xx=np.polyval(c['fit'],yy);inside=(xx>=0)&(xx<w)
        pts=np.column_stack((xx[inside],yy[inside])).astype(np.int32)
        if len(pts)>1:cv2.polylines(out,[pts],False,(200,0,200),1)
    evidence=report.get('edlines_evidence',{})
    for s in evidence.get('segments',[]):cv2.line(out,tuple(np.round(s['points_px'][0]).astype(int)),tuple(np.round(s['points_px'][1]).astype(int)),(255,255,0),1)
    for c in evidence.get('chains',[]):cv2.polylines(out,[np.asarray(c['points_px'],np.int32)],False,(0,200,0),1)
    for r in evidence.get('marking_regions',[]):
        x0,y0,x1,y1=map(round,r['box_px']);cv2.rectangle(out,(x0,y0),(x1,y1),(0,0,255),1)
        label={'DIAMOND_LIKE_SUSPECT':'diamond?','TRANSVERSE_MARK_SUSPECT':'stopline?','BRANCHED_TEXT_OR_ARROW_SUSPECT':'text/arrow?','TEXT_OR_COMPLEX_MARK_SUSPECT':'text/mark?'}.get(r['kind'],'mark?')
        cv2.putText(out,label,(max(0,x0),max(35,y0-3)),cv2.FONT_HERSHEY_SIMPLEX,.32,(0,0,255),1)
    return out


def _dashed(image,points,color,thickness=2):
    points=np.asarray(points,np.int32)
    for i in range(0,len(points)-1,4):
        part=points[i:min(i+3,len(points))]
        if len(part)>=2:cv2.polylines(image,[part],False,color,thickness)


def reference_overlay(picture,report):
    out=picture.copy();h,w=out.shape[:2];result=report['lane_reference'];reference=result['reference'];virtual=result['virtual_boundary']
    if result['observed_centerline_px']:cv2.polylines(out,[np.asarray(result['observed_centerline_px'],np.int32)],False,(0,255,0),2)
    if reference:cv2.polylines(out,[np.asarray(reference['points_px'],np.int32)],False,(255,255,255),3)
    if virtual:_dashed(out,virtual['points_px'],(0,165,255),2)
    if result['inferred_centerline_px']:_dashed(out,result['inferred_centerline_px'],(255,0,255),2)
    cv2.rectangle(out,(0,h-111),(w-1,h-16),(15,15,15),-1)
    width=result['width']
    if reference:
        evidence=reference['selection_evidence']
        selection=f"reference={reference['side']} paint={evidence['paint_score']:.2f} ED={evidence['edlines_score']:.2f} hits={evidence['temporal_hits']}"
    else:
        reasons=[reason for c in result['reference_candidates'] for reason in c['reasons']]
        reason='NONROAD_EDGE_WITH_EDLINES_DISAGREEMENT' if 'NONROAD_EDGE_WITH_EDLINES_DISAGREEMENT' in reasons else (reasons[0] if reasons else 'NO_CURRENT_OBSERVATION')
        selection='reference=UNKNOWN: '+reason
    number=f"{width['median']:.2f}" if width.get('median') is not None else 'UNKNOWN'
    lines=[result['state']+' '+result['reason'],selection,
           'width='+number+' '+str(width['units'] or '')+' '+width['status']+' pair_age='+str(width.get('age_frames','-')),
           'white=reference orange dashed=inferred magenta=inferred center green=observed center']
    for i,line in enumerate(lines):cv2.putText(out,line,(8,h-94+i*21),cv2.FONT_HERSHEY_SIMPLEX,.35,(255,255,255),1)
    return out


def mosaic(image,mask,overlay,bev,valid,state,report,projector,frame_id,polygon):
    h,w=image.shape[:2];original=title(image.copy(),'ORIGINAL CAMERA')
    pre=cv2.cvtColor(mask,cv2.COLOR_GRAY2BGR);cv2.polylines(pre,polygon,True,(255,255,0),1)
    if 'edlines_evidence' in report:
        pre=edlines_overlay(pre,report)
        pre=title(pre,'MASK: magenta=tracker cyan=EDLines green=paint red=suspects')
    else:pre=title(pre,'PREPROCESSING + DYNAMIC ROI (cyan)')
    observed=overlay.copy()
    for side in ('left','right'):
        b=report[side]
        if b and b.get('temporal_filter_applied'):
            cv2.polylines(observed,[np.asarray(b['points_px'],np.int32)],False,(0,255,0),1)
    if 'edlines_evidence' in report:
        cv2.rectangle(observed,(0,h-111),(w-1,h-16),(15,15,15),-1)
    fusion=report.get('edlines_comparison',{})
    if fusion.get('action')=='REJECT_CLOSED_MARK':
        for side in ('left','right'):
            b=fusion['legacy_result'][side]
            if b:cv2.polylines(observed,[np.asarray(b['points_px'],np.int32)],False,(0,0,255),3)
    for suspect in fusion.get('nonroad_edge_suspicions',[]):
        b=report[suspect['side']]
        if b:
            cv2.polylines(observed,[np.asarray(b['points_px'],np.int32)],False,(0,140,255),2)
            cv2.putText(observed,'curb? retained: evidence disagreement',(8,h-92),cv2.FONT_HERSHEY_SIMPLEX,.38,(0,140,255),1)
    width=report.get('lane_width_px');metric=report.get('lane_width_m')
    label=f"confidence={report['confidence']:.3f} width="+(f'{width:.1f}px' if width is not None else 'UNKNOWN')
    if metric is not None:label+=f' / {metric:.2f}m'
    cv2.putText(observed,label,(8,h-32),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,255,255),1)
    if 'lane_width_validation' in report:
        status=report['lane_width_validation']['status'];action=fusion.get('action','')
        cv2.putText(observed,status,(8,h-52),cv2.FONT_HERSHEY_SIMPLEX,.39,(0,255,255),1)
        cv2.putText(observed,action,(8,h-72),cv2.FONT_HERSHEY_SIMPLEX,.36,(255,255,0),1)
        if report['left'] and report['right']:
            y=int(report['effective_y_px']);l=int(np.polyval(report['left']['polynomial_x_of_y_px'],y));r=int(np.polyval(report['right']['polynomial_x_of_y_px'],y))
            cv2.line(observed,(l,y),(r,y),(0,255,255),1)
    if 'lane_reference' in report:
        observed=reference_overlay(observed,report)
        observed=title(observed,'OBSERVED solid; REFERENCE white; INFERRED dashed')
    else:observed=title(observed,'OBSERVED: yellow/blue raw; green temporal fit; red rejected')
    panel=bev_panel(image,bev,valid,state,report,projector,frame_id,polygon)
    return np.vstack((np.hstack((original,pre)),np.hstack((observed,panel)))),panel

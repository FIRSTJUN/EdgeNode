"""Real OpenCV EdgeDrawing/EDLines evidence; no implicit substitute detector.

Edges are not lane centers. Paired edges require bilateral paint contrast before
forming independent center chains. All semantic labels remain heuristic suspects.
"""
import math
import time
import cv2
import numpy as np


class EDLinesEvidence:
    def __init__(self):
        self.detector=None
        self.previous=[]
        self.previous_shape=None
        factory=getattr(getattr(cv2,'ximgproc',None),'createEdgeDrawing',None)
        try:
            if factory is not None:self.detector=factory()
        except (cv2.error,AttributeError):pass

    @staticmethod
    def _line_x(line,y):
        a,b=line['points_px']
        return a[0]+(b[0]-a[0])*(y-a[1])/(b[1]-a[1])

    @staticmethod
    def _regions(mask,segments):
        h,w=mask.shape;regions=[]
        contours,_=cv2.findContours(mask,cv2.RETR_LIST,cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            x,y,bw,bh=cv2.boundingRect(contour)
            if not (w*.025<=bw<=w*.38 and h*.025<=bh<=h*.3):continue
            polygon=cv2.approxPolyDP(contour,cv2.arcLength(contour,True)*.035,True).reshape(-1,2)
            if len(polygon)!=4 or not cv2.isContourConvex(polygon):
                density=cv2.contourArea(contour)/max(1,bw*bh)
                count=sum(x-4<=s['midpoint_px'][0]<=x+bw+4 and y-4<=s['midpoint_px'][1]<=y+bh+4 for s in segments)
                if 6<=len(polygon)<=24 and .12<density<.85 and count>=2:
                    regions.append(dict(kind='TEXT_OR_COMPLEX_MARK_SUSPECT',box_px=[x,y,x+bw,y+bh],edlines_support=count,semantic_verified=False))
                continue
            px=(polygon[:,0]-x)/max(bw-1,1);py=(polygon[:,1]-y)/max(bh-1,1)
            # A diamond has a top/bottom near the middle and a left/right near
            # the middle. Rectangles and straight paint strips do not suffice.
            diamond=(abs(px[np.argmin(py)]-.5)<.28 and abs(px[np.argmax(py)]-.5)<.28 and
                     abs(py[np.argmin(px)]-.5)<.28 and abs(py[np.argmax(px)]-.5)<.28)
            if diamond:
                count=sum(x-4<=s['midpoint_px'][0]<=x+bw+4 and y-4<=s['midpoint_px'][1]<=y+bh+4 for s in segments)
                regions.append(dict(kind='DIAMOND_LIKE_SUSPECT',box_px=[x,y,x+bw,y+bh],edlines_support=count,semantic_verified=False))
        for segment in segments:
            if segment['length_px']>=w*.22 and abs(segment['angle_from_vertical_deg'])>75:
                a,b=segment['points_px'];pad=max(3,w/640*5)
                regions.append(dict(kind='TRANSVERSE_MARK_SUSPECT',box_px=[min(a[0],b[0])-pad,min(a[1],b[1])-pad,max(a[0],b[0])+pad,max(a[1],b[1])+pad],edlines_support=1,semantic_verified=False))
        # Endpoint junctions expose branched letters/arrows without pretending
        # to recognize text. They are annotation only, never an automatic veto.
        if segments:
            ends=np.array([s['points_px'] for s in segments])
            distances=np.linalg.norm(ends[:,None,:,None,:]-ends[None,:,None,:,:],axis=-1).min(axis=(2,3))
            for i,a in enumerate(segments):a['connected_segment_ids']=[segments[j]['id'] for j in np.flatnonzero(distances[i]<=w/640*7) if i!=j]
            visited=set()
            for i in range(len(segments)):
                if i in visited:continue
                pending=[i];group=[]
                while pending:
                    j=pending.pop()
                    if j in visited:continue
                    visited.add(j);group.append(j);pending.extend(k for k in np.flatnonzero(distances[j]<=w/640*7) if k not in visited)
                if len(group)<4 or max(len(segments[j]['connected_segment_ids']) for j in group)<3:continue
                points=ends[group].reshape(-1,2);low=points.min(axis=0);high=points.max(axis=0)
                if w*.025<high[0]-low[0]<w*.32 and h*.025<high[1]-low[1]<h*.25:
                    regions.append(dict(kind='BRANCHED_TEXT_OR_ARROW_SUSPECT',box_px=[*low.tolist(),*high.tolist()],edlines_support=len(group),semantic_verified=False))
        return regions[:32]

    def extract(self,image,mask,polygon,params):
        started=time.perf_counter();h,w=mask.shape;scale=w/640
        result=dict(backend='OPENCV_EDLINES',opencv_version=cv2.__version__,status='UNAVAILABLE',
                    reason='MISSING_XIMGPROC_EDGEDRAWING',segments=[],chains=[],rejected_chains=[],
                    marking_regions=[],processing_ms=0.,confidence_is_probability=False,actuation_enabled=False)
        if self.detector is None:
            self.previous=[];self.previous_shape=None
            return result
        try:
            resize=min(1.,640/w,480/h);full_dw=max(1,round(w*resize))
            gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
            x0=y0=0;x1=w;y1=h
            if params.get('edlines_roi_only',False):
                corners=polygon.reshape(-1,2);halo=max(4,round(6/resize))
                x0=max(0,int(corners[:,0].min())-halo);x1=min(w,int(corners[:,0].max())+halo+1)
                y0=max(0,int(corners[:,1].min())-halo);y1=min(h,int(corners[:,1].max())+halo+1)
            crop=gray[y0:y1,x0:x1];dw=max(1,round((x1-x0)*resize));dh=max(1,round((y1-y0)*resize))
            small=cv2.resize(crop,(dw,dh),interpolation=cv2.INTER_AREA) if resize<1 else crop.copy()
            result.update(processing_region_px=[x0,y0,x1,y1],detection_image_size=[dw,dh],
                          processed_pixel_fraction=dw*dh/(w*h),roi_cropped=bool(params.get('edlines_roi_only',False)))
            p=cv2.ximgproc_EdgeDrawing_Params();p.Sigma=1.;p.NFAValidation=True
            p.EdgeDetectionOperator=cv2.ximgproc.EdgeDrawing_SOBEL;p.MinLineLength=max(8,round(params.get('edlines_min_length_px_640',12)*full_dw/640));p.MinPathLength=10
            self.detector.setParams(p);self.detector.detectEdges(np.ascontiguousarray(small))
            edge_chains=self.detector.getSegments()
            result['edge_chain_count']=len(edge_chains)
            # Bound native scratch usage and work before detectLines. Excessive
            # chains fail open to legacy instead of invoking a different backend.
            if any(len(c)>2*(dw+dh) for c in edge_chains):
                self.previous=[];self.previous_shape=None
                result.update(status='UNSTABLE',reason='EXCESSIVE_EDGE_CHAIN');return result
            raw=self.detector.detectLines();raw=np.empty((0,4)) if raw is None else np.asarray(raw).reshape(-1,4)
            result['raw_segment_count']=len(raw)
            roi=np.zeros_like(mask);cv2.fillPoly(roi,polygon,255);inside=cv2.distanceTransform(roi,cv2.DIST_L2,3)
            segments=[];no_paint=0
            near_paint=cv2.dilate(mask,np.ones((max(3,round(5*scale))|1,)*2,np.uint8))>0
            weights=np.linspace(0,1,33)[:,None];samples9=np.linspace(0,1,9)
            corners=polygon.reshape(-1,2);roi_min=corners.min(axis=0);roi_max=corners.max(axis=0)
            all_points=raw.reshape(-1,2,2).astype(float)*np.array([(x1-x0)/dw,(y1-y0)/dh])+np.array([x0,y0])
            finite=np.all(np.isfinite(all_points),axis=(1,2))
            intersects=np.all(all_points.max(axis=1)>=roi_min,axis=1)&np.all(all_points.min(axis=1)<=roi_max,axis=1)&finite
            for i in np.flatnonzero(intersects):
                points=all_points[i]
                sampled=points[0]+weights*(points[1]-points[0])
                sx=np.clip(np.rint(sampled[:,0]).astype(int),0,w-1);sy=np.clip(np.rint(sampled[:,1]).astype(int),0,h-1)
                good=(inside[sy,sx]>max(1,2*scale))&(sampled[:,0]>=0)&(sampled[:,0]<w)&(sampled[:,1]>=0)&(sampled[:,1]<h)
                # Keep a contiguous in-ROI run, never draw through a gap.
                runs=np.split(np.flatnonzero(good),np.flatnonzero(np.diff(np.flatnonzero(good))>1)+1)
                run=max(runs,key=len)
                if len(run)<3:continue
                if np.mean(near_paint[sy[run],sx[run]])<.5:no_paint+=1;continue
                a,b=sampled[run[0]],sampled[run[-1]]
                if a[1]>b[1]:a,b=b,a
                length=float(np.linalg.norm(b-a))
                if length<params.get('edlines_min_length_px_640',12)*scale:continue
                angle=math.degrees(math.atan2(b[0]-a[0],b[1]-a[1]))
                segments.append(dict(id=int(i),points_px=[a.tolist(),b.tolist()],length_px=length,
                    midpoint_px=((a+b)/2).tolist(),angle_from_vertical_deg=angle,
                    longitudinal=abs(angle)<72,connected_segment_ids=[]))
            segments.sort(key=lambda s:s['length_px'],reverse=True)
            budget=int(params.get('edlines_max_segments',128));truncated=len(segments)>budget;segments=segments[:budget]
            result['nonpaint_segments_filtered']=no_paint
            result['segments']=segments;result['segment_budget_exhausted']=truncated
            result['marking_regions']=self._regions(mask,segments)
            hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV);stripes=[]
            eligible=[s for s in segments if s['longitudinal']]
            if eligible:
                endpoints=np.asarray([s['points_px'] for s in eligible]);angles=np.asarray([s['angle_from_vertical_deg'] for s in eligible])
                ai,bi=np.triu_indices(len(eligible),1);difference=np.abs(angles[ai]-angles[bi])
                lows=np.maximum(endpoints[ai,0,1],endpoints[bi,0,1]);highs=np.minimum(endpoints[ai,1,1],endpoints[bi,1,1])
                prelim=(difference<=12)&(highs-lows>=max(6*scale,h*.012));ai=ai[prelim];bi=bi[prelim];difference=difference[prelim];lows=lows[prelim];highs=highs[prelim]
                slopes=(endpoints[:,1,0]-endpoints[:,0,0])/np.maximum(endpoints[:,1,1]-endpoints[:,0,1],1e-12)
                shared=(lows+highs)/2
                xa=endpoints[ai,0,0]+slopes[ai]*(shared-endpoints[ai,0,1]);xb=endpoints[bi,0,0]+slopes[bi]*(shared-endpoints[bi,0,1])
                mean_slope=(np.tan(np.radians(angles[ai]))+np.tan(np.radians(angles[bi])))/2
                widths=np.abs(xa-xb)/np.sqrt(1+mean_slope**2);valid=(widths>=1.5*scale)&(widths<=28*scale)
                indices=np.flatnonzero(valid)
            else:indices=[]
            for pair_index in indices:
                a=eligible[int(ai[pair_index])];b=eligible[int(bi[pair_index])]
                angle=float(difference[pair_index]);lo=float(lows[pair_index]);hi=float(highs[pair_index]);width=float(widths[pair_index]);slope=float(mean_slope[pair_index])
                yy=lo+(hi-lo)*samples9
                a0,a1=a['points_px'];b0,b1=b['points_px']
                ax=a0[0]+(a1[0]-a0[0])*(yy-a0[1])/(a1[1]-a0[1]);bx=b0[0]+(b1[0]-b0[0])*(yy-b0[1])/(b1[1]-b0[1]);xx=(ax+bx)/2
                ix=np.clip(np.rint(xx).astype(int),0,w-1);iy=np.clip(np.rint(yy).astype(int),0,h-1)
                il=np.clip(np.floor(np.minimum(ax,bx)-max(3,4*scale)).astype(int),0,w-1);ir=np.clip(np.ceil(np.maximum(ax,bx)+max(3,4*scale)).astype(int),0,w-1)
                middle=gray[iy,ix].astype(float);contrast=np.minimum(middle-gray[iy,il],middle-gray[iy,ir])
                colors=hsv[iy,ix];paint=(colors[:,1]<110)|((colors[:,0]>=15)&(colors[:,0]<=40)&(colors[:,1]>=75))
                fraction=float(np.mean((contrast>np.maximum(8,middle*.12))&paint))
                if fraction<.6:continue
                quality=fraction*math.exp(-angle/20)*min(1.,(hi-lo)/(h*.1))
                stripes.append(dict(points_px=np.column_stack((xx,yy)),width_px=width,score=quality,segment_ids=[a['id'],b['id']],angle=math.degrees(math.atan(slope))))
            stripes.sort(key=lambda s:s['score'],reverse=True);unique=[]
            for stripe in stripes:
                a=stripe['points_px'];duplicate=False
                for prior in unique:
                    b=prior['points_px'];lo=max(a[0,1],b[0,1]);hi=min(a[-1,1],b[-1,1])
                    if hi>lo and abs(np.interp((lo+hi)/2,a[:,1],a[:,0])-np.interp((lo+hi)/2,b[:,1],b[:,0]))<4*scale:
                        duplicate=True;break
                if not duplicate:unique.append(stripe)
                if len(unique)>=64:break
            chains=[]
            for stripe in sorted(unique,key=lambda s:s['points_px'][0,1]):
                pts=stripe['points_px'];best=None;distance=1e9
                for chain in chains:
                    old=chain['parts'][-1];end=old['points_px'][-1];start=pts[0];dy=start[1]-end[1]
                    if not -4*scale<=dy<=max(12*scale,h*.05) or abs(stripe['angle']-old['angle'])>25:continue
                    pred=end[0]+math.tan(math.radians(old['angle']))*dy;dist=abs(start[0]-pred)
                    if dist<10*scale and dist<distance:best=chain;distance=dist
                if best is None:chains.append(dict(parts=[stripe]))
                else:best['parts'].append(stripe)
            accepted=[];rejected=[]
            for idx,chain in enumerate(chains):
                parts=chain['parts'];points=np.vstack([p['points_px'] for p in parts]);points=points[np.argsort(points[:,1])]
                lo,hi=float(points[0,1]),float(points[-1,1]);fit=np.polyfit(points[:,1],points[:,0],2)
                residual=float(np.sqrt(np.mean((np.polyval(fit,points[:,1])-points[:,0])**2)))
                changes=[abs(a['angle']-b['angle']) for a,b in zip(parts,parts[1:])]
                continuity=math.exp(-float(np.median(changes) if changes else 0)/25)
                coverage=min(1.,sum(p['points_px'][-1,1]-p['points_px'][0,1] for p in parts)/max(hi-lo,1))
                score=float(np.mean([p['score'] for p in parts]))*coverage*continuity*math.exp(-residual/max(1,4*scale))
                feature=dict(id=idx,polynomial_x_of_y_px=fit.tolist(),support_y_px=[lo,hi],points_px=points.tolist(),
                    segment_ids=sorted({s for p in parts for s in p['segment_ids']}),paint_width_px=float(np.median([p['width_px'] for p in parts])),
                    score=score,continuity=continuity,coverage=coverage,residual_px=residual,
                    local_direction_changes_deg=changes,semantic_verified=False,temporal_match_px=None,temporal_direction_difference_deg=None,temporal_status='NEW_OBSERVATION')
                reasons=[]
                if hi-lo<h*.04:reasons.append('SHORT_CHAIN')
                if residual>6*scale:reasons.append('DISCONTINUOUS_CHAIN')
                for region in result['marking_regions']:
                    x0,y0,x1,y1=region['box_px'];overlap=np.mean((points[:,0]>=x0)&(points[:,0]<=x1)&(points[:,1]>=y0)&(points[:,1]<=y1))
                    if overlap>.7 and region['kind']=='DIAMOND_LIKE_SUSPECT':reasons.append('CLOSED_MARK_SHAPE')
                if self.previous_shape==(h,w):
                    matches=[]
                    for old in self.previous:
                        low=max(lo,old['support_y_px'][0]);high=min(hi,old['support_y_px'][1])
                        if high-low<h*.02:continue
                        yy=low+(high-low)*samples9;previous_fit=old['polynomial_x_of_y_px']
                        distance=float(np.sqrt(np.mean((np.polyval(fit,yy)-np.polyval(previous_fit,yy))**2)))
                        angle=float(np.median(np.abs(np.degrees(np.arctan(np.polyval(np.polyder(fit),yy)))-np.degrees(np.arctan(np.polyval(np.polyder(previous_fit),yy))))))
                        matches.append((distance+angle*scale,distance,angle))
                    if matches:
                        _,distance,angle=min(matches);feature['temporal_match_px']=distance;feature['temporal_direction_difference_deg']=angle
                        feature['temporal_status']='CONSISTENT' if distance<=10*scale and angle<=15 else 'CHANGED_UNCONFIRMED'
                feature['reasons']=reasons
                (rejected if reasons else accepted).append(feature)
            accepted.sort(key=lambda c:c['score'],reverse=True)
            result.update(status='DEGRADED' if truncated else ('OK' if accepted or any(r['kind']=='DIAMOND_LIKE_SUSPECT' and r['edlines_support']>=3 for r in result['marking_regions']) else 'NO_PAINT_CHAINS'),reason='SEGMENT_BUDGET' if truncated else '',chains=accepted[:24],rejected_chains=rejected[:64])
            self.previous=result['chains'];self.previous_shape=(h,w)
        except (cv2.error,ValueError,TypeError,AttributeError,np.linalg.LinAlgError) as exc:
            self.previous=[];self.previous_shape=None;result.update(status='UNSTABLE',reason=str(exc),chains=[])
        finally:result['processing_ms']=(time.perf_counter()-started)*1000
        return result

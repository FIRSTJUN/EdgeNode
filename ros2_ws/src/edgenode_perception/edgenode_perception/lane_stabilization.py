"""Current-observation temporal estimates with explicit raw geometry and no coasting."""
import numpy as np


class BoundaryStabilizer:
    def __init__(self):
        self.previous={}

    def apply(self,report):
        width=report['image_size'][0];current={}
        for side in ('left','right'):
            boundary=report[side]
            if boundary is None:continue
            raw=np.asarray(boundary['polynomial_x_of_y_px'],float)
            low,high=boundary['support_y_px'];prior=self.previous.get(side)
            fitted=raw.copy();applied=False;distance=None
            if prior is not None and prior['low']<=low and prior['high']>=high:
                yy=np.linspace(low,high,16)
                distance=float(np.sqrt(np.mean((np.polyval(raw,yy)-np.polyval(prior['fit'],yy))**2)))
                # Current evidence is always required. Large motion is reported
                # immediately rather than hidden by an old lane or a jump clamp.
                if distance<=width*.02:
                    alpha=.35+.4*min(1.,distance/(width*.02))
                    fitted=alpha*raw+(1-alpha)*prior['fit'];applied=True
            boundary.update(raw_polynomial_x_of_y_px=raw.tolist(),
                            raw_points_px=boundary['points_px'],temporal_filter_applied=applied,
                            temporal_match_distance_px=distance)
            boundary['polynomial_x_of_y_px']=fitted.tolist()
            yy=np.linspace(low,high,32);xx=np.polyval(fitted,yy)
            boundary['points_px']=[[float(x),float(y)] for x,y in zip(xx,yy) if 0<=x<width]
            current[side]=dict(fit=fitted.copy(),low=low,high=high)
        self.previous=current  # Missing sides expire immediately; no predicted observation.
        report['raw_center_x_px']=report['center_x_px']
        report['raw_centerline_px']=report['centerline_px']
        report['temporal_geometry']='FILTERED_CURRENT_SUPPORT_WITH_RAW_EVIDENCE'
        if report['detection_mode']=='PAIR':
            left,right=report['left'],report['right'];lo=max(left['support_y_px'][0],right['support_y_px'][0]);hi=min(left['support_y_px'][1],right['support_y_px'][1])
            yy=np.linspace(lo,hi,32);lf=left['polynomial_x_of_y_px'];rf=right['polynomial_x_of_y_px']
            xx=(np.polyval(lf,yy)+np.polyval(rf,yy))/2
            report['centerline_px']=[[float(x),float(y)] for x,y in zip(xx,yy) if 0<=x<width]
            y=report['effective_y_px'];cx=float((np.polyval(lf,y)+np.polyval(rf,y))/2)
            report.update(center_x_px=cx,center_error_px=cx-width/2,lane_error_normalized=float(np.clip((cx-width/2)/(width/2),-1,1)),observed_center_x_px=cx)
        elif report['center_x_px'] is not None:
            side='left' if report['left'] is not None else 'right';b=report[side];y=report['effective_y_px']
            delta=float(np.polyval(b['polynomial_x_of_y_px'],y)-np.polyval(b['raw_polynomial_x_of_y_px'],y))
            cx=report['center_x_px']+delta
            report.update(center_x_px=cx,center_error_px=cx-width/2,lane_error_normalized=float(np.clip((cx-width/2)/(width/2),-1,1)),inferred_center_x_px=cx)
        return report

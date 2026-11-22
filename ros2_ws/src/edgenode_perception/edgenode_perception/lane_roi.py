"""Normalized, bounded road search region; observation driven, never a lane prediction."""
import numpy as np

class DynamicLaneROI:
    def __init__(self):
        self.bounds=None
        self.observed=None
        self.misses=0

    def parameters(self,params):
        p=dict(params)
        if not p.get('dynamic_roi_enabled',False):return p
        top=p['roi_safe_top_ratio'];bottom=p['roi_safe_bottom_ratio']
        if self.bounds is None:
            self.bounds=np.array([0.,1.,max(top,p['roi_top_y_ratio']),min(bottom,p['roi_bottom_y_ratio'])])
        target=np.array([0.,1.,top,bottom])
        if self.misses<3:target[2:]=[max(top,p['roi_top_y_ratio']),min(bottom,p['roi_bottom_y_ratio'])]
        if self.observed is not None and self.misses==0:
            left,right=self.observed
            width=max(.15,right-left)
            # Include an adjacent lane on each side, subject to road envelope.
            target[:2]=[max(0.,left-width),min(1.,right+width)]
            target[2]=max(top,p['roi_top_y_ratio'])
            target[3]=min(bottom,p['roi_bottom_y_ratio'])
        if self.bounds is None:self.bounds=target
        else:self.bounds+=np.clip(target-self.bounds,-p['roi_max_step_ratio'],p['roi_max_step_ratio'])
        left,right,top,bottom=self.bounds
        p.update(roi_top_y_ratio=float(top),roi_bottom_y_ratio=float(bottom),
                 roi_top_left_x_ratio=float(left),roi_bottom_left_x_ratio=float(left),
                 roi_top_right_x_ratio=float(right),roi_bottom_right_x_ratio=float(right))
        return p

    def observe(self,detail,width):
        if detail.get('left') is not None and detail.get('right') is not None:
            y=detail['high']
            self.observed=tuple(float(np.polyval(detail[k],y)/width) for k in ('left','right'))
            self.misses=0
        else:
            self.misses+=1
            self.observed=None

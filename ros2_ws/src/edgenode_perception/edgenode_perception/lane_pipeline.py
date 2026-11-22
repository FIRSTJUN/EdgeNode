"""Image-only adaptation. Pixel geometry never authorizes a drivable corridor."""
from types import SimpleNamespace
import time
from .lane_roi import DynamicLaneROI
from .lane_bev import GroundBEV
from .lane_stabilization import BoundaryStabilizer
from .lane_visualization import mosaic
from .lane_edlines import EDLinesEvidence
from .lane_reference import LaneReferenceBuilder
from .lane_geometry_validation import LaneGeometryValidator,combine_evidence
import cv2
import numpy as np
from .lane_tracker import LaneTracker, draw_lane_debug
from .lane_mask_legacy import make_lane_mask
from .lane_mask_color import make_color_lane_mask

BASELINE = dict(roi_top_y_ratio=.55,roi_bottom_y_ratio=.98,roi_top_left_x_ratio=0.,
    roi_top_right_x_ratio=1.,roi_bottom_left_x_ratio=0.,roi_bottom_right_x_ratio=1.,
    sliding_windows=9,sliding_margin_px=55,sliding_minpix=30,min_lane_pixels=180,
    default_lane_width_px_640=280.,lookahead_y_ratio=.60,gray_threshold=160,sobel_threshold=40,
    clahe_clip_limit=2.,blur_kernel=3,morph_kernel=3,min_lane_span_ratio=.10,
    geometry_tolerance_ratio=.35,max_center_jump_ratio=.15,lane_min_contrast=45.,
    lane_min_paint_fraction=.6,lane_max_run_width_ratio=.11,lane_max_candidates=12,
    lane_width_ema_alpha=.2,lane_width_max_age_frames=30,lane_width_update_confidence=.7,
    lane_side_memory_frames=90,suppress_transverse_marks=False)
KCITY = dict(BASELINE,roi_top_y_ratio=.43,roi_bottom_y_ratio=.72,lookahead_y_ratio=.54,
    yellow_mask_enabled=True,yellow_h_min=15,yellow_h_max=40,yellow_s_min=75,
    yellow_v_min=70,yellow_min_contrast=20.,lane_confirmation_confidence=.6,white_partial_ridge_enabled=True,
    illumination_enabled=False,illumination_white_floor=65,illumination_local_contrast=12.,
    illumination_yellow_floor=35,dynamic_roi_enabled=False,roi_safe_top_ratio=.40,
    roi_safe_bottom_ratio=.68,roi_max_step_ratio=.015,roi_reset_after_misses=12,stabilization_enabled=False,bev_enabled=False,bev_debug_mosaic=False,
    bev_forward_min_m=1.,bev_forward_max_m=30.,bev_left_min_m=-6.,bev_left_max_m=6.,bev_meters_per_pixel=.05,
    lane_edlines_enabled=False,lane_geometry_validation_enabled=False,edlines_min_length_px_640=12.,
    edlines_max_segments=128,edlines_reject_closed_marks=True,lane_geometry_max_width_residual=.15,
    lane_geometry_min_width_m=1.,lane_geometry_max_width_m=8.,
    edlines_roi_only=False,lane_reference_enabled=False,reference_min_span_ratio=.08,
    reference_confirmation_frames=2,reference_width_max_age_frames=12,reference_width_max_age_s=.6,
    reference_width_max_change_ratio=.15,reference_width_change_confirmation_frames=3)


class LanePipeline:
    make_lane_mask=make_lane_mask

    def __init__(self,params=None,calibration=None,bev_grid=None):
        self.params=dict(KCITY if params is None else params)
        self.validate()
        if bev_grid is None:
            bev_grid={key:self.params.get('bev_'+key,default) for key,default in
                      dict(forward_min_m=1.,forward_max_m=30.,left_min_m=-6.,left_max_m=6.,meters_per_pixel=.05).items()}
        self.bev=GroundBEV(calibration,bev_grid)
        self.reset()

    def validate(self):
        for key,value in self.params.items():
            if not isinstance(value,(bool,int,float)) or not np.isfinite(value):
                raise ValueError('INVALID_LANE_PARAMETER: '+key)
        for key in ('roi_top_y_ratio','roi_bottom_y_ratio','roi_top_left_x_ratio','roi_top_right_x_ratio',
                    'roi_bottom_left_x_ratio','roi_bottom_right_x_ratio','lookahead_y_ratio'):
            if not 0<=self.params[key]<=1:raise ValueError('INVALID_ROI: '+key)
        if not (self.params['roi_top_y_ratio']<self.params['roi_bottom_y_ratio'] and
                self.params['roi_top_left_x_ratio']<self.params['roi_top_right_x_ratio'] and
                self.params['roi_bottom_left_x_ratio']<self.params['roi_bottom_right_x_ratio']):
            raise ValueError('INVALID_ROI_ORDER')
        for key in ('min_lane_pixels','sliding_margin_px','geometry_tolerance_ratio','min_lane_span_ratio',
                    'default_lane_width_px_640','lane_max_candidates'):
            if self.params[key]<=0:raise ValueError('NONPOSITIVE_PARAMETER: '+key)
        if self.params['lane_max_candidates']>24:raise ValueError('CANDIDATE_BUDGET')
        if not 0<=self.params.get('yellow_h_min',15)<=self.params.get('yellow_h_max',40)<=179:
            raise ValueError('INVALID_YELLOW_HUE')
        for key in ('yellow_s_min','yellow_v_min'):
            if not 0<=self.params.get(key,75)<=255:raise ValueError('INVALID_YELLOW_RANGE')
        if not 0<=self.params.get('roi_safe_top_ratio',.4)<self.params.get('roi_safe_bottom_ratio',.68)<=1:
            raise ValueError('INVALID_ROAD_ENVELOPE')
        if not 0<self.params.get('roi_max_step_ratio',.015)<=.1:
            raise ValueError('INVALID_ROI_STEP')
        if not 1<=self.params.get('roi_reset_after_misses',12)<=120:
            raise ValueError('INVALID_ROI_MEMORY')
        for key in ('illumination_white_floor','illumination_local_contrast','illumination_yellow_floor'):
            if not 0<self.params.get(key,1)<=255:raise ValueError('INVALID_ILLUMINATION: '+key)
        if not 8<=self.params.get('edlines_max_segments',128)<=256:raise ValueError('EDLINES_SEGMENT_BUDGET')
        if not 1<=self.params.get('edlines_min_length_px_640',12)<=64:raise ValueError('EDLINES_MIN_LENGTH')
        if not 0<self.params.get('lane_geometry_max_width_residual',.15)<=1:raise ValueError('INVALID_RELATIVE_WIDTH_LIMIT')
        if not 0<self.params.get('lane_geometry_min_width_m',1)<self.params.get('lane_geometry_max_width_m',8)<=20:raise ValueError('INVALID_METRIC_WIDTH_BOUNDS')
        if not .025<=self.params.get('reference_min_span_ratio',.08)<=.5:raise ValueError('INVALID_REFERENCE_SPAN')
        for key in ('reference_confirmation_frames','reference_width_max_age_frames','reference_width_change_confirmation_frames'):
            if not 1<=self.params.get(key,2)<=120:raise ValueError('INVALID_REFERENCE_MEMORY: '+key)
        if not 0<self.params.get('reference_width_max_age_s',.6)<=5:raise ValueError('INVALID_WIDTH_AGE')
        if not 0<self.params.get('reference_width_max_change_ratio',.15)<1:raise ValueError('INVALID_WIDTH_CHANGE')
        if not 0<self.params.get('lane_confirmation_confidence',.6)<=1:
            raise ValueError('INVALID_CONFIRMATION_CONFIDENCE')

    def get_parameter(self,name):return SimpleNamespace(value=self.active_params[name])

    def reset(self):
        self.tracker=LaneTracker()
        self.stabilizer=BoundaryStabilizer()
        self.edlines=EDLinesEvidence() if self.params.get("lane_edlines_enabled",False) else None
        self.geometry_validator=LaneGeometryValidator()
        self.reference_builder=LaneReferenceBuilder()
        self.last_bev_debug=None
        self.previous_center=None
        self.shape=None
        self.frame_index=0
        self.boundary_memory={}
        self.next_track_id=1
        self.dynamic_roi=DynamicLaneROI()
        self.active_params=self.params

    @staticmethod
    def suppress_horizontal(mask):
        kernel=cv2.getStructuringElement(cv2.MORPH_RECT,(max(15,mask.shape[1]//8),1))
        horizontal=cv2.morphologyEx(mask,cv2.MORPH_OPEN,kernel)
        count,labels,stats,_=cv2.connectedComponentsWithStats(horizontal)
        remove=np.zeros_like(mask)
        for i in range(1,count):
            x,y,w,h,area=stats[i]
            if w>=mask.shape[1]*.25 and w>4*h and h<mask.shape[0]*.1:
                remove[labels==i]=255
        remove=cv2.dilate(remove,np.ones((3,3),np.uint8))
        return cv2.bitwise_and(mask,cv2.bitwise_not(remove)),int(np.count_nonzero(remove))

    def process(self,image,debug=False,frame_id=None,timestamp_s=None,source_image_sha256=None):
        if image is None or image.ndim!=3 or image.shape[2]!=3 or image.dtype!=np.uint8:
            raise ValueError('INVALID_BGR_IMAGE')
        started=time.perf_counter()
        h,w=image.shape[:2]
        if h<120 or w<160 or h*w>1920*1080:raise ValueError('IMAGE_SIZE_BUDGET')
        if self.shape!=(h,w):self.reset();self.shape=(h,w)
        self.last_bev_debug=None
        self.frame_index+=1
        self.active_params=self.dynamic_roi.parameters(self.params)
        mask=make_color_lane_mask(self,image)
        suppressed=0
        if self.params['suppress_transverse_marks']:
            mask,suppressed=self.suppress_horizontal(mask)
        result=self.tracker.detect(mask,self.active_params.__getitem__,self.previous_center,self.tracking_image)
        self.previous_center=None if result is None else result[2]
        detail=self.tracker.debug
        self.dynamic_roi.observe(detail,w)
        if self.params.get('dynamic_roi_enabled',False) and self.dynamic_roi.misses>=self.params['roi_reset_after_misses']:
            self.tracker.previous=None
            self.tracker.width_fit=None
            self.tracker.last_single=None
            self.previous_center=None
            self.boundary_memory.clear()
        output=dict(schema=1,mode='SHADOW_ONLY',actuation_enabled=False,
                    source_image_sha256=source_image_sha256,
                    geometry_units='PIXELS',coordinate_convention='IMAGE_X_RIGHT_Y_DOWN',
                    calibration_verified=False,road_boundary_verified=False,
                    lane_change_allowed=False,lane_change_permission='UNKNOWN',
                    adjacent_lane_centers=[],adjacent_lane_status='NOT_IMPLEMENTED',
                    bus_lane_status='UNKNOWN',lane_ids_status='NOT_IMPLEMENTED',
                    confidence_is_probability=False,image_size=[w,h],
                    lane_error_normalized=0.,confidence=0.,center_x_px=None,center_error_px=None,
                    center_error_m=None,effective_y_px=None,left=None,right=None,centerline_px=[],
                    detection_mode='LOST',reason=detail['reason'],
                    suppressed_transverse_pixels=suppressed,candidate_count=len(detail.get('candidates',[])))
        if result is not None:
            error,confidence,cx,y=result
            output.update(lane_error_normalized=error,confidence=confidence,center_x_px=cx,
                          center_error_px=cx-w/2,effective_y_px=y,detection_mode='PAIR' if
                          detail['left'] is not None and detail['right'] is not None else 'SINGLE_INFERRED_CENTER')
            output['confidence_components']={k:float(v) for k,v in detail.get('components',{}).items()}
            for side in ('left','right'):
                fit=detail.get(side)
                if fit is None:continue
                low,high=detail[side+'_support']
                yy=np.linspace(low,high,32);xx=np.polyval(fit,yy)
                points=[[float(x),float(a)] for x,a in zip(xx,yy) if 0<=x<w]
                prior=self.boundary_memory.get(side)
                matched=False
                if prior is not None and self.frame_index-prior['frame']<=5:
                    common_low=max(low,prior['low']);common_high=min(high,prior['high'])
                    if common_high-common_low>=h*.025:
                        support=np.linspace(common_low,common_high,9)
                        distance=float(np.sqrt(np.mean((np.polyval(fit,support)-np.polyval(prior['fit'],support))**2)))
                        matched=distance<=12*w/640
                track_id=prior['id'] if matched else self.next_track_id
                hits=prior['hits']+1 if matched else 1
                if not matched:self.next_track_id+=1
                self.boundary_memory[side]=dict(fit=fit.copy(),low=low,high=high,frame=self.frame_index,id=track_id,hits=hits)
                evidence=next((c for c in detail.get('candidates',[]) if np.array_equal(c.fit,fit)),None)
                output[side]=dict(boundary_evidence_score=None if evidence is None else float(evidence.quality),
                                  observed_samples_px=[] if evidence is None or evidence.observed_samples_px is None else evidence.observed_samples_px.tolist(),
                                  fit_residual_rms_px=None if evidence is None else float(evidence.residual),
                                  partial_ridge=False if evidence is None else bool(evidence.partial_ridge),
                                  track_id=track_id,association_hits=hits,observation_age_frames=0,
                                  polynomial_x_of_y_px=fit.tolist(),support_y_px=[low,high],
                                  observed=True,points_px=points,marking_type='UNKNOWN',
                                  confidence=confidence,confidence_scope='OVERALL_ESTIMATE_NOT_INDEPENDENT_BOUNDARY_SCORE',
                                  lane_id=None)
            # A centerline exists only over the COMMON observed support of two sides.
            if output['detection_mode']=='PAIR':
                yy=np.linspace(detail['low'],detail['high'],32)
                xx=(np.polyval(detail['left'],yy)+np.polyval(detail['right'],yy))/2
                output['centerline_px']=[[float(x),float(a)] for x,a in zip(xx,yy) if 0<=x<w]
        self.boundary_memory={k:v for k,v in self.boundary_memory.items() if self.frame_index-v['frame']<=5}
        output['stage_counts']=detail.get('stage_counts',{})
        output['mask_diagnostics']=self.mask_diagnostics
        output['candidate_decisions']=detail.get('decisions',[])
        output['rejected_candidates']=detail.get('rejected',[])
        output['pair_decisions']=detail.get('pair_decisions',[])
        output['center_source']='OBSERVED_PAIR' if output['detection_mode']=='PAIR' else ('INFERRED_WIDTH' if result is not None else 'NONE')
        confirmed=(output['detection_mode']=='PAIR' and output['confidence']>=self.params.get('lane_confirmation_confidence',.6))
        output['lane_status']='CONFIRMED_PIXEL_PAIR' if confirmed else 'UNKNOWN'
        output['observed_center_x_px']=output['center_x_px'] if output['detection_mode']=='PAIR' else None
        output['inferred_center_x_px']=output['center_x_px'] if output['detection_mode']=='SINGLE_INFERRED_CENTER' else None
        output['roi_diagnostics']=dict(dynamic_enabled=bool(self.params.get('dynamic_roi_enabled',False)),
            polygon_px=self.roi_polygon[0].tolist(),misses=self.dynamic_roi.misses,
            safe_envelope=[self.params.get('roi_safe_top_ratio',.4),self.params.get('roi_safe_bottom_ratio',.68)])
        if self.params.get('stabilization_enabled',False):output=self.stabilizer.apply(output)
        output['lane_width_px']=None
        if output['detection_mode']=='PAIR':
            y=output['effective_y_px']
            output['lane_width_px']=float(np.polyval(output['right']['polynomial_x_of_y_px'],y)-np.polyval(output['left']['polynomial_x_of_y_px'],y))
        bev=valid=None
        state=self.bev.status((w,h),frame_id)
        if self.params.get('bev_enabled',False):bev,valid,state=self.bev.warp(image,frame_id,self.roi_polygon)
        else:state.update(status='UNCALIBRATED',reason='BEV_DISABLED',calibration_verified=False,units=None)
        output['bev']=state
        output['bev_status']=state['status']
        output['calibration_verified']=state['calibration_verified']
        output['lane_width_m']=None
        output['lane_width_validated']=False
        output['lane_width_definition']=dict(pixels='HORIZONTAL_SEPARATION_AT_EFFECTIVE_IMAGE_Y',
                                             meters='LATERAL_SEPARATION_AT_COMMON_PLANE_FORWARD; NOT_NORMAL_WIDTH')
        output['ground_boundaries_base_m']={}
        if state['status']=='VALID':
            for side in ('left','right'):
                b=output[side]
                if b is None or not b['points_px']:continue
                xyz,good=self.bev.image_to_ground(b['points_px'],(w,h),frame_id,self.roi_polygon)
                output['ground_boundaries_base_m'][side]=xyz[good].tolist()
            # Metric width is a measured separation at common longitudinal
            # support, never an assumed default width from an inferred center.
            ground=output['ground_boundaries_base_m']
            if all(len(ground.get(side,[]))>=2 for side in ('left','right')):
                local={side:(np.asarray(ground[side])-self.bev.origin)@np.column_stack((self.bev.forward,self.bev.left)) for side in ('left','right')}
                left=local['left'][np.argsort(local['left'][:,0])];right=local['right'][np.argsort(local['right'][:,0])]
                lo=max(left[0,0],right[0,0]);hi=min(left[-1,0],right[-1,0])
                if hi>lo:
                    at=(lo+hi)/2
                    distance=float(np.interp(at,left[:,0],left[:,1])-np.interp(at,right[:,0],right[:,1]))
                    if distance>0:output['lane_width_m']=distance;output['lane_width_at_forward_m']=float(at)
        if self.edlines is not None:
            output['edlines_evidence']=self.edlines.extract(image,mask,self.roi_polygon,self.params)
            fusion=combine_evidence(output,output['edlines_evidence'],self.params)
            output['edlines_comparison']=fusion
            if fusion['action']=='REJECT_CLOSED_MARK':
                output.update(left=None,right=None,center_x_px=None,center_error_px=None,center_error_m=None,
                    lane_error_normalized=0.,confidence=0.,confidence_components={},detection_mode='LOST',
                    reason='REJECTED_CLOSED_MARK_WITH_EDLINES_SUPPORT',lane_status='UNKNOWN',center_source='NONE',
                    centerline_px=[],observed_center_x_px=None,inferred_center_x_px=None,lane_width_px=None,
                    lane_width_m=None,ground_boundaries_base_m={},effective_y_px=None,raw_center_x_px=None,raw_centerline_px=[])
                self.previous_center=None;self.stabilizer.previous={};self.boundary_memory.clear()
                self.tracker.previous=None;self.tracker.last_single=None;self.tracker.width_fit=None
        if self.params.get('lane_geometry_validation_enabled',False):
            width_validation=self.geometry_validator.validate(output,self.bev,self.params)
            output['lane_width_validation']=width_validation
            output.pop('lane_width_at_forward_m',None)
            samples=width_validation['metric_profile_m']
            output['lane_width_measurement_support_forward_m']=[samples[0][0],samples[-1][0]] if samples else None
            output['lane_width_m']=width_validation['metric_width_m']
            output['lane_width_validated']=width_validation['metric_authorized']
            output['lane_width_definition']['meters']='CENTERLINE_NORMAL_INTERSECTIONS_WITH_OBSERVED_GROUND_BOUNDARIES'
            if width_validation['status'].endswith('INCONSISTENT'):output['lane_status']='UNKNOWN'
        if self.params.get('lane_reference_enabled',False):
            output['lane_reference']=self.reference_builder.update(output,self.bev,self.params,self.frame_index,timestamp_s,frame_id)
        output['processing_ms']=(time.perf_counter()-started)*1000
        if debug:
            picture=draw_lane_debug(image,mask,self.roi_polygon,detail,result)
            cv2.putText(picture,output['lane_status']+' SHADOW - ROAD/ADJACENT UNKNOWN',(8,h-12),
                        cv2.FONT_HERSHEY_SIMPLEX,.43,(0,0,255),1)
            if self.params.get('bev_debug_mosaic',False):
                picture,self.last_bev_debug=mosaic(image,mask,picture,bev,valid,state,output,self.bev,frame_id,self.roi_polygon)
            return output,picture
        return output,None

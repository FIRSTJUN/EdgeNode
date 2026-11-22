"""Optional local illumination normalization beside the preserved legacy mask."""
import cv2
import numpy as np
from .lane_mask_legacy import make_lane_mask


def yellow_pixels(image, params):
    hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv,
        (int(params.get('yellow_h_min',15)),int(params.get('yellow_s_min',75)),int(params.get('yellow_v_min',70))),
        (int(params.get('yellow_h_max',40)),255,255))


def make_color_lane_mask(owner,image):
    white=make_lane_mask(owner,image)
    legacy=white.copy()
    owner.tracking_image=image
    if owner.params.get('illumination_enabled',False):
        lab=cv2.cvtColor(image,cv2.COLOR_BGR2LAB)
        lab[:,:,0]=cv2.createCLAHE(clipLimit=owner.params['clahe_clip_limit'],
                                  tileGridSize=(8,8)).apply(lab[:,:,0])
        corrected=cv2.cvtColor(lab,cv2.COLOR_LAB2BGR)
        gray=cv2.cvtColor(corrected,cv2.COLOR_BGR2GRAY)
        hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
        # Local bright ridges survive shadows; uniform bright asphalt does not.
        size=max(9,round(image.shape[1]/640*41)) | 1
        background=cv2.boxFilter(gray,cv2.CV_32F,(size,size))
        ridge=gray.astype(np.float32)-background
        bright=(gray>=owner.params['illumination_white_floor']) & (hsv[:,:,1]<=100)
        raw_gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
        dark_road=cv2.boxFilter(raw_gray,cv2.CV_32F,(size,size))<70
        paint=bright & (ridge>=owner.params['illumination_local_contrast']) & dark_road
        gradient=np.abs(cv2.Sobel(gray,cv2.CV_32F,1,0,ksize=3))
        near=cv2.dilate(paint.astype(np.uint8),np.ones((3,3),np.uint8))>0
        white=((paint | ((gradient>=owner.params['sobel_threshold']) & near)).astype(np.uint8)*255)
        white=cv2.morphologyEx(white,cv2.MORPH_CLOSE,np.ones((3,1),np.uint8))
        roi=np.zeros_like(white);cv2.fillPoly(roi,owner.roi_polygon,255)
        white=cv2.bitwise_or(legacy,cv2.bitwise_and(white,roi))
    yellow_params=dict(owner.params)
    if owner.params.get('illumination_enabled',False):
        yellow_params['yellow_v_min']=owner.params['illumination_yellow_floor']
    yellow=yellow_pixels(image,yellow_params)
    roi=np.zeros_like(white)
    cv2.fillPoly(roi,owner.roi_polygon,255)
    yellow=cv2.bitwise_and(yellow,roi)
    enabled=owner.params.get('yellow_mask_enabled',False)
    combined=cv2.bitwise_or(white,yellow) if enabled else white
    owner.mask_diagnostics=dict(legacy_pixels=int(np.count_nonzero(legacy)),
        illumination_enabled=bool(owner.params.get("illumination_enabled",False)),
        corrected_white_pixels=int(np.count_nonzero(white)),
        yellow_hsv_pixels_in_roi=int(np.count_nonzero(yellow)),
        yellow_missing_from_legacy=int(np.count_nonzero((yellow>0)&(white==0))),
        yellow_enabled=bool(enabled),combined_pixels=int(np.count_nonzero(combined)))
    return combined

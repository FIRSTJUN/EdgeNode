"""Evidence-gated camera/road-plane geometry. Never supplies a guessed metric scale.

T_base_optical maps optical (right, down, forward) coordinates into base_link.
Plane coordinates are forward/left along validated orthonormal plane basis vectors.
A synthetic calibration is accepted only by explicitly opted-in unit tests.
"""
import copy
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np


class GroundBEV:
    def __init__(self, calibration=None, grid=None, *, allow_synthetic=False):
        self.reason='NO_VERIFIED_CALIBRATION'
        self.calibration=None
        self._cache={}
        self.grid=dict(forward_min_m=1.,forward_max_m=30.,left_min_m=-6.,left_max_m=6.,meters_per_pixel=.05)
        if grid is not None:self.grid.update(grid)
        try:
            self._validate_grid()
            if calibration is None:return
            if isinstance(calibration,(str,Path)):
                path=Path(calibration)
                if path.stat().st_size>1024*1024:raise ValueError('CALIBRATION_SIZE_BUDGET')
                calibration=json.loads(path.read_text())
            c=copy.deepcopy(calibration)
            self._validate_calibration(c,allow_synthetic)
            self.calibration=c
            self.fingerprint=hashlib.sha256(json.dumps(c,sort_keys=True,allow_nan=False).encode()).hexdigest()
            self.reason='VERIFIED_STATIC_PLANE'
        except (ValueError,KeyError,TypeError,OSError,cv2.error) as exc:
            self.reason='INVALID_CALIBRATION: '+str(exc)
            self.calibration=None

    def _validate_grid(self):
        g=self.grid
        if set(g)!={'forward_min_m','forward_max_m','left_min_m','left_max_m','meters_per_pixel'}:
            raise ValueError('INVALID_BEV_GRID_KEYS')
        if not all(np.isfinite(v) for v in g.values()):raise ValueError('INVALID_BEV_GRID')
        if not (0<=g['forward_min_m']<g['forward_max_m']<=100 and
                -30<=g['left_min_m']<g['left_max_m']<=30 and .01<=g['meters_per_pixel']<=.5):
            raise ValueError('INVALID_BEV_GRID_RANGE')
        self.width=int(np.ceil((g['left_max_m']-g['left_min_m'])/g['meters_per_pixel']))
        self.height=int(np.ceil((g['forward_max_m']-g['forward_min_m'])/g['meters_per_pixel']))
        if self.width*self.height>1000000:raise ValueError('BEV_IMAGE_BUDGET')

    @staticmethod
    def _array(c,key,shape):
        a=np.asarray(c[key],dtype=np.float64)
        if a.shape!=shape or not np.all(np.isfinite(a)):raise ValueError('INVALID_'+key)
        return a

    def _validate_calibration(self,c,allow_synthetic):
        if c.get('schema_version')!=1 or c.get('verified') is not True:
            raise ValueError('UNVERIFIED_ARTIFACT')
        if c.get('scope')=='SYNTHETIC_TEST':
            if not allow_synthetic:raise ValueError('SYNTHETIC_CALIBRATION_FORBIDDEN')
        elif c.get('scope')!='REAL_CAMERA':raise ValueError('UNKNOWN_CALIBRATION_SCOPE')
        if c.get('base_frame')!='base_link' or not c.get('image_frame') or not c.get('optical_frame'):
            raise ValueError('UNVERIFIED_FRAMES')
        if c.get('optical_convention')!='X_RIGHT_Y_DOWN_Z_FORWARD':raise ValueError('OPTICAL_AXIS_CONVENTION')
        if c.get('static_extrinsics') is not True:raise ValueError('DYNAMIC_EXTRINSICS_UNSUPPORTED')
        size=self._array(c,'image_size',(2,))
        if np.any(size!=np.round(size)) or not (160<=size[0]<=1920 and 120<=size[1]<=1080):
            raise ValueError('INVALID_CALIBRATED_SIZE')
        self.K=self._array(c,'K',(3,3))
        if not (self.K[0,0]>0 and self.K[1,1]>0 and 0<=self.K[0,2]<size[0] and 0<=self.K[1,2]<size[1] and
                np.allclose(self.K[2],[0,0,1]) and abs(self.K[0,1])+abs(self.K[1,0])<1e-9):
            raise ValueError('INVALID_INTRINSICS')
        self.D=np.asarray(c['D'],dtype=np.float64)
        if c.get('distortion_model') not in ('plumb_bob','rational_polynomial') or self.D.ndim!=1 or len(self.D) not in (4,5,8) or not np.all(np.isfinite(self.D)):
            raise ValueError('UNSUPPORTED_DISTORTION')
        if (c['distortion_model']=='plumb_bob' and len(self.D) not in (4,5)) or (c['distortion_model']=='rational_polynomial' and len(self.D)!=8):
            raise ValueError('DISTORTION_MODEL_LENGTH')
        self.T=self._array(c,'T_base_optical',(4,4));self.R=self.T[:3,:3];self.origin_camera=self.T[:3,3]
        if not np.allclose(self.R.T@self.R,np.eye(3),atol=1e-6) or not np.isclose(np.linalg.det(self.R),1.,atol=1e-6) or not np.allclose(self.T[3],[0,0,0,1]):
            raise ValueError('INVALID_RIGID_TRANSFORM')
        self.origin=self._array(c,'plane_origin_base_m',(3,))
        self.forward=self._array(c,'plane_forward_base',(3,));self.left=self._array(c,'plane_left_base',(3,))
        if not (np.isclose(np.linalg.norm(self.forward),1) and np.isclose(np.linalg.norm(self.left),1) and abs(self.forward@self.left)<1e-6):
            raise ValueError('INVALID_PLANE_BASIS')
        self.normal=np.cross(self.forward,self.left)
        self.camera_height=float((self.origin_camera-self.origin)@self.normal)
        if not .1<=self.camera_height<=5:raise ValueError('INVALID_CAMERA_HEIGHT_ABOVE_PLANE')
        # Hold-out ground references must span the image and plane; a boolean
        # or a stored MORAI focal/FOV number alone cannot authorize meters.
        evidence=c['validation']
        if evidence.get('kind')!='INDEPENDENT_GROUND_CONTROL' or not evidence.get('evidence_id') or evidence.get('intrinsics_verified') is not True or evidence.get('extrinsics_verified') is not True or evidence.get('plane_verified') is not True:
            raise ValueError('MISSING_INDEPENDENT_VALIDATION')
        xyz=np.asarray(evidence['ground_control_base_m'],dtype=float)
        uv=np.asarray(evidence['image_control_px'],dtype=float)
        if xyz.ndim!=2 or xyz.shape[1:]!=(3,) or len(xyz)<6 or uv.shape!=(len(xyz),2) or not np.all(np.isfinite(xyz)) or not np.all(np.isfinite(uv)):
            raise ValueError('INVALID_VALIDATION_POINTS')
        local=(xyz-self.origin)@np.column_stack((self.forward,self.left))
        if np.max(np.abs((xyz-self.origin)@self.normal))>.005 or np.linalg.matrix_rank(np.column_stack((local,np.ones(len(xyz)))))<3 or np.any(np.ptp(local,axis=0)<.5):
            raise ValueError('DEGENERATE_GROUND_REFERENCES')
        projected,depth=self._project(xyz,self.K)
        if np.any(depth<=0) or np.any(uv<0) or np.any(uv>=size) or np.ptp(uv[:,0])<size[0]*.15 or np.ptp(uv[:,1])<size[1]*.05:
            raise ValueError('INSUFFICIENT_REFERENCE_COVERAGE')
        self.validation_error_px=float(np.max(np.linalg.norm(projected-uv,axis=1)))
        if self.validation_error_px>3.:raise ValueError('REFERENCE_REPROJECTION_FAILED')
        restored,positive=self._intersect_plane(uv,self.K)
        if not np.all(positive):raise ValueError('INVALID_CONTROL_GROUND_INTERSECTION')
        error=np.linalg.norm(restored-xyz,axis=1)
        residual=(restored-xyz)@np.column_stack((self.forward,self.left))
        self.control_metrics=dict(evidence_id=evidence['evidence_id'],count=len(xyz),
            image_control_px=uv.tolist(),ground_control_base_m=xyz.tolist(),
            restored_control_base_m=restored.tolist(),
            reprojection_error_px=np.linalg.norm(projected-uv,axis=1).tolist(),
            ground_error_m=error.tolist(),forward_error_m=residual[:,0].tolist(),left_error_m=residual[:,1].tolist(),
            reference_range_base_m=np.linalg.norm(xyz[:,:2],axis=1).tolist(),
            max_ground_error_m=float(error.max()),rms_ground_error_m=float(np.sqrt(np.mean(error**2))),
            coverage_forward_m=[float(local[:,0].min()),float(local[:,0].max())],
            coverage_left_m=[float(local[:,1].min()),float(local[:,1].max())],
            accuracy_scope='INDEPENDENT_CONTROL_RESIDUALS_ONLY_NOT_TOTAL_PATH_ERROR')
        self.control_metrics['by_distance']=[]
        # Split by measured range order, without assuming a near/far meter scale.
        for name,indices in zip(('near_half','far_half'),np.array_split(np.argsort(np.linalg.norm(xyz[:,:2],axis=1)),2)):
            self.control_metrics['by_distance'].append(dict(group=name,control_indices=indices.tolist(),
                max_error_m=float(error[indices].max()),rms_error_m=float(np.sqrt(np.mean(error[indices]**2)))))

    def _project(self,xyz,K):
        camera=(xyz-self.origin_camera)@self.R
        uv,_=cv2.projectPoints(camera,np.zeros(3),np.zeros(3),K,self.D)
        return uv.reshape(-1,2),camera[:,2]

    def status(self,image_size,frame_id):
        result=dict(status='UNCALIBRATED',reason=self.reason,calibration_verified=False,
                    units=None,base_frame='base_link',path_alignment_verified=False)
        if self.calibration is None:return result
        w,h=image_size;cw,ch=self.calibration['image_size']
        if frame_id!=self.calibration['image_frame']:
            result['reason']='IMAGE_FRAME_MISMATCH';return result
        if (w,h)!=(cw,ch) and (not self.calibration.get('allow_uniform_resize',False) or not np.isclose(w/h,cw/ch)):
            result['reason']='UNVERIFIED_IMAGE_RESIZE_OR_CROP';return result
        result.update(status='VALID',reason='VERIFIED_STATIC_PLANE',calibration_verified=True,
                      units='METERS',optical_frame=self.calibration['optical_frame'],calibration_scope=self.calibration['scope'],
                      calibration_sha256=self.fingerprint,validation_max_reprojection_px=self.validation_error_px,
                      plane_origin_base_m=self.origin.tolist(),plane_normal_base=self.normal.tolist(),
                      camera_height_above_plane_m=self.camera_height,grid=dict(self.grid),
                      validation_ground_controls=copy.deepcopy(self.control_metrics),
                      assumptions=['STATIC_EXTRINSICS','VALIDATED_LOCAL_PLANAR_ROAD'],
                      frame_convention='BASE_X_FORWARD_Y_LEFT_Z_UP; BEV_U_RIGHT_V_DOWN')
        return result

    def _intrinsic(self,image_size,frame_id):
        state=self.status(image_size,frame_id)
        if state['status']!='VALID':raise ValueError('UNCALIBRATED: '+state['reason'])
        K=self.K.copy();K[0,:]*=image_size[0]/self.calibration['image_size'][0];K[1,:]*=image_size[1]/self.calibration['image_size'][1]
        return K

    def _in_grid(self,xyz):
        local=(xyz-self.origin)@np.column_stack((self.forward,self.left));g=self.grid
        good=(local[:,0]>=g['forward_min_m']) & (local[:,0]<=g['forward_max_m']) & (local[:,1]>=g['left_min_m']) & (local[:,1]<=g['left_max_m'])
        return local,good

    @staticmethod
    def _in_image(uv,image_size,roi_polygon=None):
        w,h=image_size
        good=np.all(np.isfinite(uv),axis=1)&(uv[:,0]>=0)&(uv[:,0]<w)&(uv[:,1]>=0)&(uv[:,1]<h)
        if roi_polygon is not None:
            polygon=np.asarray(roi_polygon,np.float32).reshape(-1,2)
            good &= np.array([cv2.pointPolygonTest(polygon,(float(u),float(v)),False)>=0 if np.isfinite(u+v) else False for u,v in uv])
        return good

    def _intersect_plane(self,uv,K):
        uv=np.asarray(uv,float).reshape(-1,2)
        rect=cv2.undistortPoints(uv.reshape(-1,1,2),K,self.D).reshape(-1,2)
        rays=np.column_stack((rect,np.ones(len(rect))))@self.R.T
        denom=rays@self.normal
        scale=np.divide(-self.camera_height,denom,out=np.full(len(uv),np.nan),where=np.abs(denom)>1e-9)
        xyz=self.origin_camera+scale[:,None]*rays
        return xyz,(scale>0)&np.all(np.isfinite(xyz),axis=1)

    def image_to_ground(self,points,image_size,frame_id,roi_polygon=None):
        K=self._intrinsic(image_size,frame_id);uv=np.asarray(points,float).reshape(-1,2)
        xyz,positive=self._intersect_plane(uv,K)
        _,in_grid=self._in_grid(xyz)
        valid=positive&in_grid&self._in_image(uv,image_size,roi_polygon)
        xyz[~valid]=np.nan
        return xyz,valid

    def ground_to_image(self,xyz,image_size,frame_id,roi_polygon=None):
        K=self._intrinsic(image_size,frame_id);xyz=np.asarray(xyz,float).reshape(-1,3)
        uv,depth=self._project(xyz,K);_,inside=self._in_grid(xyz)
        valid=(depth>0)&inside&(np.abs((xyz-self.origin)@self.normal)<.005)&self._in_image(uv,image_size,roi_polygon)
        uv[~valid]=np.nan
        return uv,valid

    def image_to_bev(self,points,image_size,frame_id,roi_polygon=None):
        xyz,valid=self.image_to_ground(points,image_size,frame_id,roi_polygon)
        local=(xyz-self.origin)@np.column_stack((self.forward,self.left));g=self.grid
        uv=np.column_stack(((g['left_max_m']-local[:,1])/g['meters_per_pixel']-.5,
                            (g['forward_max_m']-local[:,0])/g['meters_per_pixel']-.5))
        return uv,valid

    def bev_to_image(self,points,image_size,frame_id,roi_polygon=None):
        p=np.asarray(points,float).reshape(-1,2);g=self.grid
        s=g['forward_max_m']-(p[:,1]+.5)*g['meters_per_pixel'];t=g['left_max_m']-(p[:,0]+.5)*g['meters_per_pixel']
        xyz=self.origin+s[:,None]*self.forward+t[:,None]*self.left
        uv,valid=self.ground_to_image(xyz,image_size,frame_id,roi_polygon)
        valid &= (p[:,0]>=0)&(p[:,0]<self.width)&(p[:,1]>=0)&(p[:,1]<self.height)
        uv[~valid]=np.nan
        return uv,valid

    def rectified_to_bev_homography(self,image_size,frame_id):
        """Map distortion-corrected image pixels to the metric raster coordinates."""
        K=self._intrinsic(image_size,frame_id)
        basis=np.column_stack((self.forward,self.left,self.origin-self.origin_camera))
        plane_to_rectified=K@self.R.T@basis
        g=self.grid;m=g['meters_per_pixel']
        plane_to_bev=np.array([[0,-1/m,g['left_max_m']/m-.5],
                               [-1/m,0,g['forward_max_m']/m-.5],[0,0,1.]])
        H=plane_to_bev@np.linalg.inv(plane_to_rectified)
        if not np.all(np.isfinite(H)):raise ValueError('DEGENERATE_GROUND_PROJECTION')
        return H

    def undistort_image(self,image,frame_id):
        h,w=image.shape[:2];K=self._intrinsic((w,h),frame_id)
        return cv2.undistort(image,K,self.D,None,K)

    def warp(self,image,frame_id,roi_polygon=None):
        h,w=image.shape[:2];state=self.status((w,h),frame_id)
        if state['status']!='VALID':return None,None,state
        key=(w,h);K=self._intrinsic(key,frame_id)
        if key not in self._cache:
            rows,cols=np.indices((self.height,self.width));g=self.grid
            s=g['forward_max_m']-(rows.ravel()+.5)*g['meters_per_pixel'];t=g['left_max_m']-(cols.ravel()+.5)*g['meters_per_pixel']
            xyz=self.origin+s[:,None]*self.forward+t[:,None]*self.left
            uv,depth=self._project(xyz,K)
            valid=(depth>0)&self._in_image(uv,key)
            mx=uv[:,0].reshape(self.height,self.width).astype(np.float32);my=uv[:,1].reshape(self.height,self.width).astype(np.float32)
            # A single raw-image remap composes distortion correction with the
            # road-plane perspective transform, avoiding two resampling passes.
            self._cache.clear();self._cache[key]=(mx,my,valid.reshape(self.height,self.width))
        mx,my,valid=self._cache[key];valid=valid.copy()
        if roi_polygon is not None:
            roi=np.zeros((h,w),np.uint8);cv2.fillPoly(roi,np.asarray(roi_polygon,np.int32).reshape(1,-1,2),255)
            valid &= cv2.remap(roi,mx,my,cv2.INTER_NEAREST,borderMode=cv2.BORDER_CONSTANT)>0
        picture=cv2.remap(image,mx,my,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT);picture[~valid]=0
        state.update(valid_fraction=float(np.mean(valid)),image_size=[self.width,self.height],
                     rectified_image_to_bev_homography=self.rectified_to_bev_homography((w,h),frame_id).tolist())
        if not np.any(valid):
            state.update(status='UNCALIBRATED',reason='NO_VALID_GROUND_ROI',calibration_verified=False,units=None)
        return picture,valid.astype(np.uint8)*255,state

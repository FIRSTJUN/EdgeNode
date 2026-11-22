"""Final Planning-only APF arbitration. No ROS I/O or controller dependency."""
import copy,hashlib,json,math
import numpy as np
from scipy.interpolate import CubicSpline

LIMIT=.1604669
MOTION=('NORMAL','LANE_CHANGE_OUT','ADJACENT_LANE_FOLLOW','LANE_RETURN')
CHECKS=('sensor_freshness','fusion','calibration','map_lane','lane_permissions','occupancy','footprint_collision','curvature','return_path')
SIMPLE_CHECKS=('sensor_freshness','lidar_registration','vehicle_model','braking','observed_coverage','static_obstacles','footprint_collision','curvature','return_path')


def path_hash(points):
    p=[[float(x[0]),float(x[1])] for x in points]
    return hashlib.sha256(json.dumps(p,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def number(value):return isinstance(value,(int,float)) and not isinstance(value,bool) and math.isfinite(value)


def path_geometry(points):
    q=np.asarray(points,float)
    if q.ndim!=2 or q.shape[1]!=2 or not 5<=len(q)<=10000 or not np.isfinite(q).all():raise ValueError('INVALID_APF_PATH')
    s=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))]
    if np.any(np.diff(s)<1e-6):raise ValueError('DEGENERATE_APF_PATH')
    spline=CubicSpline(s,q);grid=np.linspace(0,s[-1],max(len(s),math.ceil(s[-1]/.05)+1));d=spline(grid,1);dd=spline(grid,2)
    if np.any(np.linalg.norm(d,axis=1)<.5):raise ValueError('DEGENERATE_APF_TANGENT')
    k=(d[:,0]*dd[:,1]-d[:,1]*dd[:,0])/np.maximum(np.linalg.norm(d,axis=1),1e-9)**3
    a=q[1:-1]-q[:-2];b=q[2:]-q[1:-1];c=q[2:]-q[:-2]
    circle=2*(a[:,0]*b[:,1]-a[:,1]*b[:,0])/np.maximum(np.linalg.norm(a,axis=1)*np.linalg.norm(b,axis=1)*np.linalg.norm(c,axis=1),1e-12)
    qd=spline(s,1);qdd=spline(s,2);qk=(qd[:,0]*qdd[:,1]-qd[:,1]*qdd[:,0])/np.maximum(np.linalg.norm(qd,axis=1),1e-9)**3
    maximum=max(float(max(abs(k))),float(max(abs(qk))),float(max(abs(circle))))
    if maximum>LIMIT:raise ValueError('PLANNING_CURVATURE_LIMIT')
    if max(max(abs(np.diff(k))),max(abs(np.diff(qk))))>.04:raise ValueError('PLANNING_CURVATURE_JUMP')
    if max(max(abs(np.diff(np.arctan(2.84*k)))/np.diff(grid)),max(abs(np.diff(np.arctan(2.84*qk)))/np.diff(s)))>.3:raise ValueError('PLANNING_STEERING_RATE')
    return q,maximum


class APFPathSelection:
    def __init__(self,epoch,policy_mode='apf'):
        if policy_mode not in ('apf','apf_simple'):raise ValueError('INVALID_APF_POLICY_MODE')
        self.policy_mode=policy_mode
        self.epoch=epoch;self.history=[];self.packet=None;self.received=None;self.stopped=False;self.reasons=[];self.provider_session=None;self.last_now=None;self.check_since=None
    def remember(self,points,stamp,route_hash):
        self.history.append(dict(points=copy.deepcopy(points),stamp_s=stamp,route_hash=route_hash,path_hash=path_hash(points)));self.history=self.history[-20:]
    def observe(self,packet,receive_time):self.packet=copy.deepcopy(packet);self.received=receive_time
    def stop(self,reasons):
        self.stopped=True;self.reasons=list(dict.fromkeys(self.reasons+list(reasons)));return self.result('STOP',reasons=self.reasons)
    @staticmethod
    def result(state,points=(),reasons=(),cap=0.,reference=None):
        return dict(state=state,points=list(points),rejection_reasons=list(reasons),speed_cap_kmh=cap,motion_allowed=state in MOTION and bool(points),reference=reference)
    def select(self,now,wall,route_hash,ego,drive_requested,source_ok,world_ok=True):
        if self.stopped:return self.result('STOP',reasons=self.reasons)
        try:return self._select(now,wall,route_hash,ego,drive_requested,source_ok,world_ok)
        except (ValueError,TypeError,KeyError,IndexError) as exc:
            reasons=[str(exc)]
            return self.stop(reasons) if drive_requested else self.result('WAITING_INPUT',reasons=reasons)
    def _select(self,now,wall,route_hash,ego,drive_requested,source_ok,world_ok):
        if not number(now) or not number(wall):raise ValueError('INVALID_PLANNING_CLOCK')
        if self.last_now is not None and now<self.last_now:return self.stop(['CLOCK_REWIND'])
        self.last_now=now
        if not source_ok:raise ValueError('APF_OR_REFERENCE_PRODUCER_NOT_EXCLUSIVE')
        if drive_requested and not world_ok:raise ValueError('CONTROL_OWNER_OR_MORAI_WORLD_UNKNOWN')
        p=self.packet
        if not isinstance(p,dict) or self.received is None or not 0<=wall-self.received<=.2:raise ValueError('APF_PROPOSAL_STALE_OR_MISSING')
        expected_mode='APF_SIMPLE_PLANNING' if self.policy_mode=='apf_simple' else 'APF_PLANNING'
        if p.get('schema')!=1 or p.get('mode')!=expected_mode or p.get('frame_id')!='map' or p.get('provenance')!='REAL_KCITY_LIVE':raise ValueError('APF_PROPOSAL_CONTRACT')
        if p.get('planning_epoch')!=self.epoch or p.get('route_hash')!=route_hash:raise ValueError('APF_ROUTE_OR_EPOCH_MISMATCH')
        if not number(p.get('stamp_s')) or not 0<=now-p['stamp_s']<=.2:raise ValueError('APF_SOURCE_EXPIRED')
        session=p.get('provider_session')
        if not isinstance(session,str) or not session:raise ValueError('APF_SESSION_MISSING')
        if self.provider_session and session!=self.provider_session:return self.stop(['APF_PROVIDER_RESTART_REQUIRES_MANUAL_SESSION'])
        self.provider_session=session
        state=p.get('state')
        if state=='STOP':return self.stop(p.get('rejection_reasons') or ['APF_STOP'])
        if state=='WAITING_INPUT':raise ValueError('APF_INPUT_NOT_READY')
        if state=='AVOIDANCE_CHECK':
            self.check_since=self.check_since if self.check_since is not None else wall
            if wall-self.check_since>.5:return self.stop(['AVOIDANCE_EVALUATION_TIMEOUT'])
            return self.result(state,reasons=['EVALUATING_NO_MOTION'])
        self.check_since=None
        if state not in MOTION:raise ValueError('APF_STATE_UNKNOWN')
        if not number(p.get('input_expiry_s')) or now>p['input_expiry_s']:raise ValueError('APF_INPUT_EXPIRED')
        required_checks=SIMPLE_CHECKS if self.policy_mode=='apf_simple' else CHECKS
        if p.get('validated') is not True or any(p.get('checks',{}).get(k) is not True for k in required_checks):raise ValueError('APF_SAFETY_GATES_NOT_VERIFIED')
        reference=next((r for r in reversed(self.history) if r['path_hash']==p.get('reference_hash') and abs(r['stamp_s']-p.get('reference_stamp_s',-1))<1e-6 and r['route_hash']==route_hash and 0<=now-r['stamp_s']<=.5),None)
        if reference is None:raise ValueError('UNRECOGNIZED_OR_EXPIRED_REFERENCE')
        points=p['points']
        if path_hash(points)!=p.get('path_hash'):raise ValueError('APF_PATH_HASH_MISMATCH')
        if state=='NORMAL':
            if p['path_hash']!=reference['path_hash']:raise ValueError('NORMAL_MUST_USE_ORIGINAL_LOCAL_PATH')
            selected=reference['points']
        else:selected=points
        q,maximum=path_geometry([[x[0],x[1]] for x in selected])
        if ego is None or len(ego)!=3 or not all(number(v) for v in ego) or np.linalg.norm(q[0]-np.asarray(ego[:2]))>.35:raise ValueError('APF_START_NOT_AT_CURRENT_EGO')
        heading=math.atan2(q[1,1]-q[0,1],q[1,0]-q[0,0])
        if abs(math.atan2(math.sin(heading-ego[2]),math.cos(heading-ego[2])))>.15:raise ValueError('APF_START_HEADING_MISMATCH')
        cap=p.get('speed_cap_kmh');metric=p.get('max_curvature_1pm');clear=p.get('minimum_clearance_m')
        if not number(cap) or not 0<cap<=3 or not number(metric) or not 0<=metric<=LIMIT or maximum>metric+.002:raise ValueError('APF_LIMIT_REPORT_INVALID')
        if state!='NORMAL' and clear is None:raise ValueError('APF_CLEARANCE_REPORT_MISSING')
        if clear is not None and (not number(clear) or clear<=0):raise ValueError('APF_COLLISION_REPORT_INVALID')
        return self.result(state,selected,cap=cap,reference=reference)

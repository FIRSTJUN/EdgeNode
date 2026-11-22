"""Single-input mux at the controller. No publisher and no execution authority."""
import hashlib,json,math
from .pure_pursuit import PurePursuit


def digest(points):
    return hashlib.sha256(json.dumps([[float(p[0]),float(p[1])] for p in points],
        separators=(',',':'),allow_nan=False).encode()).hexdigest()


class SelectedPathInput:
    def __init__(self):
        self.armed=False;self.disabled=False;self.packet=None;self.received=None
        self.active_hash=None;self.last_now=None

    def receive(self,packet,monotonic_s):
        self.packet=packet;self.received=monotonic_s

    def select(self,*,enabled,now,monotonic_s,normal_points,pose,owner_valid):
        if enabled:self.armed=True
        elif self.armed:self.disabled=True
        if not self.armed:return normal_points,'NORMAL_PATH'
        if self.disabled:return None,'DISABLED_AFTER_ARMING'
        try:
            p=self.packet
            if self.last_now is not None and now<self.last_now:return None,'CLOCK_REWOUND'
            self.last_now=now
            if (not owner_valid or not isinstance(p,dict) or self.received is None
                    or not 0<=monotonic_s-self.received<=.5
                    or not 0<p['stamp_s']<=now<=p['valid_until_s']<=p['stamp_s']+.1+1e-6
                    or p.get('frame_id')!='map' or not p.get('route_id')):
                return None,'SELECTION_MISSING_STALE_OR_OWNER_INVALID'
            if (p.get('control_integration_enabled') is not True or p.get('safety_gate_armed') is not True
                    or p.get('safety_gate_state') not in ('NORMAL','AVOIDANCE_AUTHORIZED')):
                return None,'PLANNING_SAFETY_GATE_NOT_READY'
            if p['normal_path_hash']!=digest(normal_points):return None,'NORMAL_REFERENCE_CHANGED'
            if p.get('stop_required') is not False:return None,p.get('state','STOP_REQUIRED')
            if p['state']=='NORMAL_PATH':
                if self.active_hash and p.get('reasons')!=['VERIFIED_RETURN_COMPLETE']:
                    return None,'UNVERIFIED_RETURN'
                self.active_hash=None
                return normal_points,'NORMAL_PATH'
            if (p['state'] not in ('OVERTAKE_ACTIVE','RETURN_TO_ROUTE')
                    or p.get('execution_status')!='EXECUTION_AUTHORIZED'
                    or p.get('execution_authorized') is not True or p.get('stop_required') is not False):
                return None,p['state']
            points=p['selected_points_xyz'];identity=digest(points)
            if identity!=p.get('selected_path_hash'):return None,'SELECTED_PATH_HASH_MISMATCH'
            if self.active_hash and identity!=self.active_hash:return None,'ACTIVE_PATH_CHANGED'
            if self.active_hash is None:
                if pose is None or math.dist(points[0][:2],pose[:2])>.05:
                    return None,'START_POSE_MISMATCH'
            limits=p.get('tracking_limits') or {}
            if limits.get('verified') is not True:return None,'TRACKING_LIMITS_UNVERIFIED'
            error,heading=limits['max_lateral_error_m'],limits['max_heading_error_rad']
            if not (type(error) in (float,int) and type(heading) in (float,int)
                    and math.isfinite(error) and math.isfinite(heading) and error>0 and 0<heading<math.pi/2):
                return None,'INVALID_TRACKING_LIMITS'
            projection=PurePursuit().compute(points,*pose)
            if projection is None or projection['nearest_distance_m']>error:return None,'TRACKING_ERROR'
            i=projection['nearest_segment_index'];a,b=points[i:i+2]
            yaw=math.atan2(b[1]-a[1],b[0]-a[0])
            if abs(math.atan2(math.sin(pose[2]-yaw),math.cos(pose[2]-yaw)))>heading:
                return None,'TRACKING_HEADING_ERROR'
            self.active_hash=identity
            return points,p['state']
        except (KeyError,TypeError,ValueError,OverflowError,AttributeError,IndexError):return None,'MALFORMED_SELECTION'

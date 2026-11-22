"""Separate MORAI-function-only path input; never accepts operational authority."""
import math
from .selected_path_input import digest
from .pure_pursuit import PurePursuit


class MoraiPathInput:
    def __init__(self):
        self.packet=None;self.received=None;self.active_hash=None;self.last_now=None

    def receive(self,packet,received):self.packet=packet;self.received=received

    def select(self,*,now,monotonic_s,normal_points,pose,owner_valid):
        try:
            p=self.packet
            if self.last_now is not None and now<self.last_now:return None,'CLOCK_REWOUND'
            self.last_now=now
            if (not owner_valid or not isinstance(p,dict) or self.received is None
                    or not 0<=monotonic_s-self.received<=.5
                    or p.get('mode')!='MORAI_OVERTAKE_FUNCTION' or p.get('frame_id')!='map'
                    or not p.get('route_id') or not 0<p['stamp_s']<=now<=p['valid_until_s']<=p['stamp_s']+.1+1e-6
                    or p.get('normal_path_hash')!=digest(normal_points)):
                return None,'MORAI_SELECTION_INVALID_OR_STALE'
            if p.get('reasons')==['DRIVE_DISABLED']:
                self.active_hash=None;return None,'DRIVE_DISABLED'
            if p.get('stop_required') is not False:return None,p.get('state','STOP_REQUIRED')
            if p['state'] in ('NORMAL_DRIVE','OBSTACLE_DETECTED'):
                if self.active_hash and p.get('reasons')!=['RETURN_COMPLETE']:return None,'RETURN_NOT_CONFIRMED'
                self.active_hash=None;return normal_points,'NORMAL_DRIVE'
            if p['state'] not in ('LANE_CHANGE_LEFT','PASS_OBSTACLE','RETURN_TO_ORIGINAL_LANE'):
                return None,'MORAI_STATE_NOT_MOTION'
            points=p['selected_points_xyz'];identity=digest(points)
            if identity!=p['selected_path_hash']:return None,'MORAI_PATH_HASH_MISMATCH'
            if self.active_hash and self.active_hash!=identity:return None,'MORAI_ACTIVE_PATH_CHANGED'
            if self.active_hash is None and math.dist(points[0][:2],pose[:2])>.05:return None,'MORAI_START_POSE_MISMATCH'
            q=PurePursuit().compute(points,*pose)
            if q is None or q['nearest_distance_m']>.5:return None,'MORAI_TRACKING_ERROR'
            i=q['nearest_segment_index'];a,b=points[i:i+2];yaw=math.atan2(b[1]-a[1],b[0]-a[0])
            if abs(math.atan2(math.sin(pose[2]-yaw),math.cos(pose[2]-yaw)))>math.radians(20):return None,'MORAI_TRACKING_HEADING_ERROR'
            self.active_hash=identity;return points,p['state']
        except (KeyError,TypeError,ValueError,IndexError,AttributeError,OverflowError):return None,'MORAI_MALFORMED_SELECTION'

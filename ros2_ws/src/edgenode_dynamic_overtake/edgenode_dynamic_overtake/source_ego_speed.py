"""Pair raw Ego status speed to LiDAR source time; never use simulator truth."""
from bisect import bisect_left
from collections import deque
import math

class SourceSpeedHistory:
    def __init__(self,max_gap_s=.25):self.rows=deque(maxlen=500);self.max_gap_ns=round(max_gap_s*1e9)
    def add(self,stamp,speed_mps):
        if type(stamp)is not int or stamp<=0 or not math.isfinite(speed_mps) or speed_mps<0:return False
        if self.rows and stamp<=self.rows[-1][0]:return False
        self.rows.append((stamp,speed_mps));return True
    def sample(self,stamp):
        if type(stamp)is not int:return None
        rows=list(self.rows);i=bisect_left([r[0] for r in rows],stamp)
        if i<len(rows) and rows[i][0]==stamp:return dict(speed_mps=rows[i][1],source_bracket_ns=[stamp,stamp])
        if i==0 or i==len(rows):return None
        a,v=rows[i-1];b,u=rows[i]
        if b-a>self.max_gap_ns:return None
        f=(stamp-a)/(b-a)
        return dict(speed_mps=(1-f)*v+f*u,source_bracket_ns=[a,b])

def apply_source_speed(value,sample):
    if sample is None or value.get('ego_source_pose') is None:
        value['ready']=False;value['reason']='D_SOURCE_EGO_SPEED_UNPAIRED'
        for track in value['tracks']:track['usable']=False
        return
    pose,previous=value['ego_source_pose'];speed=sample['speed_mps']
    forward=(math.cos(pose[2]),math.sin(pose[2]));left=(-forward[1],forward[0])
    value['localization_source_ego_speed_mps']=previous
    value['ego_source_pose']=[pose,speed]
    value['source_ego_speed']=dict(sample)
    value['source_ego_speed'].setdefault('basis','RAW_EGO_STATUS_SOURCE_TIME_INTERPOLATION_NO_EXTRAPOLATION')
    for track in value['tracks']:
        ego_velocity=sample.get('velocity_xy_mps',[speed*f for f in forward])
        relative=[v-e for v,e in zip(track['velocity_xy_mps'],ego_velocity)]
        track['relative_velocity_xy_mps']=relative
        track['relative_forward_mps']=sum(v*f for v,f in zip(relative,forward))
        track['relative_left_mps']=sum(v*f for v,f in zip(relative,left))


def source_pose_velocity(history,stamp,interval_s=.3):
    """Velocity in the same source-clock coordinate basis as tracked positions."""
    if type(stamp)is not int:return None
    current=history.sample(stamp);previous=history.sample(stamp-round(interval_s*1e9))
    if current is None or previous is None:return None
    velocity=[(a-b)/interval_s for a,b in zip(current[0][:2],previous[0][:2])]
    if not all(math.isfinite(v) for v in velocity) or math.hypot(*velocity)>30.:return None
    return dict(speed_mps=math.hypot(*velocity),velocity_xy_mps=velocity,
        source_bracket_ns=[stamp-round(interval_s*1e9),stamp],
        basis='SOURCE_LOCALIZATION_DISPLACEMENT_SAME_CLOCK_AS_OBJECT_TRACK_NO_EXTRAPOLATION')


def source_raw_position_velocity(history,stamp,interval_s=.3):
    """Measured ROS world positions, not EKF or simulator-reported speed units."""
    value=source_pose_velocity(history,stamp,interval_s)
    if value is not None:value['basis']='SOURCE_RAW_EGO_POSITION_DISPLACEMENT_SAME_CLOCK_AS_TRACKS_NO_EXTRAPOLATION'
    return value

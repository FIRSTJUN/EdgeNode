"""D dynamic command bound; physical safety limits remain independent."""
import math
LATERAL_COMMAND_MPS2 = 1.35
SPEED_RESERVE_KMH = 1.0
NOMINAL_SPEED_KMH = 20.0

def command_limit(speed_kmh, target_kmh, wheelbase_m, max_angle_rad, base_limit):
    values=(speed_kmh,target_kmh,wheelbase_m,max_angle_rad,base_limit)
    if not all(math.isfinite(v) for v in values) or min(wheelbase_m,max_angle_rad,base_limit)<=0:
        raise ValueError('invalid D steering envelope input')
    guard_speed=(max(abs(speed_kmh),target_kmh,NOMINAL_SPEED_KMH)+SPEED_RESERVE_KMH)/3.6
    return min(base_limit,math.atan(wheelbase_m*LATERAL_COMMAND_MPS2/guard_speed**2)/max_angle_rad)

class BoundedPurePursuit:
    """Clip only the command before original sign conversion and actuator slew."""
    def __init__(self, original, limit):
        self.original=original;self.limit=limit
        self.wheelbase_m=original.wheelbase_m
        self.max_wheel_angle_rad=original.max_wheel_angle_rad
    def compute(self,*args,**kwargs):
        result=self.original.compute(*args,**kwargs)
        if result is None:return None
        result=dict(result)
        result['steering_normalized']=max(-self.limit,min(self.limit,result['steering_normalized']))
        return result

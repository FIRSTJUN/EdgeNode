"""D rollout adapter: prevalidate its immutable control window once.

The projection, target interpolation and steering arithmetic below is copied
verbatim from the completed Control PurePursuit.compute. Control is unchanged.
The owning rollout never mutates its prepared points. A replacement list
forces complete revalidation, including duration_s replanning windows.
"""
import math
from edgenode_control.pure_pursuit import _finite_number

class PreparedPurePursuit:
    def __init__(self, original):
        self.original=original;self.wheelbase_m=original.wheelbase_m
        self.max_wheel_angle_rad=original.max_wheel_angle_rad
        self.source=None;self.prepared=None
    def compute(self, local_path_points, vehicle_x, vehicle_y, vehicle_yaw_rad, lookahead_distance_m=2.5):
        values=(vehicle_x,vehicle_y,vehicle_yaw_rad,lookahead_distance_m,self.wheelbase_m,self.max_wheel_angle_rad)
        if not all(_finite_number(v) for v in values) or min(self.wheelbase_m,self.max_wheel_angle_rad,lookahead_distance_m)<=0:return None
        if self.source is not local_path_points:
            if not isinstance(local_path_points,(list,tuple)) or len(local_path_points)<2:return None
            if any(not isinstance(p,(list,tuple)) or len(p)!=3 or not all(_finite_number(v) for v in p) for p in local_path_points):return None
            points=[[float(v) for v in p] for p in local_path_points];lengths=[];cumulative=[0.]
            for a,b in zip(points,points[1:]):
                length=math.hypot(b[0]-a[0],b[1]-a[1]);arc=cumulative[-1]+length
                if not math.isfinite(length) or not math.isfinite(arc):return None
                lengths.append(length);cumulative.append(arc)
            if max(lengths)<=1e-9:return None
            self.source=local_path_points;self.prepared=(points,lengths,cumulative)
        points,lengths,cumulative=self.prepared
        x,y,yaw=float(vehicle_x),float(vehicle_y),float(vehicle_yaw_rad)
        nearest_distance = math.inf
        current_arc = None
        nearest_segment_index = None
        for index, length in enumerate(lengths):
            if length == 0.0:
                continue
            a, b = points[index:index + 2]
            unit_x = (b[0] - a[0]) / length
            unit_y = (b[1] - a[1]) / length
            along = (x - a[0]) * unit_x + (y - a[1]) * unit_y
            if not math.isfinite(along):
                return None
            along = max(0.0, min(length, along))
            fraction = along / length
            projection_x = (1.0 - fraction) * a[0] + fraction * b[0]
            projection_y = (1.0 - fraction) * a[1] + fraction * b[1]
            distance = math.hypot(x - projection_x, y - projection_y)
            if not math.isfinite(distance):
                return None
            if distance < nearest_distance:
                nearest_distance = distance
                current_arc = cumulative[index] + along
                nearest_segment_index = index

        if current_arc is None:
            return None
        total_length = cumulative[-1]
        target_arc = current_arc + min(float(lookahead_distance_m), total_length - current_arc)
        target = None
        target_segment_index = None
        if target_arc >= total_length:
            target = points[-1].copy()
            target_segment_index = len(lengths) - 1
        else:
            for index, length in enumerate(lengths):
                if length == 0.0 or cumulative[index + 1] < target_arc:
                    continue
                fraction = max(0.0, min(1.0, (target_arc - cumulative[index]) / length))
                target = [
                    (1.0 - fraction) * a + fraction * b
                    for a, b in zip(points[index], points[index + 1])
                ]
                target_segment_index = index
                break

        if target is None:
            return None
        dx, dy = target[0] - x, target[1] - y
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        forward = cos_yaw * dx + sin_yaw * dy
        left = -sin_yaw * dx + cos_yaw * dy
        ld2 = dx * dx + dy * dy
        if not all(math.isfinite(value) for value in (*target, target_arc, forward, left, ld2)):
            return None
        if forward <= 0.1 or ld2 <= 0.0:
            return None

        curvature = 2.0 * left / ld2
        wheel_curvature = float(self.wheelbase_m) * curvature
        if not math.isfinite(curvature) or not math.isfinite(wheel_curvature):
            return None
        max_angle = float(self.max_wheel_angle_rad)
        angle = max(-max_angle, min(max_angle, math.atan(wheel_curvature)))
        normalized = max(-1.0, min(1.0, angle / max_angle))
        return {
            'target_point': target,
            'target_arc_m': target_arc,
            'target_distance_m': math.sqrt(ld2),
            'target_forward_m': forward,
            'target_left_m': left,
            'nearest_distance_m': nearest_distance,
            'current_arc_m': current_arc,
            'curvature': curvature,
            'steering_angle_rad': angle,
            'steering_normalized': normalized,
            'nearest_segment_index': nearest_segment_index,
            'target_segment_index': target_segment_index,
        }

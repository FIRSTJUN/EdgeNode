"""D prediction only: vector proposals with original scalar PP arithmetic.

NumPy proposes nearby segments; every proposed segment and every returned
number is recomputed by the original scalar projection and target equations.
Completed Control and ordinary static rollouts remain unchanged.
"""
import math
import numpy as np
from bisect import bisect_left
from edgenode_control.pure_pursuit import _finite_number
from edgenode_control.dynamic_lookahead import calculate_lookahead_distance,path_lookahead_distance
from .prepared_pp import PreparedPurePursuit

class VectorPreparedPurePursuit(PreparedPurePursuit):
    def _prepare_vectors(self,source):
        if self.source is not source:return
        pts,lengths,_=self.prepared
        self._valid=np.flatnonzero(np.asarray(lengths)>0.)
        array=np.asarray(pts,dtype=float)
        self._a=array[:-1][self._valid,:2];self._b=array[1:][self._valid,:2]
        self._length=np.asarray(lengths)[self._valid]
        self._unit=(self._b-self._a)/self._length[:,None]
        self._maximum=float(np.abs(array).max())

    def _scalar_compensated(self,points,x,y,yaw,*,speed_kmh,
            measured_curvature,prediction_time_sec,lookahead_distance_m):
        """Prepared form of Control's unchanged scalar compensated PP."""
        values=(speed_kmh,measured_curvature,prediction_time_sec)
        if (not all(_finite_number(v) for v in values) or speed_kmh<0
                or not 0<=prediction_time_sec<=.5):return None
        measured=super().compute(points,x,y,yaw,lookahead_distance_m)
        if measured is None or prediction_time_sec==0:return measured
        distance=speed_kmh/3.6*prediction_time_sec
        angle=yaw+measured_curvature*distance
        if abs(measured_curvature)<1e-12:
            px,py=x+distance*math.cos(yaw),y+distance*math.sin(yaw)
        else:
            px=x+(math.sin(angle)-math.sin(yaw))/measured_curvature
            py=y+(math.cos(yaw)-math.cos(angle))/measured_curvature
        result=super().compute(points,px,py,angle,lookahead_distance_m)
        if result is None:return None
        result['predicted_nearest_distance_m']=result['nearest_distance_m']
        result['nearest_distance_m']=measured['nearest_distance_m']
        result['prediction_pose']=(px,py,angle)
        return result

    def _scalar_result(self, x, y, yaw, lookahead_distance_m, candidates):
        """Recompute a proposal with the original scalar PP arithmetic.

        ``candidates`` can only reduce the segments visited by the unchanged
        scalar projection below.  It never supplies a distance, arc, target,
        or steering result.  Candidate order is path order, so exact ties keep
        the first segment just like Control's ``PurePursuit.compute``.
        """
        points,lengths,cumulative=self.prepared
        nearest_distance = math.inf
        current_arc = None
        nearest_segment_index = None
        for index in candidates:
            index=int(index)
            length=lengths[index]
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
            # Original scalar loop accepts the first segment whose END arc is
            # >= target_arc.  bisect_left has exactly that equality behavior;
            # a zero-length run begins after the preceding accepted segment.
            index=bisect_left(cumulative,target_arc,1)-1
            while index<len(lengths) and lengths[index]==0.0:index+=1
            if index<len(lengths):
                length=lengths[index]
                fraction=max(0.0,min(1.0,
                    (target_arc-cumulative[index])/length))
                target=[(1.0-fraction)*a+fraction*b
                        for a,b in zip(points[index],points[index+1])]
                target_segment_index=index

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

    def _batch_candidates(self, positions):
        """Propose path-ordered candidates for two poses, or request fallback."""
        queries=np.asarray(positions,dtype=float)
        if queries.shape!=(2,2) or not np.isfinite(queries).all():return None
        if max(self._maximum,float(np.abs(queries).max()))>1e6:return None
        # Axis-separated residuals avoid a temporary (pose,segment,xy) tensor.
        # This is only the proposal; the scalar code below still recomputes
        # projection interpolation exactly in Control's original operation order.
        dx=queries[:,0,None]-self._a[None,:,0]
        dy=queries[:,1,None]-self._a[None,:,1]
        along=np.maximum(0.,np.minimum(self._length[None,:],
            dx*self._unit[None,:,0]+dy*self._unit[None,:,1]))
        dx=dx-along*self._unit[None,:,0]
        dy=dy-along*self._unit[None,:,1]
        squared=dx*dx+dy*dy
        minimum=squared.min(axis=1)
        if not np.isfinite(minimum).all():return None
        result=[]
        for row,lowest in zip(squared,minimum):
            # Wider than double rounding error.  Ambiguous candidates are all
            # retained and the original scalar comparison resolves the tie.
            tolerance=max(1e-8,abs(float(lowest))*1e-12)
            candidates=self._valid[row<=lowest+tolerance]
            # Many indistinguishable proposals are cheaper and clearer to
            # resolve by the complete scalar scan.  No arbitrary subset is
            # ever allowed to decide such a geometry.
            if not len(candidates) or len(candidates)>64:return None
            result.append(candidates)
        return result

    def compute_compensated_exact_batch(self,points,x,y,yaw,*,speed_kmh,
            measured_curvature,prediction_time_sec,lookahead_distance_m=2.5):
        """Exact compensated PP with one proposal pass for its two poses.

        Control's measured and response poses share one NumPy proposal.  Both
        results are then independently recomputed by ``_scalar_result``.  A
        new/malformed path, large coordinates, or any non-finite proposal uses
        the original compensated implementation instead.
        """
        values=(speed_kmh,measured_curvature,prediction_time_sec)
        if (not all(_finite_number(v) for v in values) or speed_kmh<0
                or not 0<=prediction_time_sec<=.5):return None
        if self.source is not points:
            result=self._scalar_compensated(points,x,y,yaw,
                speed_kmh=speed_kmh,measured_curvature=measured_curvature,
                prediction_time_sec=prediction_time_sec,
                lookahead_distance_m=lookahead_distance_m)
            self._prepare_vectors(points)
            return result
        measured_values=(x,y,yaw,lookahead_distance_m,self.wheelbase_m,
                         self.max_wheel_angle_rad)
        if (not all(_finite_number(v) for v in measured_values)
                or min(self.wheelbase_m,self.max_wheel_angle_rad,
                       lookahead_distance_m)<=0):return None
        if prediction_time_sec==0:
            return self.compute(points,x,y,yaw,lookahead_distance_m)
        distance=speed_kmh/3.6*prediction_time_sec
        angle=yaw+measured_curvature*distance
        if abs(measured_curvature)<1e-12:
            px,py=x+distance*math.cos(yaw),y+distance*math.sin(yaw)
        else:
            px=x+(math.sin(angle)-math.sin(yaw))/measured_curvature
            py=y+(math.cos(yaw)-math.cos(angle))/measured_curvature
        candidates=self._batch_candidates(((x,y),(px,py)))
        if candidates is None:
            return self._scalar_compensated(points,x,y,yaw,
                speed_kmh=speed_kmh,measured_curvature=measured_curvature,
                prediction_time_sec=prediction_time_sec,
                lookahead_distance_m=lookahead_distance_m)
        measured=self._scalar_result(float(x),float(y),float(yaw),
            float(lookahead_distance_m),candidates[0])
        if measured is None:return None
        result=self._scalar_result(float(px),float(py),float(angle),
            float(lookahead_distance_m),candidates[1])
        if result is None:return None
        result['predicted_nearest_distance_m']=result['nearest_distance_m']
        result['nearest_distance_m']=measured['nearest_distance_m']
        result['prediction_pose']=(px,py,angle)
        return result

    def compute(self,local_path_points,vehicle_x,vehicle_y,vehicle_yaw_rad,lookahead_distance_m=2.5):
        values=(vehicle_x,vehicle_y,vehicle_yaw_rad,lookahead_distance_m,self.wheelbase_m,self.max_wheel_angle_rad)
        if not all(_finite_number(v) for v in values) or min(self.wheelbase_m,self.max_wheel_angle_rad,lookahead_distance_m)<=0:return None
        if self.source is not local_path_points:
            result=super().compute(local_path_points,vehicle_x,vehicle_y,vehicle_yaw_rad,lookahead_distance_m)
            self._prepare_vectors(local_path_points)
            return result
        if max(self._maximum,abs(vehicle_x),abs(vehicle_y))>1e6:
            return super().compute(local_path_points,vehicle_x,vehicle_y,vehicle_yaw_rad,lookahead_distance_m)
        x,y,yaw=float(vehicle_x),float(vehicle_y),float(vehicle_yaw_rad)
        delta=np.asarray((x,y))-self._a
        along=np.maximum(0.,np.minimum(self._length,delta[:,0]*self._unit[:,0]+delta[:,1]*self._unit[:,1]))
        fraction=along/self._length
        projection=(1.-fraction[:,None])*self._a+fraction[:,None]*self._b
        d=np.asarray((x,y))-projection;squared=d[:,0]*d[:,0]+d[:,1]*d[:,1];minimum=float(squared.min())
        if not math.isfinite(minimum):return super().compute(local_path_points,vehicle_x,vehicle_y,vehicle_yaw_rad,lookahead_distance_m)
        # Proposals are intentionally wider than double rounding error. They
        # grant no nearest-distance or control result; original scalar code does.
        candidates=self._valid[squared<=minimum+max(1e-8,abs(minimum)*1e-12)]
        return self._scalar_result(x,y,yaw,float(lookahead_distance_m),candidates)


class PreparedLookahead:
    def __init__(self,points,minimum,maximum,preview,budget):
        self.points=points;self.minimum=minimum;self.maximum=maximum;self.preview=preview;self.budget=budget
        headings=[math.atan2(b[1]-a[1],b[0]-a[0]) for a,b in zip(points,points[1:]) if math.hypot(b[0]-a[0],b[1]-a[1])>1e-9]
        variation=sum(abs((b-a+math.pi)%(2*math.pi)-math.pi) for a,b in zip(headings,headings[1:]))
        self.constant=bool(headings and math.isfinite(budget) and budget>0 and variation<budget-1e-12)
    def get(self,speed,pose):
        if self.constant and len(pose)==3 and all(math.isfinite(v) for v in pose):
            return calculate_lookahead_distance(speed,self.minimum,self.maximum,self.preview)
        return path_lookahead_distance(speed,self.points,pose,self.minimum,self.maximum,self.preview,self.budget)

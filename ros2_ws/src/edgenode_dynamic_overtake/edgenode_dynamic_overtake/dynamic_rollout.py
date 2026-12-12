"""D-only rollout of the delay-compensated command, with all original gates.

Derived from preserved StaticObstaclePlanner._rollout. Ordinary D static
rollouts and completed A/B/C algorithms continue using that original method.
"""
import math
from collections import deque
from edgenode_control.dynamic_lookahead import calculate_lookahead_distance,path_lookahead_distance
from edgenode_control.pure_pursuit import PurePursuit
from edgenode_control.steering_command import to_morai_front_steer,limit_steering_change
from .fixed_path_work import control_local_path,prepare
from edgenode_planning.lane_geometry import arc
from edgenode_planning.search_budget import check as check_search_budget
from edgenode_planning.static_obstacle_planner import bicycle_step
from edgenode_planning.lattice_path import poses
from .command_envelope import D_PREDICTION_TIME_SEC
from .vector_pp import PreparedLookahead


class CertifiedPathCorridor:
    """Exact map-safe tube proved by the immediately preceding path sweep.

    The certificate never proves obstacle clearance or controller tracking.
    It only lets a rollout skip duplicate immutable-map queries when its exact
    swept body is wholly covered by the union of path sweeps that were already
    checked with the unchanged tracking margin.  Any context mismatch or
    coverage miss falls back to the original map and boundary checks.
    """
    def __init__(self,owner,points):
        from shapely.geometry import Polygon
        from shapely.ops import unary_union
        from shapely.prepared import prep
        margin=owner.config.tracking_limit_m+owner._planning_tracking_reserve
        shapes=[];path_poses=poses(points)
        for first,second in zip(path_poses,path_poses[1:]):
            swept=owner._fixed_body_geometry(first,second)[0]
            shape=Polygon(owner._inflate(swept,margin))
            if shape.is_empty or not shape.is_valid:
                raise ValueError('invalid certified path sweep')
            shapes.append(shape)
        if not shapes:raise ValueError('empty certified path corridor')
        geometry=unary_union(shapes)
        if geometry.is_empty or not geometry.is_valid:
            raise ValueError('invalid certified path corridor union')
        self.points=points;self.context=owner._geometry_context()
        self.geometry=geometry;self.prepared=prep(geometry)
        self.queries=0;self.hits=0

    @classmethod
    def from_prepared_wkb(cls,owner,points,geometry_wkb):
        """Adopt the exact map-only tube built by the proposal worker.

        The owner accepts this only after matching the worker's map, config,
        body and proposal generation.  It may then replace immutable-map
        queries in both the live path sweep and controller rollout.  Current
        raw obstacles, controller tracking and every source-time gate still
        run in the owner.
        """
        from shapely.wkb import loads
        from shapely.prepared import prep
        if type(geometry_wkb)is not bytes:
            raise ValueError('invalid prepared corridor wire')
        geometry=loads(geometry_wkb)
        if geometry.is_empty or not geometry.is_valid:
            raise ValueError('invalid prepared corridor geometry')
        result=cls.__new__(cls)
        result.points=points;result.context=owner._geometry_context()
        result.geometry=geometry;result.prepared=prep(geometry)
        result.queries=0;result.hits=0
        return result

    def covers(self,owner,geometry):
        from shapely.geometry import Polygon
        self.queries+=1
        if self.context!=owner._geometry_context():return False
        shape=Polygon(geometry[0])
        if not shape.is_valid:return False
        result=self.prepared.covers(shape)
        self.hits+=int(result)
        return result

    def diagnostics(self):
        return dict(queries=self.queries,hits=self.hits,
            fallbacks=self.queries-self.hits,
            only_immutable_map_queries_skipped=True,
            obstacle_and_tracking_gates_retained=True)

def _rollout_distance(self, speed, validation_speed_floor_kmh):
    """Return the unchanged rollout support for an explicitly capped speed.

    Ordinary D validation continues to call the planner's original helper.
    The explicit branch is used only while reacquiring steering after a
    zero-speed kinematic-time hold, so the validated speed and commanded cap
    are identical without changing the 0.15 m tracking limit.
    """
    velocity=max(speed,validation_speed_floor_kmh)/3.6
    lookahead=calculate_lookahead_distance(velocity*3.6,
        self.config.lookahead_min_m,self.config.lookahead_max_m,
        self.config.lookahead_preview_time_sec)
    if self.config.continuous_lane_follow:
        return (velocity*self.config.rollout_seconds+max(lookahead,
            self.body.wheelbase_m+self.body.front_overhang_m)
            +2*self.config.tracking_limit_m)
    return (2*velocity*self.config.rollout_seconds+lookahead
            +2*self.config.tracking_limit_m)


def dynamic_rollout(self, points, pose, speed, actual_curvature, obstacles,
        duration_s=None, validation_speed_floor_kmh=None):
    self._check_phase='PP_ROLLOUT'
    floor=self.config.avoid_speed_kmh
    if validation_speed_floor_kmh is not None:
        floor=float(validation_speed_floor_kmh)
        if (not math.isfinite(floor) or floor<0.
                or floor>self.config.avoid_speed_kmh):
            raise ValueError('D_INVALID_REACQUISITION_SPEED_FLOOR')
    velocity=max(speed,floor)/3.6
    lookahead=calculate_lookahead_distance(velocity*3.6,self.config.lookahead_min_m,
        self.config.lookahead_max_m,self.config.lookahead_preview_time_sec)
    if abs(actual_curvature)>self.config.curvature_limit:
        return 'ACTUAL_CURVATURE'
    fixed_points=prepare(points)
    if fixed_points is None:return 'INVALID_CONTROL_WINDOW'
    try:
        points=control_local_path(fixed_points,pose,self._control_horizon_m)
    except ValueError:
        return 'INVALID_CONTROL_WINDOW'
    # Keep the PP target within the validated window for the full horizon;
    # short configured windows are rejected rather than modeled as a
    # longer path than the actual Control input.
    required=(self._rollout_distance(speed)
        if validation_speed_floor_kmh is None
        else _rollout_distance(self,speed,floor))
    if arc(points)[-1]<required:
        return 'SHORT_CONTROL_HORIZON'
    dt=1/self.config.control_rate_hz
    previous_angle=math.atan(actual_curvature*self.config.wheelbase_m)
    applied_angle=requested_angle=previous_angle
    queue=deque()
    duration=self.config.rollout_seconds if duration_s is None else duration_s
    prepared_lookahead=PreparedLookahead(points,self.config.lookahead_min_m,self.config.lookahead_max_m,self.config.lookahead_preview_time_sec,self.config.lookahead_heading_budget_rad)
    for tick in range(math.ceil(duration/dt)):
        check_search_budget(self)
        if duration_s is not None and tick%max(1,round(self.config.control_rate_hz*.1))==0:
            points=control_local_path(fixed_points,pose,self._control_horizon_m)
        if prepared_lookahead.points is not points:prepared_lookahead=PreparedLookahead(points,self.config.lookahead_min_m,self.config.lookahead_max_m,self.config.lookahead_preview_time_sec,self.config.lookahead_heading_budget_rad)
        lookahead=prepared_lookahead.get(velocity*3.6,pose)
        if lookahead is None:return 'INVALID_LOOKAHEAD'
        compensated=getattr(self.pp,'compute_compensated_exact_batch',None)
        if compensated is None:
            response=PurePursuit.compute_compensated(self.pp,points,*pose,
                speed_kmh=velocity*3.6,
                measured_curvature=math.tan(applied_angle)/self.config.wheelbase_m,
                prediction_time_sec=D_PREDICTION_TIME_SEC,
                lookahead_distance_m=lookahead)
        else:
            response=compensated(points,*pose,speed_kmh=velocity*3.6,
                measured_curvature=math.tan(applied_angle)/self.config.wheelbase_m,
                prediction_time_sec=D_PREDICTION_TIME_SEC,
                lookahead_distance_m=lookahead)
        if response is not None:
            response['steering_normalized']=max(-self._d_command_limit,min(self._d_command_limit,response['steering_normalized']))
        if response is None:
            return 'PP_UNTRACKABLE'
        if response['nearest_distance_m']>self.config.tracking_limit_m:
            self._collision_context=dict(phase='D_DELAY_COMPENSATED_PP',prediction_t_s=tick*dt,pose=tuple(pose),
                speed_kmh=velocity*3.6,tracking_error_m=response['nearest_distance_m'],limit_m=self.config.tracking_limit_m)
            return 'TRACKING_ERROR'
        if (abs(response['steering_normalized'])>self.config.max_front_steer_normalized
                and self.config.steering_slew_limit_radps==0):
            return 'STEERING_CLAMP'
        command=to_morai_front_steer(response['steering_normalized'],self.config.steering_sign,
            self.config.max_front_steer_normalized)
        # Control limits the outgoing command before transport delay.
        # Apply the same ordering here, including the measured initial turn.
        requested_angle=limit_steering_change(
            command/self.config.steering_sign*self.config.max_wheel_angle_rad,
            requested_angle,self.config.steering_slew_limit_radps,dt)
        queue.append((tick*dt+self.config.command_delay_s,requested_angle))
        while queue and queue[0][0]<=tick*dt+1e-12:
            applied_angle=queue.popleft()[1]
        curvature=math.tan(applied_angle)/self.config.wheelbase_m
        lateral=velocity**2*abs(curvature)
        if lateral>self.config.max_lateral_acceleration_mps2:
            self._collision_context=dict(phase='PP_ROLLOUT',prediction_t_s=tick*dt,
                pose=tuple(pose),speed_kmh=velocity*3.6,curvature_m_inv=curvature,
                lateral_acceleration_mps2=lateral,
                limit_mps2=self.config.max_lateral_acceleration_mps2,
                initial_curvature_m_inv=actual_curvature,applied_wheel_angle_rad=applied_angle)
            return 'LATERAL_ACCELERATION'
        wheel_angle=applied_angle
        if abs(wheel_angle-previous_angle)/dt>self.config.max_wheel_rate_radps+1e-9:
            return 'STEERING_RATE'
        previous_angle=wheel_angle
        next_pose=bicycle_step(pose,curvature,velocity*dt)
        reason=self._body_safety(pose,next_pose,obstacles)
        if reason:
            return reason
        pose=next_pose
    return ''

"""Read-only snapshots: diagnostics never decide whether motion is allowed."""
import math


def clean(value):
    if isinstance(value,dict):return {k:clean(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [clean(v) for v in value]
    if value is None or isinstance(value,(str,bool)):return value
    if isinstance(value,(int,float)):
        try:return value if math.isfinite(value) else None
        except OverflowError:return None
    return None


def snapshot(node,*,now_ns,monotonic_ns,previous,drive_status,planning_state,
             match_status,match_distance,match_heading,local_result,local_points,
             speed_valid,recommended_speed):
    start=node._drive_session_start_ns
    samples=dict(getattr(node,'_diagnostic_sensor_times',{}))
    if getattr(node,'_diagnostic_odom_time',None) is not None:
        samples['odom']=node._diagnostic_odom_time
    ages={k:dict(receive_age_s=(monotonic_ns-v[0])/1e9,
                 source_age_s=(now_ns-v[1])/1e9 if v[1] is not None else None)
          for k,v in samples.items()}
    heading_error=None
    if node.latest_pose is not None and local_points:
        yaw=node.latest_pose[2]
        for a,b in zip(local_points,local_points[1:]):
            if math.dist(a[:2],b[:2])>1e-9:
                delta=math.atan2(b[1]-a[1],b[0]-a[0])-yaw
                heading_error=math.degrees(math.atan2(math.sin(delta),math.cos(delta)))
                break
    return clean(dict(
        reason_code=getattr(node,'_drive_expiry_reason',None) or 'EXPIRED_LATCHED',
        previous_state=previous,state='SAFETY_STOP',stamp_ns=now_ns,
        enable_drive=node.get_parameter('enable_drive').value,drive_status=drive_status,
        session_start_ns=start,elapsed_sec=(now_ns-start)/1e9 if start is not None else None,
        effective_duration_sec=node._drive_session_duration_sec,
        configured_duration_sec=node.get_parameter('drive_duration_sec').value,
        planning_state=planning_state,map_match_status=match_status,
        map_match_distance_m=match_distance,map_match_heading_diff_deg=match_heading,
        localization_ready=node.latest_pose is not None,
        local_path_points=len(local_points) if local_points is not None else 0,
        local_path_ready=local_result is not None,speed_ready=speed_valid,
        planning_path_error_m=local_result.get('nearest_distance_m') if local_result else None,
        local_tangent_heading_error_deg=heading_error,
        recommended_speed_kmh=recommended_speed,planned_stop_target_speed_kmh=0.,
        progress_index=node._progress_index,progress_arc_m=node._progress_arc_m,
        last_slew_hard_override=getattr(node,'_speed_slew_override',None),
        sensor_ages=ages,
        age_semantics='Raw receive/source ages, not Control watchdog verdicts; speed/status lack source headers.'))

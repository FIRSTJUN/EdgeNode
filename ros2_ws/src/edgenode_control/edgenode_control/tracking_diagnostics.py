"""Diagnostic copies only; never transform steering, speed, or safety decisions."""
import math
import statistics


def clean(value):
    if isinstance(value,dict):return {k:clean(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [clean(v) for v in value]
    if value is None or isinstance(value,(str,bool)):return value
    if isinstance(value,(int,float)):
        try:return value if math.isfinite(value) else None
        except OverflowError:return None
    return None


def path_summary(points):
    if not points:return dict(points=0,finite_geometry=False)
    valid=all(len(p)==3 and all(math.isfinite(v) for v in p) for p in points)
    if not valid:return dict(points=len(points),finite_geometry=False)
    lengths=[math.dist(a[:2],b[:2]) for a,b in zip(points,points[1:])]
    headings=[math.atan2(b[1]-a[1],b[0]-a[0]) for a,b,d in zip(points,points[1:],lengths) if d>1e-9]
    changes=[abs(math.degrees(math.atan2(math.sin(b-a),math.cos(b-a)))) for a,b in zip(headings,headings[1:])]
    return clean(dict(points=len(points),finite_geometry=True,xy_length_m=sum(lengths),
        min_spacing_m=min(lengths,default=0.),max_spacing_m=max(lengths,default=0.),
        median_spacing_m=statistics.median(lengths) if lengths else 0.,
        duplicate_segments=sum(d<=1e-9 for d in lengths),max_heading_step_deg=max(changes,default=0.)))


def build(node,cmd,state,reason):
    stamp=cmd.header.stamp.sec*1_000_000_000+cmd.header.stamp.nanosec
    context=dict(getattr(node,'_tracking_context',{}))
    selected=context.pop('result',None);baseline=context.pop('baseline_result',None)
    ages={}
    for name,attr in [('pose','localization_stamp_ns'),('path','local_path_stamp_ns'),
                      ('target','target_speed_stamp_ns'),('gps_speed','gps_speed_stamp_ns'),
                      ('ego_speed','status_stamp_ns'),('profile','corner_profile_receive_ns')]:
        t=getattr(node,attr,None);ages[name]=(stamp-t)/1e9 if t is not None else None
    profile=node.corner_profile if isinstance(node.corner_profile,dict) else {}
    keys=('global_max_curvature','local_max_curvature','preview_distance_m','progress_arc_m','stamp_ns','frame_id','straight_global_curvature','straight_local_curvature','straight_support_m','straight_curvature_spacing_m','steering_geometry_json','steering_local_curvature_5m')
    return clean(dict(stamp_ns=stamp,state=state,reason_code=reason,
        context=context,pose=node.latest_pose,
        pose_source_stamp_ns=getattr(node,'localization_source_stamp_ns',None),
        path_source_stamp_ns=getattr(node,'local_path_source_stamp_ns',None),
        path_frame=getattr(node,'local_path_frame_id',None),path_revision=getattr(node,'path_revision',None),
        path_geometry=getattr(node,'path_diagnostics',None),
        baseline=baseline,selected=selected,
        straight_mode=node.straight_lookahead.mode,straight_reason=node.straight_lookahead.reason,
        straight_enabled=node.get_parameter('straight_lookahead_enabled').value,
        spatial_curvature_enabled=node.get_parameter('straight_use_spatial_curvature').value,
        near_curvature_enabled=node.get_parameter('straight_use_near_curvature').value,
        feasibility_guard_enabled=node.get_parameter('path_feasibility_guard_enabled').value,
        curvature_source=node.straight_lookahead.curvature_source,
        profile={k:profile.get(k) for k in keys},
        receive_ages_s=ages,target_speed_kmh=node.target_speed_kmh,
        measured_speed_kmh=node.current_speed_kmh,speed_source=node.active_speed_source,
        front_steer=cmd.front_steer,accel=cmd.accel,brake=cmd.brake,
        note='Atomic Control callback snapshot; command publication does not prove actuator response.'))

"""D observer admission after disruptive setup; never clears a safety fault."""
import math
import time


class DepartureAdmissionError(RuntimeError):
    def __init__(self,rows):
        super().__init__('D stationary post-setup recovery admission failed; vehicle remains disabled')
        self.rows=rows


class MotionPermissionAdmissionError(RuntimeError):
    def __init__(self,rows):
        super().__init__(
            'D tracking motion permission failed while vehicle remained disabled')
        self.rows=rows


def stopped_source_ready(values,maximum_source_age_s=.3):
    sensor=values.get('/planning/s4_sensor_state',{})
    tracks=values.get('/dynamic_tracking/tracks',{})
    age=sensor.get('matched_source_age_sec')
    command=values.get('/ctrl_cmd',{})
    return bool(values.get('/planning/drive_status')=='DISABLED'
        and values.get('/planning/map_match_status')=='MATCHED'
        and values.get('/ego_vehicle_status',{}).get('speed_kmh',float('inf'))<.15
        and command.get('accel')==0. and command.get('brake',0.)>=.6
        and sensor.get('ready') and not sensor.get('recovery_pending') and not sensor.get('latched_reason')
        and isinstance(age,(float,int)) and -.05<=age<=maximum_source_age_s
        and tracks.get('ready') and tracks.get('fixed_sensor_fusion',{}).get('ready'))


def ready_for_departure(values,maximum_source_age_s=.3):
    return bool(stopped_source_ready(values,maximum_source_age_s)
        and values.get('/planning/fsm_state')=='READY'
        and (values.get('/planning/local_path')or{}).get('points',0)>=2)


def tracking_motion_permission_token(values):
    """Return a fail-closed token for the current Planning tracking gate."""
    runtime=values.get('/planning/phase_d_runtime',{})
    hold=runtime.get('tracking_hold',{}) if isinstance(runtime,dict) else {}
    release=hold.get('released_source_ns')
    highest=hold.get('highest_unready_source_ns')
    events=hold.get('events');generation=hold.get('generation')
    cycles=hold.get('validation_cycles')
    tracks=values.get('/dynamic_tracking/tracks',{})
    track_session=tracks.get('tracker_session_id') if isinstance(tracks,dict) else None
    history_consistent=(type(events)is int and events>=0
        and type(generation)is int and generation==events
        and type(cycles)is int and cycles>=0)
    never_held=bool(history_consistent and events==0 and cycles==0
        and highest is None and release is None
        and hold.get('validation_source_ns') is None
        and hold.get('validation_generation') is None
        and hold.get('validation_session') is None
        and hold.get('held_session') is None
        and hold.get('last_source_ns') is None)
    released_after_hold=bool(history_consistent and events>0
        and cycles>=1 and type(release)is int
        and hold.get('validation_source_ns')==release
        and hold.get('validation_generation')==generation
        and isinstance(track_session,str) and track_session
        and hold.get('validation_session')==track_session
        and (highest is None or type(highest)is int and release>highest))
    runtime_source=runtime.get('tracking_source_ns')
    coherent_source=runtime.get('coherent_main_source_ns')
    track_source=tracks.get('source_stamp_ns') if isinstance(tracks,dict) else None
    sensor=values.get('/planning/s4_sensor_state',{})
    sensor_source=sensor.get('source_stamp_ns') if isinstance(sensor,dict) else None
    # Raw perception and derived tracking are independent live subscriptions.
    # Planning admits a ready tracking snapshot only when its original source
    # is not newer than the current raw source and remains inside the existing
    # 0.6 s freshness contract.  Requiring timer-time equality here made a
    # valid permission depend on the 1 Hz diagnostic firing between frames.
    coherent=bool(type(runtime_source)is int
        and type(coherent_source)is int
        and 0<=coherent_source-runtime_source<=600_000_000
        and (never_held or type(release)is int and runtime_source>=release)
        and tracks.get('ready') is True
        and (tracks.get('fixed_sensor_fusion') or {}).get('ready') is True
        and isinstance(track_session,str) and track_session
        and type(track_source)is int and track_source>=runtime_source)
    coherent=bool(coherent and type(sensor_source)is int
        and sensor_source>=coherent_source)
    permitted=bool(hold.get('active') is False
        and hold.get('validation_required') is False
        and hold.get('publication_blocked') is False
        and hold.get('positive_permission') is True
        and coherent and (never_held or released_after_hold))
    if not permitted:return None
    keys=('events','generation','validation_cycles',
          'highest_unready_source_ns','released_source_ns',
          'validation_source_ns','validation_generation',
          'validation_session')
    token={key:hold.get(key) for key in keys}
    token['tracker_session_id']=track_session
    return token


def phase_f_raw_normal_motion_permitted(values,*,phase_f_mixed_traffic,
        permission_stale):
    """Recognize F's longitudinal-only raw NORMAL fallback.

    A tracking rejection closes lateral admission.  While no maneuver is
    active, Planning deliberately keeps the Phase-A raw collision/visibility
    guard authoritative instead of imposing a tracking STOP.  This observer
    exception is limited to that published decision and its bounded speed;
    stale supervision or any active maneuver remains fail-closed.
    """
    if not phase_f_mixed_traffic or permission_stale:
        return False
    runtime=values.get('/planning/phase_d_runtime',{})
    hold=runtime.get('tracking_hold',{}) if isinstance(runtime,dict) else {}
    sensor=values.get('/planning/s4_sensor_state',{})
    debug=values.get('/planning/avoidance_debug',{})
    dynamic=debug.get('dynamic_debug',{}) if isinstance(debug,dict) else {}
    target=values.get('/planning/target_speed')
    cap=debug.get('speed_cap_kmh') if isinstance(debug,dict) else None
    normal=values.get('/planning/normal_speed_debug',{})
    published=(normal.get('published_target_speed_kmh')
        if isinstance(normal,dict) else None)
    finite_target=bool(isinstance(target,(int,float))
        and not isinstance(target,bool) and math.isfinite(target) and target>0.)
    # ``speed_cap_kmh=None`` is the ordinary unobstructed Phase-A result, not
    # an unbounded command.  In that case require the target published by the
    # same normal-speed plan and retain the system's 60 km/h production cap.
    # This observer grants no motion and never waives a tracking STOP; it only
    # avoids misclassifying a longitudinal raw-NORMAL command as unsafe.
    normal_bounded=bool(finite_target
        and isinstance(published,(int,float))
        and not isinstance(published,bool) and math.isfinite(published)
        and abs(target-published)<=1e-3 and target<=60.+1e-3)
    explicit_cap=bool(finite_target
        and isinstance(cap,(int,float)) and not isinstance(cap,bool)
        and math.isfinite(cap) and cap>=0. and target<=cap+1e-3)
    bounded_speed=explicit_cap or normal_bounded
    return bool(values.get('/planning/drive_status')=='ACTIVE'
        and values.get('/planning/map_match_status')=='MATCHED'
        and values.get('/planning/fsm_state')=='NORMAL_DRIVE'
        and sensor.get('ready') is True
        and not sensor.get('reason') and not sensor.get('latched_reason')
        and sensor.get('recovery_pending') is False
        and debug.get('state')=='NORMAL' and debug.get('stage')=='NORMAL'
        and debug.get('blocked') is False
        and debug.get('selected_strategy')=='NORMAL'
        # FOLLOW is the bounded Phase-A current-lane safety result.  Its
        # diagnostic reason can advance from TRACKING_UNAVAILABLE through
        # LATERAL_PERMISSION_PENDING to PASSING_UNPROVEN between the direct
        # tracking and 1 Hz runtime publications; none grants lateral motion.
        and dynamic.get('decision')=='FOLLOW'
        and hold.get('stop_required') is False
        and hold.get('publication_blocked') is False
        and hold.get('positive_permission') is True
        and bounded_speed)


def ready_for_tracking_motion_permission(values,maximum_source_age_s=.3):
    """Require the D tracking STOP gate to have completed a newer validation.

    This is deliberately separate from scene/departure readiness: a disabled
    stack may need one complete, zero-output plan after a tracking HOLD before
    positive motion permission exists.
    """
    return bool(ready_for_departure(values,maximum_source_age_s)
        and tracking_motion_permission_token(values) is not None)


def ready_for_scene_preparation(values,*,prepare_before_spawn,alternate_goal_node):
    """정지 장면 배치만 허용한다. 이후 실제 출발의 READY 요구는 유지한다."""
    if ready_for_departure(values):return True
    return bool(prepare_before_spawn and isinstance(alternate_goal_node,str)
        and alternate_goal_node.strip() and not alternate_goal_node.startswith('--')
        and values.get('/planning/fsm_state')=='WAIT_FOR_GLOBAL_PATH'
        and stopped_source_ready(values))


def verify_planning_identity(expected,actual,values,*,prepare_before_spawn=False,alternate_goal_node=None):
    if isinstance(expected,str) and expected and actual==expected:return True
    if (actual is None and values.get('/planning/fsm_state')=='WAIT_FOR_GLOBAL_PATH'
            and ready_for_scene_preparation(values,prepare_before_spawn=prepare_before_spawn,
                                            alternate_goal_node=alternate_goal_node)):
        return False # 미확인 상태다. 새 경로 준비 뒤 다시 확인하기 전 출발할 수 없다.
    raise RuntimeError('runtime Planning source fingerprint differs from the built trial code; reload the single stopped Planning node')


def await_departure_admission(monitor,timeout_s=5.):
    started=time.monotonic();rows=[];sources=set();since=None
    while time.monotonic()-started<timeout_s:
        monitor.spin(.05)
        if hasattr(monitor,'admit_latest_supervision'):monitor.admit_latest_supervision()
        values=monitor.values;ready=ready_for_departure(values)
        # Between two original frames their age naturally increases. A
        # still-valid source must not erase previously witnessed NEW fresh
        # frames. At departure itself the stricter .3s check is required.
        core_ready=ready_for_departure(values,maximum_source_age_s=.5)
        sensor=values.get('/planning/s4_sensor_state',{})
        rows.append(dict(ros_ns=monitor.get_clock().now().nanoseconds,ready=ready,
            sensor=dict(sensor),fsm=values.get('/planning/fsm_state'),
            drive_status=values.get('/planning/drive_status'),command=values.get('/ctrl_cmd'),
            tracking_ready=values.get('/dynamic_tracking/tracks',{}).get('ready'),
            fusion=values.get('/dynamic_tracking/tracks',{}).get('fixed_sensor_fusion')))
        if not core_ready:since=None;sources.clear();continue
        since=since or time.monotonic()
        if ready:sources.add(sensor.get('source_stamp_ns'))
        if ready and time.monotonic()-since>=.3 and len(sources)>=3:
            return dict(success=True,elapsed_s=time.monotonic()-started,rows=rows,
                physical_motion_disabled=True,source_or_fault_status_unchanged=True)
    raise DepartureAdmissionError(rows)


def await_tracking_motion_permission(monitor,timeout_s=5.,progress=None):
    """Prove release of the outer tracking gate without allowing motion.

    ``phase_d_runtime`` is published at 1 Hz.  A cached positive sample cannot
    authorize departure: two new coherent publications with a progressing
    original source clock must agree while physical motion remains disabled.
    """
    started=time.monotonic();rows=[];stable=None;positive_runtime=[]
    proof_token=None
    initial_runtime_receipt=monitor.received.get(
        '/planning/phase_d_runtime',0.)
    initial_tracking_receipt=monitor.received.get(
        '/dynamic_tracking/tracks',0.)
    last_runtime_receipt=initial_runtime_receipt
    while time.monotonic()-started<timeout_s:
        monitor.spin(.05)
        if progress is not None:progress()
        if hasattr(monitor,'admit_latest_supervision'):
            monitor.admit_latest_supervision()
        values=monitor.values
        runtime=values.get('/planning/phase_d_runtime',{})
        hold=runtime.get('tracking_hold',{}) if isinstance(runtime,dict) else {}
        events=hold.get('events')
        runtime_receipt=monitor.received.get('/planning/phase_d_runtime',0.)
        tracking_receipt=monitor.received.get('/dynamic_tracking/tracks',0.)
        now=time.monotonic()
        new_runtime=bool(runtime_receipt>initial_runtime_receipt
            and runtime_receipt!=last_runtime_receipt)
        tracking_fresh=bool(tracking_receipt>initial_tracking_receipt
            and 0.<=now-tracking_receipt<=.3)
        command=values.get('/ctrl_cmd',{})
        physical_zero=bool(
            values.get('/planning/drive_status')=='DISABLED'
            and values.get('/planning/target_speed')==0.
            and values.get('/ego_vehicle_status',{}).get(
                'speed_kmh',float('inf'))<=.15
            and command.get('accel')==0.
            and command.get('brake',0.)>=.6)
        ready=bool(physical_zero and tracking_fresh and
            ready_for_tracking_motion_permission(values))
        token=tracking_motion_permission_token(values)
        row=dict(
            ros_ns=monitor.get_clock().now().nanoseconds,
            ready=ready,physical_zero=physical_zero,
            tracking_hold=dict(hold),
            sensor=dict(values.get('/planning/s4_sensor_state',{})),
            target_speed=values.get('/planning/target_speed'),
            command=dict(command),
            ego_status=dict(values.get('/ego_vehicle_status',{})),
            drive_status=values.get('/planning/drive_status'),
            runtime_receipt_s=runtime_receipt,
            tracking_receipt_s=tracking_receipt,
            tracking_fresh=tracking_fresh,new_runtime=new_runtime,
            runtime_tracking_source_ns=runtime.get('tracking_source_ns'),
            runtime_coherent_source_ns=runtime.get(
                'coherent_main_source_ns'),
            direct_tracking_source_ns=(values.get(
                '/dynamic_tracking/tracks',{}) or {}).get('source_stamp_ns'))
        rows.append(row)
        if not physical_zero:
            raise MotionPermissionAdmissionError(rows)
        if new_runtime:
            if ready:
                last_runtime_receipt=runtime_receipt
                source=runtime.get('tracking_source_ns')
                if proof_token is None:proof_token=token
                elif token!=proof_token:
                    raise MotionPermissionAdmissionError(rows)
                positive_runtime.append(dict(
                    receipt_s=runtime_receipt,source_ns=source,token=token))
            elif proof_token is not None:
                # The 1 Hz runtime callback can reach this observer just
                # before the sensor-state callback for the same coherent raw
                # source.  Keep this runtime publication pending for one of
                # the normal 50 ms DDS admissions; never synthesize a source,
                # renew a clock, or grant permission from the partial view.
                sensor=values.get('/planning/s4_sensor_state',{})
                runtime_source=runtime.get('tracking_source_ns')
                coherent_source=runtime.get('coherent_main_source_ns')
                direct_source=(values.get('/dynamic_tracking/tracks',{}) or
                    {}).get('source_stamp_ns')
                sensor_source=sensor.get('source_stamp_ns')
                observer_order_pending=bool(
                    hold.get('active') is False
                    and hold.get('validation_required') is False
                    and hold.get('publication_blocked') is False
                    and hold.get('positive_permission') is True
                    and sensor.get('ready') is True
                    and not sensor.get('reason')
                    and not sensor.get('latched_reason')
                    and sensor.get('recovery_pending') is False
                    and isinstance(sensor.get('matched_source_age_sec'),
                        (int,float))
                    and -.05<=sensor['matched_source_age_sec']<=.3
                    and type(runtime_source)is int
                    and type(coherent_source)is int
                    and type(direct_source)is int
                    and type(sensor_source)is int
                    and 0<=coherent_source-runtime_source<=600_000_000
                    and direct_source>=runtime_source
                    and 0<coherent_source-sensor_source<=600_000_000)
                if not observer_order_pending:
                    raise MotionPermissionAdmissionError(rows)
            else:
                last_runtime_receipt=runtime_receipt
                positive_runtime.clear()
        two_runtime_frames=bool(len(positive_runtime)>=2
            and positive_runtime[-1]['receipt_s']
                -positive_runtime[-2]['receipt_s']>=.7
            and positive_runtime[-1]['source_ns']
                >positive_runtime[-2]['source_ns'])
        stable=(stable or now) if ready and two_runtime_frames else None
        if stable is not None and now-stable>=.2:
            return dict(success=True,elapsed_s=time.monotonic()-started,
                rows=rows,tracking_events=events,
                released_source_ns=hold.get('released_source_ns'),
                highest_unready_source_ns=hold.get(
                    'highest_unready_source_ns'),
                permission_token=token,
                fresh_runtime_publications=positive_runtime[-2:],
                fresh_tracking_health=True,
                positive_motion_before_permission=False)
    raise MotionPermissionAdmissionError(rows)

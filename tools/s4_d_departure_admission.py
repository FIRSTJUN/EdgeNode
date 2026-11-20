"""D observer admission after disruptive setup; never clears a safety fault."""
import time


class DepartureAdmissionError(RuntimeError):
    def __init__(self,rows):
        super().__init__('D stationary post-setup recovery admission failed; vehicle remains disabled')
        self.rows=rows


def ready_for_departure(values,maximum_source_age_s=.3):
    sensor=values.get('/planning/s4_sensor_state',{})
    tracks=values.get('/dynamic_tracking/tracks',{})
    age=sensor.get('matched_source_age_sec')
    command=values.get('/ctrl_cmd',{})
    return bool(values.get('/planning/fsm_state')=='READY'
        and values.get('/planning/drive_status')=='DISABLED'
        and values.get('/planning/map_match_status')=='MATCHED'
        and values.get('/ego_vehicle_status',{}).get('speed_kmh',float('inf'))<.15
        and command.get('accel')==0. and command.get('brake',0.)>=.6
        and sensor.get('ready') and not sensor.get('recovery_pending') and not sensor.get('latched_reason')
        and isinstance(age,(float,int)) and -.05<=age<=maximum_source_age_s
        and values.get('/planning/local_path',{}).get('points',0)>=2
        and tracks.get('ready') and tracks.get('fixed_sensor_fusion',{}).get('ready'))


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

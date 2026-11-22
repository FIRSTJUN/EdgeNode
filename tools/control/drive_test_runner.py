"""Bounded MORAI test supervisor. Only Planning parameter services can enable motion.

The supervisor has no ROS dependencies; its state transitions are tested with fakes.
The adapter uses the diagnostics subscriber/executor and never publishes CtrlCmd.
"""
import math
import struct
import time


def number(value):
    return isinstance(value, (float, int)) and not isinstance(value, bool) and math.isfinite(value)


def target_within_cap(target, cap):
    """Compare Float32 target against that same wire representation of the cap.

    0.8 encodes as 0.800000011920929; this is not physical overspeed tolerance.
    Measured GPS/Ego speed abort thresholds remain unchanged.
    """
    if not number(target) or not number(cap) or not 0 < cap <= 1.0:
        return False
    encoded_cap = struct.unpack('!f', struct.pack('!f', cap))[0]
    return 0 <= target <= max(cap, encoded_cap)


def planning_gate_evidence(snapshot):
    row, info = snapshot['row'], snapshot['info']
    evidence = {key: row.get(key) for key in (
        'drive_status', 'fsm_state', 'target_speed_kmh', 'drive_status_age_s', 'fsm_age_s', 'target_age_s')}
    evidence.update({key: info.get(key) for key in (
        'drive_status_received_t', 'fsm_received_t', 'target_received_t',
        'drive_status_after_enable', 'fsm_after_enable', 'target_after_enable')})
    return evidence


def planning_activation_confirmed(snapshot, cap):
    row, info = snapshot['row'], snapshot['info']
    for flag, age in (('drive_status_after_enable', 'drive_status_age_s'),
                      ('fsm_after_enable', 'fsm_age_s'), ('target_after_enable', 'target_age_s')):
        if not info.get(flag) or not number(row.get(age)) or not 0 <= row[age] < 0.6:
            return False
    return (info.get('enable_drive') is True and row.get('drive_status') == 'ACTIVE'
        and row.get('fsm_state') in ('NORMAL_DRIVE', 'OBSTACLE_AVOID')
        and target_within_cap(row.get('target_speed_kmh'), cap) and row['target_speed_kmh'] > 0)


def planning_activation_rejected(snapshot):
    """Fresh explicit rejection is different from a queued pre-enable READY."""
    row, info = snapshot['row'], snapshot['info']
    drive_fresh = (info.get('drive_status_after_enable') and number(row.get('drive_status_age_s'))
                   and 0 <= row['drive_status_age_s'] < 0.6)
    fsm_fresh = (info.get('fsm_after_enable') and number(row.get('fsm_age_s'))
                 and 0 <= row['fsm_age_s'] < 0.6)
    return ((drive_fresh and row.get('drive_status') in ('NOT_READY', 'INVALID_CONFIG', 'EXPIRED'))
        or (fsm_fresh and row.get('fsm_state') in ('EMERGENCY_STOP', 'ERROR', 'SAFETY_STOP',
            'TRAFFIC_STOP', 'GOAL_REACHED', 'WAIT_FOR_LOCALIZATION', 'WAIT_FOR_MAP_MATCH',
            'WAIT_FOR_GLOBAL_PATH', 'WAIT_FOR_LOCAL_PATH')))


def safety_reasons(snapshot, cap, active=False, measured_speed_limit=None):
    row, info = snapshot['row'], snapshot['info']
    measured_speed_limit = cap if measured_speed_limit is None else measured_speed_limit
    reasons = list(info.get('graph_errors', [])) + list(info.get('sensor_errors', []))
    path_age = row.get('driving_path_safety_age_s')
    if not (row.get('driving_path_status') == 'PATH_CLEAR'
            and row.get('driving_path_clearance_qualified') is True
            and row.get('driving_path_source_current') is True
            and number(path_age) and 0 <= path_age <= .5):
        reasons.append('current_operational_path_not_qualified_clear')
    if not number(cap) or not number(measured_speed_limit) or not 0 < cap <= measured_speed_limit <= 1.0:
        return sorted(set(reasons + ['invalid_target_or_measured_speed_limit']))
    if row.get('localization_status') != 'EKF_READY' or not number(info.get('status_age')) or info['status_age'] >= 1.5:
        reasons.append('localization_not_ready_or_stale')
    if row.get('planning_state') != 'GLOBAL_PATH_READY':
        reasons.append('global_path_not_ready')
    if not number(row.get('map_match_distance_m')) or not 0 <= row['map_match_distance_m'] <= info.get('map_distance_limit', 4.0):
        reasons.append('map_match_distance_invalid_or_excessive')
    if row.get('map_match_status') != 'MATCHED' or not number(row.get('match_age_s')) or row['match_age_s'] >= 0.6:
        reasons.append('map_match_not_fresh_matched')
    for key in ('odom_age_s', 'gps_age_s', 'imu_age_s', 'gps_speed_age_s', 'local_path_age_s', 'target_age_s', 'cmd_age_s'):
        if not number(row.get(key)) or not 0 <= row[key] < 0.6:
            reasons.append(key + '_missing_or_stale')
    if not row.get('frames_match') or row.get('odom_frame') != 'map':
        reasons.append('frame_mismatch')
    distance = row.get('path_distance_m')
    if not number(distance) or not 0 <= distance <= 2.0:
        reasons.append('local_path_error_exceeds_2m_or_unknown')
    heading = row.get('heading_error_deg')
    max_heading = info.get('max_heading', 80.0)
    if not number(max_heading) or not 0 < max_heading <= 80:
        reasons.append('invalid_heading_limit')
    elif not number(heading) or abs(heading) > max_heading:
        reasons.append('path_heading_mismatch')
    if not row.get('sensors_fresh_for_trial'):
        reasons.append('sensors_not_fresh')
    speed = row.get('gps_speed_kmh')
    if not number(speed) or speed < 0:
        reasons.append('gps_speed_invalid')
    elif speed > (measured_speed_limit if active else 0.1):
        reasons.append('gps_speed_excessive')
    if info.get('gps_samples', 0) < 3:
        reasons.append('insufficient_gps_speed_updates')
    if info.get('speed_source') != 'gps':
        reasons.append('gps_feedback_not_selected')
    target = row.get('target_speed_kmh')
    if ((active and not target_within_cap(target, cap))
            or (not active and (not number(target) or not 0 <= target <= 0.05))):
        reasons.append('target_speed_out_of_bounds')
    ego = row.get('ego_speed_kmh')
    if info.get('ego_publisher_count', 0):
        age = row.get('ego_age_s')
        if age is None or ego is None:
            reasons.append('ego_speed_missing')
        elif not number(age) or not 0 <= age < 0.6:
            reasons.append('ego_speed_stale')
        elif not number(ego) or ego < 0:
            reasons.append('ego_speed_invalid')
        elif ego > (measured_speed_limit if active else 0.1):
            reasons.append('ego_speed_excessive')
    if not active and not info.get('enable_false_confirmed'):
        reasons.append('drive_not_disabled')
    if active:
        if not number(info.get('verified_cap')) or not 0 < info['verified_cap'] <= cap:
            reasons.append('verified_speed_cap_lost')
        if info.get('enable_drive') is not True:
            reasons.append('drive_enable_not_observed')
        if (row.get('drive_status') != 'ACTIVE'
                or row.get('fsm_state') not in ('NORMAL_DRIVE', 'OBSTACLE_AVOID')):
            reasons.append('planning_drive_gate_closed')
        for age in ('drive_status_age_s', 'fsm_age_s'):
            if not number(row.get(age)) or not 0 <= row[age] < 0.6:
                reasons.append('planning_drive_gate_stale')
    if row.get('inferred_stop_reasons'):
        reasons.extend(row['inferred_stop_reasons'].split('|'))
    return sorted(set(reasons))


def stopped(snapshot, since):
    row, info = snapshot['row'], snapshot['info']
    if (not info.get('enable_false_confirmed') or not info.get('arm_request_resolved', True)
            or info.get('disable_verified_t', since) < since):
        return False
    if not number(row.get('cmd_age_s')) or not 0 <= row['cmd_age_s'] < 0.2 or info.get('cmd_received_t', -1) < since:
        return False
    if not number(row.get('target_age_s')) or row['target_age_s'] >= 0.6 or row.get('target_speed_kmh') != 0.0:
        return False
    if row.get('accel') != 0.0 or not number(row.get('brake')) or row['brake'] < 0.6 or row.get('front_steer') != 0.0:
        return False
    if not number(row.get('gps_speed_age_s')) or row['gps_speed_age_s'] >= 0.6 or not number(row.get('gps_speed_kmh')) or not 0 <= row['gps_speed_kmh'] <= 0.1 or info.get('gps_received_t', -1) < since:
        return False
    if info.get('ego_publisher_count', 0):
        if not number(row.get('ego_age_s')) or row['ego_age_s'] >= 0.6 or not number(row.get('ego_speed_kmh')) or not 0 <= row['ego_speed_kmh'] <= 0.1:
            return False
    return True


class TestSupervisor:
    """Nonblocking state machine; deadlines use monotonic time, never ROS time."""
    __test__ = False

    def __init__(self, adapter, cap=1.0, duration=10.0, operator_ready=False,
                 morai_confirmed=False, check_only=False, measured_speed_limit=None):
        if not number(cap) or not 0 < cap <= 1 or not number(duration) or not 0 < duration <= 10:
            raise ValueError('Test limits: 0 < speed <= 1 km/h, 0 < duration <= 10 s')
        measured_speed_limit = cap if measured_speed_limit is None else measured_speed_limit
        if not number(measured_speed_limit) or not cap <= measured_speed_limit <= 1.0:
            raise ValueError('Target cap <= measured-speed abort limit <= 1 km/h required')
        self.measured_speed_limit = measured_speed_limit
        self.adapter, self.cap, self.duration = adapter, cap, duration
        self.operator_ready, self.morai_confirmed, self.check_only = operator_ready, morai_confirmed, check_only
        self.phase, self.done = 'PREPARING', False
        self.reasons, self.events = [], []
        self.enable_attempted, self.stop_confirmed, self.start_t = False, False, None
        self.phase_t, self.good_since, self.stop_since = 0.0, None, None
        self.last_disable_t, self.stop_request_t = None, None

    def event(self, now, phase, **details):
        self.phase, self.phase_t = phase, now
        self.events.append({'t_s': now, 'phase': phase, **details})
        print('run-test:', phase, details, flush=True)

    def abort(self, now, reason, snapshot=None):
        self.reasons.append(reason)
        if not self.enable_attempted:
            self.event(now, 'BLOCKED', reason=reason)
            self.done = True
            return
        detail = {}
        if snapshot is not None:
            row = snapshot['row']
            detail['speed_guard'] = {key: row.get(key) for key in (
                'ego_speed_kmh', 'ego_age_s', 'gps_speed_kmh', 'gps_speed_age_s', 'target_speed_kmh')}
            detail['speed_guard'].update(target_speed_cap_kmh=self.cap,
                measured_speed_abort_limit_kmh=self.measured_speed_limit)
            detail['planning_gate'] = planning_gate_evidence(snapshot)
        self.event(now, 'STOPPING', reason=reason, **detail)
        self.stop_request_t = now
        self.last_disable_t = now
        self.adapter.request_enable(False)

    def tick(self, now, snapshot):
        if self.done:
            return
        if (self.phase in ('ENABLING', 'DRIVING') and self.start_t is not None
                and now-self.start_t >= self.duration):
            self.abort(now, 'duration_elapsed')
            return
        if self.phase == 'PREPARING':
            reasons = safety_reasons(snapshot, self.cap, measured_speed_limit=self.measured_speed_limit)
            self.reasons = reasons
            self.good_since = now if not reasons and self.good_since is None else self.good_since
            if reasons:
                self.good_since = None
            if not reasons and self.good_since is not None and now-self.good_since >= 1.0:
                if self.check_only:
                    self.event(now, 'CHECK_ONLY_READY'); self.done = True; return
                if not self.operator_ready or not self.morai_confirmed:
                    self.abort(now, 'operator_pause_or_morai_simulator_not_confirmed'); return
                self.adapter.request_limits(self.cap, self.duration)
                self.event(now, 'SETTING_LIMITS')
            elif now >= 5.0:
                self.abort(now, 'preflight_failed: ' + ','.join(reasons))
        elif self.phase == 'SETTING_LIMITS':
            reasons = safety_reasons(snapshot, self.cap, measured_speed_limit=self.measured_speed_limit)
            if reasons:
                self.abort(now, 'conditions_changed_before_enable: ' + ','.join(reasons)); return
            result = self.adapter.limits_result()
            if result is False or now-self.phase_t > 2:
                self.abort(now, 'speed_or_lease_limit_set_or_readback_failed'); return
            if result is True:
                self.enable_attempted = True  # even failed/uncertain enable calls require cleanup
                self.start_t = now
                self.adapter.request_enable(True)
                self.event(now, 'ENABLING', verified_target_cap_kmh=self.cap,
                    verified_lease_s=self.duration, measured_speed_abort_limit_kmh=self.measured_speed_limit)
        elif self.phase == 'ENABLING':
            # Parameter acceptance does not mean the 20 Hz planning timer has
            # evaluated it. All non-transition safety checks remain live.
            reasons = safety_reasons(snapshot, self.cap, active=True, measured_speed_limit=self.measured_speed_limit)
            reasons = [r for r in reasons if r not in ('drive_enable_not_observed',
                'planning_drive_gate_closed', 'planning_drive_gate_stale')]
            result = self.adapter.enable_result(True)
            if reasons or result is False:
                self.abort(now, 'enable_failed_or_unsafe: ' + ','.join(reasons), snapshot); return
            if planning_activation_rejected(snapshot):
                self.abort(now, 'planning_activation_rejected', snapshot); return
            if now-self.phase_t > 1.0:
                self.abort(now, 'planning_activation_timeout' if result is True else 'enable_ack_timeout', snapshot); return
            if result is True and planning_activation_confirmed(snapshot, self.cap):
                self.event(now, 'DRIVING', planning_gate=planning_gate_evidence(snapshot))
        elif self.phase == 'DRIVING':
            reasons = safety_reasons(snapshot, self.cap, active=True, measured_speed_limit=self.measured_speed_limit)
            if reasons:
                self.abort(now, 'safety_abort: ' + ','.join(reasons), snapshot); return
            if now-self.start_t >= self.duration:
                self.abort(now, 'duration_elapsed')
        elif self.phase == 'STOPPING':
            # Continue trying false on failure; never restore the old high cap/lease.
            self.adapter.enable_result(False)
            if stopped(snapshot, self.stop_request_t):
                self.stop_since = now if self.stop_since is None else self.stop_since
                if now-self.stop_since >= 1.0:
                    self.stop_confirmed = True; self.done = True
                    self.event(now, 'STOPPED'); return
            else:
                self.stop_since = None
            if now-self.last_disable_t >= 1.0:
                self.adapter.request_enable(False); self.last_disable_t = now
            if now-self.phase_t >= 6.0:
                self.done = True
                self.event(now, 'STOP_UNCONFIRMED')
                print('WARNING: Stop not confirmed. MORAI 시뮬레이션을 즉시 수동 일시정지하십시오.', flush=True)

    def result(self):
        return {'phase': self.phase, 'reasons': self.reasons, 'events': self.events,
                'enable_attempted': self.enable_attempted, 'stop_confirmed': self.stop_confirmed,
                'requested_max_speed_kmh': self.cap,
                'measured_speed_abort_limit_kmh': self.measured_speed_limit, 'requested_drive_duration_s': self.duration,
                'check_only': self.check_only,
                'operator_pause_ready_attested': self.operator_ready,
                'morai_simulator_attested': self.morai_confirmed}


class ParameterServices:
    """Humble-compatible async access to the standard parameter services."""
    def __init__(self, node, target):
        from rcl_interfaces.srv import GetParameters, SetParametersAtomically
        self.GetParameters, self.SetParametersAtomically = GetParameters, SetParametersAtomically
        self.get_client = node.create_client(GetParameters, target+'/get_parameters')
        self.set_client = node.create_client(SetParametersAtomically, target+'/set_parameters_atomically')

    def get_parameters(self, names):
        return self.get_client.call_async(self.GetParameters.Request(names=names))

    def set_parameters_atomically(self, parameters):
        return self.set_client.call_async(self.SetParametersAtomically.Request(
            parameters=[p.to_parameter_msg() for p in parameters]))

    def wait_for_service(self, timeout_sec):
        return self.get_client.wait_for_service(timeout_sec=timeout_sec) and self.set_client.wait_for_service(timeout_sec=timeout_sec)


class RosTestRunner:
    """Bind to the recorder's sole subscriber node; parameter changes are explicit."""
    def __init__(self, args):
        self.args = args
        self.node = self.supervisor = None
        self.parameter_error = None
        self.source_progress = {}
        self.advances = {}
        self.started = False
        self.latest_snapshot = None
        self.initial_errors = {}

    def bind(self, node, parameters, latest, counts, start):
        self.node, self.parameters, self.latest, self.counts, self.start = node, parameters, latest, counts, start
        self.client = ParameterServices(node, '/planning_node')
        self.limits_set = self.limits_read = self.enable_set = self.enable_read = None
        self.verified_cap = None
        self.arm_future = None
        self.disable_verified_t = -math.inf
        self.monitor_query = None
        self.last_monitor_request = self.last_monitor_verified = -math.inf
        self.supervisor = TestSupervisor(self, self.args.max_speed_kmh, self.args.drive_duration,
            self.args.operator_pause_ready, self.args.confirm_morai_simulator, self.args.check_only,
            measured_speed_limit=getattr(self.args, 'measured_speed_limit_kmh', None))
        self.started = True

    def observe(self, topic, value, t):
        if topic not in ('/gps', '/Imu', '/localization/odometry'):
            return
        header = value.get('header', {}).get('stamp', {})
        stamp = header.get('sec', 0)*1_000_000_000 + header.get('nanosec', 0)
        previous = self.source_progress.get(topic)
        if stamp > 0 and (previous is None or stamp > previous[0]):
            self.source_progress[topic] = (stamp, t)
            self.advances[topic] = self.advances.get(topic, 0)+1

    def poll_parameters(self, now):
        try:
            if self.monitor_query is not None and self.monitor_query.done():
                values = self.monitor_query.result().values
                if [v.type for v in values] != [1, 3, 3]:
                    raise ValueError('Unexpected Planning parameter types')
                self.parameters['/planning_node'].update(enable_drive=values[0].bool_value,
                    max_drive_speed_kmh=values[1].double_value, drive_duration_sec=values[2].double_value)
                self.last_monitor_verified = now
                self.monitor_query = None
            if self.monitor_query is None and now-self.last_monitor_request >= 0.2:
                self.monitor_query = self.client.get_parameters(
                    ['enable_drive', 'max_drive_speed_kmh', 'drive_duration_sec'])
                self.last_monitor_request = now
        except Exception as exc:
            self.parameter_error = str(exc)

    def snapshot(self, row, now):
        self.poll_parameters(now)
        from drive_diagnostics import finite, yaw_of
        from collections import Counter
        names = Counter((namespace.rstrip('/')+'/'+name) for name, namespace in self.node.get_node_names_and_namespaces())
        graph_errors = ['duplicate_node:'+n for n, count in names.items() if count > 1]
        graph_errors.extend('parameter_snapshot_incomplete:'+name for name in self.initial_errors)
        for name in ('/localization_node', '/planning_node', '/control_node'):
            if names[name] != 1:
                graph_errors.append('required_node_missing_or_duplicate:'+name)
        for topic in ('/gps', '/Imu', '/localization/odometry', '/localization/gps_speed',
                      '/planning/global_path', '/planning/local_path', '/planning/target_speed', '/ctrl_cmd'):
            if self.node.count_publishers(topic) != 1:
                graph_errors.append('publisher_not_unique:'+topic)
        sensor_errors = []
        for topic in ('/gps', '/Imu', '/localization/odometry'):
            advance = self.source_progress.get(topic)
            if advance is None or now-advance[1] >= 0.6 or self.advances.get(topic, 0) < 2:
                sensor_errors.append('source_stamp_not_advancing:'+topic)
        gps = self.latest.get('/gps', (None, {}))[1]
        if not (finite(gps.get('latitude')) and -90 <= gps['latitude'] <= 90
                and finite(gps.get('longitude')) and -180 <= gps['longitude'] <= 180):
            sensor_errors.append('invalid_gps')
        imu = self.latest.get('/Imu', (None, {}))[1]
        if (yaw_of(imu.get('orientation', {})) is None
                or not finite(imu.get('angular_velocity', {}).get('z'))
                or imu.get('orientation_covariance', [-1])[0] == -1
                or imu.get('angular_velocity_covariance', [-1])[0] == -1):
            sensor_errors.append('invalid_imu')
        planning = self.parameters.get('/planning_node', {})
        localization = self.parameters.get('/localization_node', {})
        control = self.parameters.get('/control_node', {})
        if now-self.last_monitor_verified >= 0.6:
            graph_errors.append('planning_parameter_readback_stale')
        if planning.get('use_sim_time') is not False:
            graph_errors.append('planning_lease_requires_wall_clock')
        for key in ('command_timeout_sec', 'localization_timeout_sec', 'local_path_timeout_sec', 'gps_speed_timeout_sec'):
            value = control.get(key)
            if not number(value) or not 0 < value <= 0.6:
                graph_errors.append('watchdog_missing_or_relaxed:'+key)
        sensor_timeout = localization.get('sensor_timeout_sec')
        if not number(sensor_timeout) or not 0 < sensor_timeout <= 0.6:
            graph_errors.append('localization_watchdog_missing_or_relaxed')
        path_limit = control.get('max_path_error_m')
        if not number(path_limit) or not 0 < path_limit <= 2.0:
            graph_errors.append('control_path_guard_missing_or_relaxed')
        ros_now = self.node.get_clock().now().nanoseconds
        for topic in ('/gps', '/Imu', '/localization/odometry', '/planning/local_path'):
            header = self.latest.get(topic, (None, {}))[1].get('header', {}).get('stamp', {})
            stamp = header.get('sec', 0)*1_000_000_000+header.get('nanosec', 0)
            age = (ros_now-stamp)/1e9
            if stamp <= 0 or not -0.1 <= age < 0.6:
                sensor_errors.append('source_header_stale_or_clock_mismatch:'+topic)
        if self.verified_cap is not None and (planning.get('drive_duration_sec') != self.args.drive_duration):
            graph_errors.append('verified_lease_changed')
        if self.parameter_error:
            graph_errors.append('parameter_service_error:'+self.parameter_error)
        info = {'graph_errors': graph_errors, 'sensor_errors': sensor_errors,
                'status_age': now-self.latest['/localization/status'][0] if '/localization/status' in self.latest else None,
                'map_distance_limit': planning.get('map_match_max_distance_m', 4.0),
                'max_heading': control.get('max_path_heading_error_deg', 80.0),
                'gps_samples': self.counts['/localization/gps_speed'],
                'speed_source': control.get('speed_source'),
                'enable_false_confirmed': planning.get('enable_drive') is False,
                'arm_request_resolved': self.arm_future is None or self.arm_future.done(),
                'disable_verified_t': self.disable_verified_t,
                'enable_drive': planning.get('enable_drive'),
                'verified_cap': min(self.verified_cap, planning['max_drive_speed_kmh']) if self.verified_cap is not None and finite(planning.get('max_drive_speed_kmh')) else None,
                'drive_status_received_t': self.latest.get('/planning/drive_status', (-1, {}))[0],
                'fsm_received_t': self.latest.get('/planning/fsm_state', (-1, {}))[0],
                'target_received_t': self.latest.get('/planning/target_speed', (-1, {}))[0],
                'ego_publisher_count': self.node.count_publishers('/ego_vehicle_status'),
                'cmd_received_t': self.latest.get('/ctrl_cmd', (-1, {}))[0],
                'gps_received_t': self.latest.get('/localization/gps_speed', (-1, {}))[0]}
        for flag, topic in (('drive_status_after_enable', '/planning/drive_status'),
                            ('fsm_after_enable', '/planning/fsm_state'),
                            ('target_after_enable', '/planning/target_speed')):
            info[flag] = (self.supervisor.start_t is not None and topic in self.latest
                          and self.latest[topic][0] >= self.supervisor.start_t)
        # A changed cap above the verified value must not pass on cached verification.
        if self.verified_cap is not None and planning.get('max_drive_speed_kmh') != self.verified_cap:
            info['verified_cap'] = None
        return {'row': row, 'info': info}

    def request_limits(self, cap, duration):
        from rclpy.parameter import Parameter
        try:
            self.limits_set = self.client.set_parameters_atomically([
                Parameter('enable_drive', value=False),
                Parameter('max_drive_speed_kmh', value=float(cap)),
                Parameter('drive_duration_sec', value=float(duration))])
        except Exception as exc:
            self.parameter_error = str(exc)

    def limits_result(self):
        try:
            if self.parameter_error:
                return False
            if self.limits_set is None or not self.limits_set.done():
                return None
            if not self.limits_set.result().result.successful:
                return False
            if self.limits_read is None:
                self.limits_read = self.client.get_parameters(['max_drive_speed_kmh', 'drive_duration_sec', 'enable_drive'])
                return None
            if not self.limits_read.done():
                return None
            values = self.limits_read.result().values
            ok = (values[0].type == 3 and values[0].double_value == self.args.max_speed_kmh
                  and values[1].type == 3 and values[1].double_value == self.args.drive_duration
                  and values[2].type == 1 and values[2].bool_value is False)
            if ok:
                self.verified_cap = values[0].double_value
                self.parameters['/planning_node'].update(max_drive_speed_kmh=self.verified_cap,
                    drive_duration_sec=values[1].double_value, enable_drive=False)
            return ok
        except Exception as exc:
            self.parameter_error = str(exc); return False

    def request_enable(self, enabled):
        from rclpy.parameter import Parameter
        try:
            self.enable_read = None
            self.enable_set = self.client.set_parameters_atomically([Parameter('enable_drive', value=enabled)])
            if enabled:
                self.arm_future = self.enable_set
        except Exception as exc:
            self.enable_set = None; self.parameter_error = str(exc)

    def enable_result(self, expected):
        try:
            if self.enable_set is None or not self.enable_set.done():
                return None
            if not self.enable_set.result().result.successful:
                return False
            if self.enable_read is None:
                self.enable_read = self.client.get_parameters(['enable_drive'])
                return None
            if not self.enable_read.done():
                return None
            value = self.enable_read.result().values[0]
            if value.type != 1:
                return False
            self.parameters['/planning_node']['enable_drive'] = value.bool_value
            if expected is False and value.bool_value is False:
                self.disable_verified_t = time.monotonic()-self.start
            return value.bool_value is expected
        except Exception as exc:
            self.parameter_error = str(exc); return False

    def tick(self, row, now):
        self.latest_snapshot = self.snapshot(row, now)
        self.supervisor.tick(now, self.latest_snapshot)
        return self.supervisor.done

    def finish(self, spin, make_row, exception=None):
        if not self.started:
            return {}
        now = time.monotonic()-self.start
        if exception:
            self.supervisor.abort(now, 'recording_exception:'+str(exception))
        if self.supervisor.enable_attempted:
            # Reissue false on all exits, including Ctrl-C and an uncertain enable ack.
            self.supervisor.done = False
            self.supervisor.event(now, 'STOPPING', reason='final_cleanup')
            self.supervisor.stop_request_t = now
            self.supervisor.last_disable_t = now
            self.request_enable(False)
            deadline = time.monotonic()+6.5
            while not self.supervisor.done and time.monotonic() < deadline:
                try:
                    spin()
                    self.tick(make_row(), time.monotonic()-self.start)
                except BaseException as exc:
                    # Do not let logging/disk failure prevent repeated disable attempts.
                    self.parameter_error = str(exc)
                    if time.monotonic()-self.start-self.supervisor.last_disable_t >= 1:
                        self.request_enable(False)
                        self.supervisor.last_disable_t = time.monotonic()-self.start
            if not self.supervisor.stop_confirmed:
                self.supervisor.event(time.monotonic()-self.start, 'STOP_UNCONFIRMED')
                print('WARNING: MORAI 정지 미확인 — 시뮬레이션을 즉시 수동 일시정지하십시오.', flush=True)
        return self.supervisor.result()

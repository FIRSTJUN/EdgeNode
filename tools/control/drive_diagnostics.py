#!/usr/bin/env python3
"""ROS diagnostics and bounded MORAI test runner. Never publishes vehicle commands."""
import argparse
from collections import Counter, deque
import csv
import copy
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import subprocess
import time

SCALARS = {
    '/localization/gps_speed': 'gps_speed_mps', '/planning/state': 'planning_state',
    '/planning/map_match_status': 'map_match_status',
    '/planning/map_match_distance': 'map_match_distance_m',
    '/planning/map_match_heading_diff': 'map_match_heading_diff_deg',
    '/planning/target_speed': 'target_speed_kmh', '/control/path_error': 'control_path_error_m',
    '/control/pure_pursuit_steering': 'pp_steering_normalized',
    '/control/lookahead_distance': 'lookahead_m',
    '/localization/status': 'localization_status', '/planning/drive_status': 'drive_status',
    '/planning/fsm_state': 'fsm_state',
    '/planning/current_link': 'current_link',
    '/planning/local_path_index': 'local_path_index',
    '/planning/local_path_progress_m': 'local_path_progress_m',
    '/planning/corner_speed_profile': 'corner_profile_json',
    '/control/tracking_diagnostics': 'tracking_diagnostics_json',
    '/planning/last_safety_stop': 'last_safety_stop_json',
    '/planning/driving_path_safety': 'driving_path_safety_json',
    '/planning/recommended_speed': 'recommended_speed_kmh',
    '/planning/speed_curvature': 'planning_curvature_per_m',
    '/planning/speed_max_curvature': 'planning_max_curvature_per_m',
    '/control/target_left': 'target_left_m', '/control/target_forward': 'target_forward_m',
}
AGES = {'/localization/gps_odometry': 'gps_odom_age_s',
        '/planning/driving_path_safety': 'driving_path_safety_age_s',
        '/planning/corner_speed_profile': 'corner_profile_age_s',
        '/planning/recommended_speed': 'recommended_speed_age_s',
        '/localization/odometry': 'odom_age_s', '/localization/gps_speed': 'gps_speed_age_s',
        '/planning/local_path': 'local_path_age_s', '/Imu': 'imu_age_s', '/gps': 'gps_age_s',
        '/ctrl_cmd': 'cmd_age_s', '/planning/target_speed': 'target_age_s',
        '/planning/map_match_status': 'match_age_s', '/ego_vehicle_status': 'ego_age_s',
        '/planning/drive_status': 'drive_status_age_s', '/planning/fsm_state': 'fsm_age_s'}


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def clean(value):
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    if isinstance(value, dict):
        return {k: clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    return value


def yaw_of(q):
    values = [q.get(k) for k in ('x', 'y', 'z', 'w')]
    if not all(finite(v) for v in values):
        return None
    norm = math.hypot(*values)
    if norm < 1e-12:
        return None
    x, y, z, w = [v / norm for v in values]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y*y + z*z))


def wrapped(value):
    return math.atan2(math.sin(value), math.cos(value))


def projection(points, x, y):
    best = None
    for i, (a, b) in enumerate(zip(points, points[1:])):
        if not all(finite(v) for v in (*a[:2], *b[:2], x, y)):
            continue
        dx, dy = b[0] - a[0], b[1] - a[1]
        length2 = dx*dx + dy*dy
        if length2 <= 1e-18:
            continue
        fraction = max(0.0, min(1.0, ((x-a[0])*dx + (y-a[1])*dy) / length2))
        distance = math.hypot(x-a[0]-fraction*dx, y-a[1]-fraction*dy)
        if best is None or distance < best[0]:
            best = (distance, math.atan2(dy, dx), i)
    return best


def aligned_row(latest, t, parameters, previous=None, motion_reference=None, *, ros_now_s=None):
    """Causal latest-value join; ages remain explicit, no future interpolation."""
    row = {'t_s': round(t, 6)}
    for topic, key in AGES.items():
        row[key] = t - latest[topic][0] if topic in latest else None
    for topic, key in SCALARS.items():
        row[key] = latest.get(topic, (None, {}))[1].get('data')
    try:
        safety = json.loads(row.get('driving_path_safety_json') or '{}')
        if not isinstance(safety, dict):
            raise ValueError('PATH_SAFETY_OBJECT_REQUIRED')
        row['driving_path_status'] = safety.get('status')
        row['driving_path_clearance_qualified'] = safety.get('clearance_qualified') is True
        stamp, until = safety.get('stamp_s'), safety.get('valid_until_s')
        row['driving_path_source_current'] = bool(
            finite(ros_now_s) and finite(stamp) and finite(until)
            and 0 < stamp <= ros_now_s <= until <= stamp+.5
            and safety.get('route_id') and safety.get('local_path_hash'))
    except (TypeError, ValueError):
        row['driving_path_status'] = 'PATH_UNKNOWN'
        row['driving_path_clearance_qualified'] = False
        row['driving_path_source_current'] = False
    odom = latest.get('/localization/odometry', (None, {}))[1]
    pose = odom.get('pose', {}).get('pose', {})
    position = pose.get('position', {})
    x, y = position.get('x'), position.get('y')
    yaw = yaw_of(pose.get('orientation', {}))
    row.update(x_m=x, y_m=y, yaw_deg=math.degrees(yaw) if yaw is not None else None,
               odom_frame=odom.get('header', {}).get('frame_id'))
    path = latest.get('/planning/local_path', (None, {}))[1]
    row['path_frame'] = path.get('header', {}).get('frame_id')
    raw_gps = latest.get('/localization/gps_odometry', (None, {}))[1]
    gps_position = raw_gps.get('pose', {}).get('pose', {}).get('position', {})
    gx,gy = gps_position.get('x'),gps_position.get('y')
    row.update(gps_local_x_m=gx,gps_local_y_m=gy)
    if (all(finite(v) for v in (gx,gy,x,y))
            and raw_gps.get('header',{}).get('frame_id') == row['odom_frame']):
        row['gps_ekf_distance_m'] = math.hypot(gx-x,gy-y)
    velocity=odom.get('twist',{}).get('twist',{}).get('linear',{})
    components=[velocity.get(k) for k in ('x','y','z')]
    row['ekf_speed_kmh'] = math.hypot(*components)*3.6 if all(finite(v) for v in components) else None

    frames_ok = bool(row['odom_frame'] and row['odom_frame'] == row['path_frame'])
    row['frames_match'] = int(frames_ok)
    if frames_ok and finite(x) and finite(y) and yaw is not None:
        result = projection(path.get('points', []), x, y)
        if result:
            distance, heading, index = result
            row.update(path_distance_m=distance, path_heading_deg=math.degrees(heading),
                       heading_error_deg=math.degrees(wrapped(heading-yaw)),
                       nearest_segment_index=index)
    global_path = latest.get('/planning/global_path', (None, {}))[1]
    if finite(x) and finite(y) and global_path.get('header', {}).get('frame_id') == row['odom_frame']:
        global_projection = projection(global_path.get('points', []), x, y)
        if global_projection:
            row['global_path_distance_m'] = global_projection[0]
            row['global_nearest_segment_index'] = global_projection[2]
    points = path.get('points', [])
    if frames_ok and points and finite(x) and finite(y) and yaw is not None:
        dx, dy = points[0][0]-x, points[0][1]-y
        if finite(dx) and finite(dy):
            row['local_start_forward_m'] = math.cos(yaw)*dx+math.sin(yaw)*dy
            row['local_start_left_m'] = -math.sin(yaw)*dx+math.cos(yaw)*dy
    command = latest.get('/ctrl_cmd', (None, {}))[1]
    for key in ('front_steer', 'accel', 'brake', 'longl_cmd_type'):
        row[key] = command.get(key)
    ego = latest.get('/ego_vehicle_status', (None, {}))[1]
    row['ego_heading_deg'] = ego.get('heading')
    row['ego_front_steer_angle_deg'] = ego.get('front_steer_angle')
    velocity = ego.get('velocity', {})
    components = [velocity.get(k) for k in ('x', 'y', 'z')]
    row['ego_speed_kmh'] = math.hypot(*components) * 3.6 if all(finite(v) for v in components) else None
    if finite(row['ego_heading_deg']) and yaw is not None:
        row['ego_ekf_heading_error_deg'] = math.degrees(wrapped(
            math.radians(row['ego_heading_deg']) - yaw))
    imu = latest.get('/Imu', (None, {}))[1]
    row['imu_gyro_z_rad_s'] = imu.get('angular_velocity', {}).get('z')
    row['imu_gyro_z_deg_s'] = math.degrees(row['imu_gyro_z_rad_s']) if finite(row['imu_gyro_z_rad_s']) else None
    imu_yaw = yaw_of(imu.get('orientation', {}))
    row['imu_yaw_deg'] = math.degrees(imu_yaw) if imu_yaw is not None else None
    gps_speed = row.get('gps_speed_mps')
    row['gps_speed_kmh'] = gps_speed * 3.6 if finite(gps_speed) else None
    try:
        profile = json.loads(row.get('corner_profile_json') or '{}')
        if isinstance(profile, dict):
            for key, value in profile.items():
                row['corner_' + key] = value if isinstance(value, (str, bool)) or finite(value) else None
    except (ValueError, TypeError):
        row['corner_profile_invalid'] = 1
    if finite(row.get('target_speed_kmh')) and finite(row['gps_speed_kmh']):
        row['speed_error_kmh'] = row['target_speed_kmh'] - row['gps_speed_kmh']
    if previous:
        dt = t - previous['t_s']
        if dt > 0 and finite(row['yaw_deg']) and finite(previous.get('yaw_deg')):
            row['yaw_rate_deg_s'] = math.degrees(wrapped(math.radians(
                row['yaw_deg']-previous['yaw_deg']))) / dt
    reference = motion_reference or previous
    if reference and finite(x) and finite(y) and finite(reference.get('x_m')) and finite(reference.get('y_m')):
        dt = t - reference['t_s']
        if dt > 0:
            dx, dy = x-reference['x_m'], y-reference['y_m']
            row['displacement_m'] = math.hypot(dx, dy)
            row['bearing_window_s'] = dt
            # A ~1 s window retains low-speed direction; tiny jitter has no bearing.
            if row['displacement_m'] >= 0.10 and dt >= 0.5:
                heading = math.atan2(dy, dx)
                row['travel_heading_deg'] = math.degrees(heading)
                if finite(row.get('path_heading_deg')):
                    row['travel_path_error_deg'] = math.degrees(wrapped(
                        heading-math.radians(row['path_heading_deg'])))
    control = parameters.get('/control_node', {})
    reasons = []
    for age, setting in [('odom_age_s', 'localization_timeout_sec'),
                         ('local_path_age_s', 'local_path_timeout_sec'),
                         ('target_age_s', 'command_timeout_sec')]:
        if row[age] is None or row[age] > control.get(setting, 0.6):
            reasons.append(age.replace('_age_s', '_missing_or_stale'))
    source = control.get('speed_source', 'unknown')
    if source == 'gps' and (row['gps_speed_age_s'] is None or
                           row['gps_speed_age_s'] >= control.get('gps_speed_timeout_sec', 0.6)):
        reasons.append('gps_speed_missing_or_stale')
    if not frames_ok:
        reasons.append('frame_missing_or_mismatch')
    if not finite(x) or not finite(y) or yaw is None:
        reasons.append('pose_invalid_or_missing')
    if frames_ok and 'path_distance_m' not in row:
        reasons.append('path_geometry_unusable')
    if source == 'gps' and (not finite(gps_speed) or gps_speed < 0
                           or gps_speed > control.get('gps_speed_max_mps', 15.0)):
        reasons.append('gps_speed_invalid')
    if finite(row.get('path_distance_m')) and row['path_distance_m'] > control.get('max_path_error_m', 2.0):
        reasons.append('path_error_limit')
    if finite(row.get('heading_error_deg')) and abs(row['heading_error_deg']) > control.get('max_path_heading_error_deg', 80.0):
        reasons.append('heading_error_limit')
    row['inferred_stop_reasons'] = '|'.join(reasons)
    fresh_cmd = row['cmd_age_s'] is not None and row['cmd_age_s'] <= 0.2
    row['safe_stop_pattern_observed'] = int(fresh_cmd and command.get('accel') == 0.0
        and finite(command.get('brake')) and command['brake'] >= 0.79
        and command.get('front_steer') == 0.0)
    row['inferred_stop_without_stop_pattern'] = int(bool(reasons) and fresh_cmd
        and not row['safe_stop_pattern_observed'])
    row['sensors_fresh_for_trial'] = int(all(row[k] is not None and row[k] < 0.6
        for k in ('gps_age_s', 'imu_age_s', 'odom_age_s', 'local_path_age_s')))
    planning = parameters.get('/planning_node', {})
    cap = planning.get('max_drive_speed_kmh')
    row['configured_speed_cap_kmh'] = cap
    row['observed_enable_drive'] = planning.get('enable_drive')
    row['trial_preparation_checks_pass'] = int(not reasons and row['sensors_fresh_for_trial']
        and row['map_match_status'] == 'MATCHED' and row['match_age_s'] is not None
        and row['match_age_s'] < 0.6 and finite(cap) and 0 < cap <= 1.0
        and planning.get('enable_drive') is False)
    return row


def apply_parameter_event(parameters, event):
    """Observe runtime parameter changes; never call a set-parameter service."""
    node = event.get('node', '')
    if node not in ('/planning_node', '/control_node', '/localization_node'):
        return
    fields = {1: 'bool_value', 2: 'integer_value', 3: 'double_value', 4: 'string_value',
              5: 'byte_array_value', 6: 'bool_array_value', 7: 'integer_array_value',
              8: 'double_array_value', 9: 'string_array_value'}
    target = parameters.setdefault(node, {})
    for parameter in event.get('new_parameters', []) + event.get('changed_parameters', []):
        value = parameter['value']
        field = fields.get(value['type'])
        if field:
            target[parameter['name']] = value[field]
    for parameter in event.get('deleted_parameters', []):
        target.pop(parameter['name'], None)


def dump_parameters():
    import yaml
    parameters, errors = {}, {}
    for name in ('/planning_node', '/control_node', '/localization_node'):
        try:
            result = subprocess.run(['ros2', 'param', 'dump', name], capture_output=True,
                                    text=True, timeout=7, check=True)
            document = yaml.safe_load(result.stdout)
            value = document.get(name, document.get(name.lstrip('/'), {}))
            parameters[name] = value['ros__parameters']
        except (subprocess.SubprocessError, KeyError, TypeError, AttributeError) as exc:
            errors[name] = str(exc)
    return parameters, errors


def stop_transition(topic, previous, current):
    """Diagnostic events only; never assert physical stop from missing data."""
    if previous is None:
        return None
    if topic == '/planning/target_speed':
        old, new = previous.get('data'), current.get('data')
        if finite(old) and finite(new) and old > 0.05 and 0 <= new <= 0.05:
            return 'planning_target_became_zero'
    if topic == '/ctrl_cmd':
        def stopping(value):
            return (value.get('accel') == 0.0 and finite(value.get('brake'))
                    and value['brake'] >= 0.6 and value.get('front_steer') == 0.0)
        if stopping(current) and not stopping(previous):
            return 'control_stop_command_observed'
    if topic in ('/ego_vehicle_status', '/localization/gps_speed'):
        def speed(value):
            if topic == '/localization/gps_speed':
                v = value.get('data')
                return v*3.6 if finite(v) else None
            vector = value.get('velocity', {})
            values = [vector.get(k) for k in ('x', 'y', 'z')]
            return math.hypot(*values)*3.6 if all(finite(v) for v in values) else None
        old, new = speed(previous), speed(current)
        if finite(old) and finite(new) and old > 0.1 and 0 <= new <= 0.1:
            return 'measured_speed_below_0_1_kmh'
    if topic == '/parameter_events' and current.get('node') == '/planning_node':
        for parameter in current.get('changed_parameters', []):
            value = parameter.get('value', {})
            if (parameter.get('name') == 'enable_drive' and value.get('type') == 1
                    and value.get('bool_value') is False and previous.get('enable_drive') is True):
                return 'enable_drive_became_false_actor_unknown'
    return None


def preparation_message(current_cap, requested_cap=None, measured_limit=None):
    message = 'PREPARATION: enable_drive=false; current_planning_cap_kmh=' + str(current_cap)
    if requested_cap is not None:
        message += ('; requested_target_cap_kmh=' + str(requested_cap)
            + '; measured_abort_limit_kmh=' + str(measured_limit)
            + '; requested limits apply only after preflight and readback')
    else:
        message += '; read-only recording does not change limits'
    return message


def validate_record_start(mode, enable_drive, has_runner=False):
    """Observe is subscriber/query-only; it cannot enter the test-runner path."""
    if mode == 'observe':
        if has_runner:
            raise ValueError('Passive observe cannot use a drive test runner')
        return
    if enable_drive is not False:
        raise ValueError('Refusing to start: enable_drive=false was not confirmed. No parameters changed.')


def record(args, test_runner=None):
    import fcntl
    import signal
    import os
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from rosidl_runtime_py.convert import message_to_ordereddict
    from std_msgs.msg import Float32, Float64, Int32, String
    from nav_msgs.msg import Odometry, Path as ROSPath
    from sensor_msgs.msg import Imu
    from rcl_interfaces.msg import ParameterEvent
    from morai_ros2_msgs.msg import GPSMessage, CtrlCmd, EgoVehicleStatus

    # Reject a second monitor in the same container/domain. No live node is stopped.
    lock = open('/tmp/edgenode_drive_diagnostics_' + os.environ.get('ROS_DOMAIN_ID', '0') + '.lock', 'a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit('Another diagnostics recorder is already running in this domain')
    parameters, errors = dump_parameters()
    runtime_parameters = copy.deepcopy(parameters)
    planning = parameters.get('/planning_node', {})
    mode = getattr(args, 'command', 'record')
    try:
        validate_record_start(mode, planning.get('enable_drive'), test_runner is not None)
    except ValueError as exc:
        raise SystemExit(str(exc))
    cap = planning.get('max_drive_speed_kmh')
    requested_cap = args.max_speed_kmh if test_runner is not None else None
    measured_limit = (getattr(args, 'measured_speed_limit_kmh', None) or requested_cap)
    if mode == 'observe':
        print('PASSIVE OBSERVE: no vehicle commands or parameter writes; existing drive state='
              +str(planning.get('enable_drive')), flush=True)
    else:
        print(preparation_message(cap, requested_cap, measured_limit), flush=True)
    root = Path(args.output).resolve()
    directory = root / datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    directory.mkdir(parents=True, exist_ok=False)
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Node('edgenode_drive_diagnostics', enable_rosout=False, start_parameter_services=False)
    kinds = {t: (String if key in ('planning_state', 'map_match_status', 'localization_status',
                 'drive_status', 'fsm_state', 'current_link', 'corner_profile_json', 'last_safety_stop_json', 'tracking_diagnostics_json', 'driving_path_safety_json') else Float32) for t, key in SCALARS.items()}
    kinds.update({'/planning/local_path_index': Int32, '/planning/local_path_progress_m': Float64,
                  '/localization/odometry': Odometry, '/localization/gps_odometry': Odometry, '/planning/global_path': ROSPath,
                  '/planning/local_path': ROSPath, '/ctrl_cmd': CtrlCmd,
                  '/Imu': Imu, '/gps': GPSMessage, '/ego_vehicle_status': EgoVehicleStatus,
                  '/parameter_events': ParameterEvent})
    raw = (directory / 'messages.jsonl').open('w')
    geometry = (directory / 'paths.jsonl').open('w')
    event_file = (directory / 'events.jsonl').open('w')
    latest, counts, paths, subscriptions = {}, Counter(), set(), []
    start = time.monotonic()
    origin_wall_ns = time.time_ns()
    history = deque(maxlen=50)
    last_states = {}
    recording_errors = []
    old_handlers = {}
    def interrupted(signum, frame):
        raise KeyboardInterrupt('signal %s' % signum)
    for signum in (signal.SIGINT, signal.SIGTERM):
        old_handlers[signum] = signal.signal(signum, interrupted)

    def write_record(stream, line):
        if recording_errors:
            return
        try:
            stream.write(line)
        except Exception as exc:
            recording_errors.append(str(exc))

    def receive(topic, msg):
        t = time.monotonic()-start
        value = message_to_ordereddict(msg)
        counts[topic] += 1
        if topic in ('/planning/global_path', '/planning/local_path'):
            points = [[p['pose']['position'][k] for k in ('x', 'y', 'z')] for p in value['poses']]
            content = {'frame_id': value['header']['frame_id'], 'points': clean(points)}
            path_id = hashlib.sha256(json.dumps(content, separators=(',', ':')).encode()).hexdigest()
            if path_id not in paths:
                write_record(geometry, json.dumps({'path_id': path_id, **content})+'\n')
                paths.add(path_id)
            value = {'header': value['header'], 'path_id': path_id, 'points': points}
            stored = {k: v for k, v in value.items() if k != 'points'}
        else:
            stored = value
        previous = latest.get(topic, (None, None))[1]
        if topic == '/parameter_events':
            previous = {'enable_drive': runtime_parameters.get('/planning_node', {}).get('enable_drive')}
            apply_parameter_event(runtime_parameters, value)
        latest[topic] = (t, value)
        if test_runner is not None and test_runner.started:
            test_runner.observe(topic, value, t)
        write_record(raw, json.dumps(clean({'t_s': t, 'receive_wall_ns': time.time_ns(),
            'receive_ros_ns': node.get_clock().now().nanoseconds, 'topic': topic,
            'message': stored}), separators=(',', ':'), allow_nan=False)+'\n')
        stop_event = stop_transition(topic, previous, value)
        if stop_event:
            context = aligned_row(latest, t, runtime_parameters)
            write_record(event_file, json.dumps(clean({'t_s': t, 'topic': topic,
                'event': stop_event, 'message': value, 'context': context,
                'pre_event_samples': [r for r in history if t-r['t_s'] <= 5.0],
                'note': 'Receive-time evidence; parameter events do not identify the caller.'}),
                allow_nan=False)+'\n')
        if topic in ('/planning/state', '/planning/map_match_status',
                     '/planning/drive_status', '/planning/fsm_state'):
            state = value['data']
            if state != last_states.get(topic):
                write_record(event_file, json.dumps(clean({'t_s': t, 'topic': topic,
                    'previous': last_states.get(topic), 'state': state,
                    'pre_event_samples': list(history)}), allow_nan=False)+'\n')
                last_states[topic] = state

    metadata = {'started_utc': datetime.now(timezone.utc).isoformat(),
                'receive_wall_origin_ns': origin_wall_ns, 'parameters_before': parameters,
                'parameter_read_errors_before': errors, 'duration_requested_s': args.duration,
                'alignment': 'causal latest receive time; source headers in messages.jsonl; no interpolation',
                'path_storage': 'geometry deduplicated by SHA256 in paths.jsonl',
                'safety_note': 'No vehicle command publisher; run-test can change Planning parameters. Stop observations do not prove vehicle safety.'}
    caught = None
    rows = []
    try:
        for topic, kind in kinds.items():
            qos = (QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
                   if topic == '/planning/last_safety_stop' else qos_profile_sensor_data)
            subscriptions.append(node.create_subscription(kind, topic,
                lambda msg, t=topic: receive(t, msg), qos))
        metadata['nodes_before'] = node.get_node_names_and_namespaces()
        metadata['publishers_before'] = {t: node.count_publishers(t) for t in kinds}
        if test_runner is not None:
            test_runner.initial_errors = errors
            test_runner.bind(node, runtime_parameters, latest, counts, start)
        next_sample = next_print = 0.0
        rows = []
        print('Recording to', directory, '; Ctrl-C ends recording and creates plots.', flush=True)
        while time.monotonic()-start < args.duration:
            rclpy.spin_once(node, timeout_sec=0.02)
            t = time.monotonic()-start
            if recording_errors:
                raise RuntimeError('Recording failed: ' + recording_errors[0])
            if test_runner is not None:
                current_row = aligned_row(latest, t, runtime_parameters, rows[-1] if rows else None,
                    ros_now_s=node.get_clock().now().nanoseconds/1e9)
                if test_runner.tick(current_row, t):
                    break
            if t >= next_sample:
                row = aligned_row(latest, t, runtime_parameters, rows[-1] if rows else None, rows[-11] if len(rows) >= 11 else None,
                    ros_now_s=node.get_clock().now().nanoseconds/1e9)
                rows.append(row)
                history.append(row)
                next_sample = t + 0.1
            if t >= next_print:
                row = rows[-1] if rows else {}
                print('t=%.1fs map=%s speed=%s km/h path_error=%s preparation_ok=%s' %
                      (t, row.get('map_match_status'), row.get('gps_speed_kmh'),
                       row.get('path_distance_m'), row.get('trial_preparation_checks_pass')), flush=True)
                next_print = t + 2.0
                raw.flush(); geometry.flush(); event_file.flush()
    except (KeyboardInterrupt, Exception) as exc:
        caught = exc
        print('Recording interrupted/error:', repr(exc), flush=True)
    finally:
        # Keep ROS alive while attempting disable and observing actual stop.
        for signum in old_handlers:
            signal.signal(signum, signal.SIG_IGN)
        try:
            if test_runner is not None:
                metadata['run_test'] = test_runner.finish(
                    lambda: rclpy.spin_once(node, timeout_sec=0.02),
                    lambda: aligned_row(latest, time.monotonic()-start, runtime_parameters,
                        ros_now_s=node.get_clock().now().nanoseconds/1e9),
                    exception=caught)
        finally:
            metadata['duration_s'] = time.monotonic()-start
            metadata['message_counts'] = {topic: counts[topic] for topic in kinds}
            metadata['publishers_after'] = {t: node.count_publishers(t) for t in kinds}
            metadata['recording_errors'] = recording_errors
            metadata['exception'] = repr(caught) if caught else None
            for stream in (raw, geometry, event_file):
                try:
                    stream.close()
                except Exception as exc:
                    recording_errors.append(str(exc))
            node.destroy_node()
            rclpy.shutdown()
            after, after_errors = dump_parameters()
            metadata['parameters_after'] = after
            metadata['parameter_read_errors_after'] = after_errors
            for signum, handler in old_handlers.items():
                signal.signal(signum, handler)
            lock.close()
        (directory / 'metadata.json').write_text(json.dumps(clean(metadata), indent=2))
    try:
        analyze(directory)
    except Exception as exc:
        metadata['analysis_error'] = repr(exc)
        (directory/'metadata.json').write_text(json.dumps(clean(metadata), indent=2))
        print('Analysis failed; raw logs retained:', repr(exc), flush=True)
    if test_runner is not None:
        write_test_report(directory, metadata)
    return directory


def write_test_report(directory, metadata):
    result = metadata.get('run_test', {})
    summary_path = directory/'summary.json'
    summary = json.loads(summary_path.read_text()) if summary_path.exists() else {}
    report = ['# MORAI run-test 결과', '',
        '- 최종 상태: ' + str(result.get('phase', 'INITIALIZATION_FAILED')),
        '- 주행 활성화 시도: ' + str(result.get('enable_attempted', False)),
        '- 활성화 후 정지 확인: ' + str(result.get('stop_confirmed', False)),
        '- 정지/차단 사유: ' + '; '.join(result.get('reasons', [])),
        '- GPS 관측 최고 속도(km/h): ' + str(summary.get('max_fresh_gps_speed_kmh')),
        '- Ego 관측 최고 속도(km/h): ' + str(summary.get('max_ego_speed_kmh')),
        '- 최대 로컬 경로 오차(m): ' + str(summary.get('max_path_distance_m')),
        '- 최대 글로벌 경로 거리(m): ' + str(summary.get('max_global_path_distance_m')),
        '- 로컬 경로 시작점의 최대 전방 거리(m): ' + str(summary.get('max_local_start_forward_m')),
        '- 최대 방향 오차(deg): ' + str(summary.get('max_abs_heading_error_deg')), '',
        '주행 미활성화 기록은 동적 조향/제동 검증이 아닙니다. 오류 원인은 원본 데이터와 함께 판단해야 합니다.',
        '정지가 확인되지 않았다면 MORAI 시뮬레이션을 수동으로 즉시 일시정지해야 합니다.', '',
        '원본 메시지·파라미터·CSV·그래프는 이 디렉터리에 저장됩니다.']
    (directory/'run_test_report.md').write_text('\n'.join(report)+'\n')


def analyze(directory):
    directory = Path(directory)
    metadata = json.loads((directory/'metadata.json').read_text())
    parameters = copy.deepcopy(metadata.get('parameters_before', {}))
    geometries = {p['path_id']: p for p in map(json.loads, (directory/'paths.jsonl').open())}
    latest, rows = {}, []
    raw_ego_max = None
    tick = 0.0
    duration = metadata['duration_s']
    with (directory/'messages.jsonl').open() as source:
        for line in source:
            event = json.loads(line)
            t = event['t_s']
            while tick < t:
                rows.append(aligned_row(latest, tick, parameters, rows[-1] if rows else None, rows[-11] if len(rows) >= 11 else None))
                tick += 0.1
            msg = event['message']
            if event['topic'] == '/ego_vehicle_status':
                vector = msg.get('velocity', {})
                values = [vector.get(k) for k in ('x', 'y', 'z')]
                if all(finite(v) for v in values):
                    speed = math.hypot(*values)*3.6
                    if finite(speed):
                        raw_ego_max = speed if raw_ego_max is None else max(speed, raw_ego_max)
            if event['topic'] == '/parameter_events':
                apply_parameter_event(parameters, msg)
            if 'path_id' in msg:
                msg['points'] = geometries[msg['path_id']]['points']
            latest[event['topic']] = (t, msg)
    while tick <= duration:
        rows.append(aligned_row(latest, tick, parameters, rows[-1] if rows else None, rows[-11] if len(rows) >= 11 else None))
        tick += 0.1
    keys = sorted({k for row in rows for k in row})
    with (directory/'aligned.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader(); writer.writerows(rows)
    def numbers(key):
        return [r[key] for r in rows if finite(r.get(key))]
    def maximum(key):
        values = numbers(key)
        return max(values) if values else None
    transitions = []
    last = None
    for row in rows:
        state = row.get('map_match_status')
        if state is not None and state != last:
            transitions.append({'t_s': row['t_s'], 'from': last, 'to': state})
            last = state
    errors = numbers('path_distance_m')
    heading = numbers('heading_error_deg')
    violations = [r for r in rows if r['inferred_stop_without_stop_pattern']]
    valid_gps = [r for r in rows if finite(r.get('gps_speed_kmh')) and r.get('gps_speed_age_s') is not None
                 and r['gps_speed_age_s'] < 0.6 and r['gps_speed_kmh'] >= 0]
    moving = [r for r in valid_gps if r['gps_speed_kmh'] > 0.1]
    first_excess = next((r['t_s'] for r in rows if finite(r.get('path_distance_m'))
                        and r['path_distance_m'] > parameters.get('/control_node', {}).get('max_path_error_m', 2.0)), None)
    first_valid_error = next((r['path_distance_m'] for r in rows if finite(r.get('path_distance_m'))), None)
    summary = {'duration_s': duration, 'motion_observed': bool(moving),
        'max_ego_speed_kmh': raw_ego_max,
        'max_raw_ego_speed_kmh': raw_ego_max,
        'max_aligned_ego_speed_kmh': maximum('ego_speed_kmh'),
        'ego_peak_source': 'all raw received EgoVehicleStatus messages, not 10 Hz CSV',
        'runtime_tracking_gate_parameters_present': all(k in parameters.get('/control_node', {}) for k in ('max_path_error_m', 'max_path_heading_error_deg')),
        'max_fresh_gps_speed_kmh': max((r['gps_speed_kmh'] for r in valid_gps), default=None),
        'observed_moving_sample_span_s': moving[-1]['t_s']-moving[0]['t_s'] if moving else 0,
        'max_path_distance_m': max(errors) if errors else None,
        'max_global_path_distance_m': maximum('global_path_distance_m'),
        'max_local_start_forward_m': maximum('local_start_forward_m'),
        'max_abs_heading_error_deg': max(map(abs, heading)) if heading else None,
        'first_path_error_limit_exceeded_s': first_excess,
        'path_error_already_excessive_at_first_valid_sample': first_valid_error is not None and first_valid_error > parameters.get('/control_node', {}).get('max_path_error_m', 2.0),
        'final_observed_parameters': parameters,
        'map_match_transitions': transitions, 'topic_counts': metadata['message_counts'],
        'inferred_stop_without_stop_pattern_samples': len(violations),
        'safety_interpretation': 'Inferred conditions vs latest observed command only; timing alignment, missing topics, source mode and loaded runtime code can differ. Not proof of successful braking.',
        'cause': 'Not automatically determined. Inspect command->wheel angle->yaw/gyro->travel direction with receive/source timing and freshness. Stationary data cannot identify steering polarity.'}
    (directory/'summary.json').write_text(json.dumps(summary, indent=2))
    plot(directory, rows, geometries)
    print('Saved aligned.csv, summary.json, events.jsonl, overview.png, trajectory.png in', directory, flush=True)
    print(json.dumps({k: v for k, v in summary.items() if k != 'final_observed_parameters'}, indent=2), flush=True)


def plot(directory, rows, geometries):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t = [r['t_s'] for r in rows]
    def values(key):
        return [r[key] if finite(r.get(key)) else math.nan for r in rows]
    fig, axes = plt.subplots(7, 1, figsize=(14, 18), sharex=True)
    groups = [('km/h', ['gps_speed_kmh', 'ego_speed_kmh', 'target_speed_kmh']),
              ('m', ['path_distance_m', 'global_path_distance_m', 'control_path_error_m', 'lookahead_m']),
              ('degrees', ['yaw_deg', 'path_heading_deg', 'heading_error_deg', 'travel_path_error_deg']),
              ('normalized', ['pp_steering_normalized', 'front_steer', 'accel', 'brake']),
              ('degrees', ['ego_front_steer_angle_deg', 'ego_ekf_heading_error_deg']),
              ('degrees/s', ['yaw_rate_deg_s', 'imu_gyro_z_deg_s']),
              ('age (s)', ['odom_age_s', 'gps_speed_age_s', 'local_path_age_s', 'imu_age_s', 'gps_age_s'])]
    for axis, (unit, keys) in zip(axes, groups):
        for key in keys:
            axis.plot(t, values(key), label=key, linewidth=0.9)
        axis.set_ylabel(unit); axis.grid(alpha=0.3); axis.legend(loc='upper left', fontsize=7, ncol=3)
    axes[-1].axhline(0.6, color='red', linestyle='--', linewidth=0.7)
    for event in json.loads((directory/'summary.json').read_text())['map_match_transitions']:
        if event['to'] != 'MATCHED':
            for axis in axes:
                axis.axvline(event['t_s'], color='red', alpha=0.5)
    axes[-1].set_xlabel('Monotonic receive time since start (s)')
    fig.tight_layout(); fig.savefig(directory/'overview.png', dpi=140); plt.close(fig)
    fig, axes = plt.subplots(1, 2, figsize=(16, 8))
    geometry_list = list(geometries.values())
    for axis in axes:
        for i, path in enumerate(geometry_list[:1] + geometry_list[-1:] if geometry_list else []):
            if path['frame_id'] != 'map':
                continue
            points = path['points']
            axis.plot([p[0] for p in points], [p[1] for p in points], alpha=0.5,
                      label='first/last path %d' % i)
        axis.plot(values('x_m'), values('y_m'), label='EKF trajectory')
        valid = [r for r in rows if finite(r.get('x_m')) and finite(r.get('y_m'))]
        if valid:
            axis.scatter([valid[0]['x_m']], [valid[0]['y_m']], marker='x', s=70, label='start')
        axis.set_aspect('equal', adjustable='box')
        axis.set_xlabel('map X (m)'); axis.set_ylabel('map Y (m)')
        axis.grid(); axis.legend(fontsize=8)
    if valid:
        axes[1].set_xlim(min(r['x_m'] for r in valid)-30, max(r['x_m'] for r in valid)+30)
        axes[1].set_ylim(min(r['y_m'] for r in valid)-30, max(r['y_m'] for r in valid)+30)
    axes[0].set_title('Route overview'); axes[1].set_title('Vehicle vicinity (+/-30 m)')
    fig.tight_layout(); fig.savefig(directory/'trajectory.png', dpi=140); plt.close(fig)



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    recorder = commands.add_parser('record')
    recorder.add_argument('--duration', type=float, default=120.0)
    recorder.add_argument('--output', default='/workspace/local_data/drive_diagnostics')
    observer = commands.add_parser('observe', help='subscriber/query only; never arms or stops a drive')
    observer.add_argument('--duration', type=float, default=30.0)
    observer.add_argument('--output', default='/workspace/local_data/drive_diagnostics')
    test = commands.add_parser('run-test', help='bounded MORAI test; preflight fails closed')
    test.add_argument('--max-speed-kmh', type=float, default=1.0)
    test.add_argument('--duration', type=float, default=10.0)
    test.add_argument('--measured-speed-limit-kmh', type=float, default=None,
        help='explicit measured-speed abort limit; defaults to target cap, must be >= target and <=1 km/h')
    test.add_argument('--output', default='/workspace/local_data/drive_diagnostics')
    test.add_argument('--check-only', action='store_true', help='record/check only; no parameter writes')
    test.add_argument('--operator-pause-ready', action='store_true', help='operator explicitly confirms ability to pause MORAI immediately')
    test.add_argument('--confirm-morai-simulator', action='store_true', help='operator confirms these ROS topics control MORAI simulator, never a real vehicle')
    offline = commands.add_parser('analyze')
    offline.add_argument('directory')
    args = parser.parse_args()
    if args.command in ('record', 'observe'):
        if not math.isfinite(args.duration) or not 0 < args.duration <= 1800:
            parser.error('duration must be in (0, 1800] seconds')
        record(args)
    elif args.command == 'run-test':
        if (not finite(args.max_speed_kmh) or not 0 < args.max_speed_kmh <= 1
                or not finite(args.duration) or not 0 < args.duration <= 10):
            parser.error('run-test requires 0 < max-speed-kmh <= 1 and 0 < duration <= 10')
        measured = args.max_speed_kmh if args.measured_speed_limit_kmh is None else args.measured_speed_limit_kmh
        if not finite(measured) or not args.max_speed_kmh <= measured <= 1.0:
            parser.error('target cap <= measured-speed-limit-kmh <= 1.0 required')
        from drive_test_runner import RosTestRunner
        args.drive_duration = args.duration
        runner = RosTestRunner(args)
        # Recording includes preflight, readback, the bounded drive and stop observation.
        args.duration = args.drive_duration + 22.0
        directory = record(args, test_runner=runner)
        result = json.loads((directory/'metadata.json').read_text()).get('run_test', {})
        if result.get('phase') == 'STOP_UNCONFIRMED':
            raise SystemExit(3)
        if result.get('phase') not in ('STOPPED', 'CHECK_ONLY_READY'):
            raise SystemExit(2)
    else:
        analyze(args.directory)


if __name__ == '__main__':
    main()

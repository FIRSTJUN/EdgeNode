#!/usr/bin/env python3
"""Opt-in bounded overload evidence recorder.

The node never decodes camera images, reads PointCloud payloads, publishes a
control command, or writes continuously. It reuses existing timing topics and
keeps ten seconds of compact summaries in memory. One JSON file is written by
the diagnostics timer five seconds after the first anomaly.
"""

from datetime import datetime, timedelta, timezone
import json
import math
import os
from pathlib import Path
import subprocess
import time

import rclpy
from edgenode_behavior_msgs.msg import BehaviorPlan
from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus, GPSMessage
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, Float64, String

from .metrics import EventBuffer, StreamStats


EVENT_NAMES = (
    'SENSOR_SOURCE_STALE', 'SENSOR_STATUS_TIMEOUT',
    'S4_SENSOR_RECOVERY_TIMEOUT', 'SENSOR_HOLD', 'EMERGENCY_STOP',
)
KST = timezone(timedelta(hours=9), name='KST')


def header_stamp_ns(message):
    header = getattr(message, 'header', None)
    stamp = getattr(header, 'stamp', None)
    if stamp is None:
        return None
    value = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    return value if value > 0 else None


def quaternion_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def safe(value):
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {str(key): safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [safe(item) for item in value]
    if isinstance(value, (str, int, bool)) or value is None:
        return value
    return str(value)


def compact(value, depth=0):
    """Bound cached diagnostics so the ten-second ring stays small."""
    if depth > 2:
        return '<nested data omitted>'
    if isinstance(value, dict):
        rows = list(value.items())[:80]
        return {str(key): compact(item, depth + 1) for key, item in rows}
    if isinstance(value, (list, tuple)):
        return [compact(item, depth + 1) for item in list(value)[-5:]]
    if isinstance(value, str):
        return value[:512]
    return safe(value)


class OverloadDiagnosticsNode(Node):
    def __init__(self):
        super().__init__('overload_diagnostics')
        for name, default in (
                ('output_dir', '/workspace/local_data/diagnostics'),
                ('construction_enabled', False),
                ('school_zone_enabled', False),
                ('pedestrian_enabled', False),
                ('crosswalk_lidar_enabled', False),
                ('overtaking_enabled', False),
                ('traffic_light_enabled', False),
                ('control_gap_event_sec', .15),
                ('steering_response_timeout_sec', .75),
                ('lateral_error_event_m', .8),
                ('lateral_error_rise_m', .5)):
            self.declare_parameter(name, default)
        self.output_dir = Path(str(self.get_parameter('output_dir').value))
        self.control_gap_ns = int(
            float(self.get_parameter('control_gap_event_sec').value) * 1e9)
        self.steering_timeout_ns = int(
            float(self.get_parameter('steering_response_timeout_sec').value) * 1e9)
        self.lateral_limit = float(
            self.get_parameter('lateral_error_event_m').value)
        self.lateral_rise = float(
            self.get_parameter('lateral_error_rise_m').value)

        self.streams = {name: StreamStats() for name in (
            'lidar', 'gps', 'imu', 'ego_status', 'camera_4',
            'localization', 'control_command')}
        self.buffer = EventBuffer(before_samples=100)
        self.stages = {}
        self.module_states = {}
        self.resource = {
            'cpu': None, 'process_cpu': [], 'gpu': None, 'udp': None,
            'morai_fps': 'UNKNOWN_NOT_EXPOSED',
            'simulator_focus': 'UNKNOWN_NOT_EXPOSED',
            'dds_errors': 'UNKNOWN_NOT_EXPOSED',
        }
        self.diagnostic_context = {
            'ego': None, 'current_link': None, 'route_progress_m': None,
            'actual_speed_kmh': None, 'target_speed_kmh': None,
            'fsm_state': None, 'selected_module': None,
            'selected_motion_module': None, 'drive_status': None,
            'path_error_m': None, 'lookahead_m': None,
        }
        self.drive_start_ns = None
        self.last_ctrl_receive_ns = None
        self.last_ctrl = None
        self.actual_front_angle_deg = None
        self.pending_steer = None
        self.last_path_error = None
        self.last_path_error_ns = None
        self.last_trigger = {}
        self._cpu_previous = None
        self._process_previous = {}
        self._last_gpu_query = 0.0

        self.active_modules = ['A', 'B', 'C']
        for parameter, label in (
                ('construction_enabled', 'construction'),
                ('school_zone_enabled', 'school_zone'),
                ('pedestrian_enabled', 'pedestrian'),
                ('crosswalk_lidar_enabled', 'crosswalk_lidar'),
                ('overtaking_enabled', 'D'),
                ('traffic_light_enabled', 'traffic_light')):
            if bool(self.get_parameter(parameter).value):
                self.active_modules.append(label)

        sensor_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            GPSMessage, '/gps', lambda msg: self.observe_sensor('gps', msg),
            sensor_qos)
        self.create_subscription(
            Imu, '/Imu', lambda msg: self.observe_sensor('imu', msg),
            sensor_qos)
        self.create_subscription(
            EgoVehicleStatus, '/ego_vehicle_status', self.observe_ego, 10)
        self.create_subscription(
            Odometry, '/localization/odometry', self.observe_localization, 10)
        self.create_subscription(CtrlCmd, '/ctrl_cmd', self.observe_control, 10)
        self.create_subscription(
            BehaviorPlan, '/behavior/selected_plan', self.observe_plan, 10)

        self.create_subscription(
            Float64, '/planning/local_path_progress_m',
            lambda msg: self.diagnostic_context.__setitem__(
                'route_progress_m', safe(float(msg.data))), 10)
        self.create_subscription(
            Float32, '/control/lookahead_distance',
            lambda msg: self.diagnostic_context.__setitem__(
                'lookahead_m', safe(float(msg.data))), 10)
        self.create_subscription(
            Float32, '/control/path_error', self.observe_path_error, 10)
        self.create_subscription(
            String, '/planning/current_link',
            lambda msg: self.diagnostic_context.__setitem__('current_link', msg.data), 10)
        self.create_subscription(
            String, '/planning/fsm_state',
            lambda msg: self.observe_state('fsm_state', msg.data), 10)
        self.create_subscription(
            String, '/planning/drive_status',
            lambda msg: self.observe_state('drive_status', msg.data), 10)
        self.create_subscription(
            String, '/behavior/selected_module',
            lambda msg: self.observe_selection('selected_module', msg.data), 10)
        self.create_subscription(
            String, '/behavior/selected_motion_module',
            lambda msg: self.observe_selection(
                'selected_motion_module', msg.data), 10)

        for topic, name in (
                ('/perception/lidar_status', 'lidar_status'),
                ('/perception/lidar_diagnostics', 'lidar_perception'),
                ('/planning/s4_sensor_state', 'planning_sensor_gate'),
                ('/planning/diagnostics', 'planning'),
                ('/behavior/diagnostics', 'behavior_manager'),
                ('/diagnostics/sign_cone_timing', 'construction_yolo'),
                ('/diagnostics/school_zone_timing', 'school_zone_yolo'),
                ('/diagnostics/person_timing', 'pedestrian_yolo'),
                ('/diagnostics/traffic_light_timing', 'traffic_light_yolo'),
                ('/planning/avoidance_state', 'avoidance_state'),
                ('/construction/state', 'construction'),
                ('/school_zone/state', 'school_zone'),
                ('/pedestrian/state', 'pedestrian'),
                ('/crosswalk_lidar/state', 'crosswalk_lidar'),
                ('/traffic_light/state', 'traffic_light')):
            self.create_subscription(
                String, topic,
                lambda msg, key=name: self.observe_text(key, msg.data), 10)

        self.create_timer(.1, self.sample)
        self.create_timer(1.0, self.sample_resources)
        self.get_logger().info(
            'bounded overload diagnostics enabled; no image/cloud payload storage')

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def observe_sensor(self, name, message):
        now = self.now_ns()
        self.streams[name].observe(header_stamp_ns(message), now)

    def observe_ego(self, message):
        now = self.now_ns()
        self.streams['ego_status'].observe(header_stamp_ns(message), now)
        velocity = message.velocity
        speed = 3.6 * math.sqrt(
            float(velocity.x) ** 2 + float(velocity.y) ** 2
            + float(velocity.z) ** 2)
        self.diagnostic_context['actual_speed_kmh'] = safe(speed)
        self.actual_front_angle_deg = safe(float(message.front_steer_angle))
        self.diagnostic_context['actual_front_angle_deg'] = self.actual_front_angle_deg
        self.diagnostic_context['actual_accel'] = safe(float(message.accel))
        self.diagnostic_context['actual_brake'] = safe(float(message.brake))
        self.check_steering_response(now)

    def observe_localization(self, message):
        now = self.now_ns()
        self.streams['localization'].observe(header_stamp_ns(message), now)
        p, q = message.pose.pose.position, message.pose.pose.orientation
        self.diagnostic_context['ego'] = {
            'x': safe(float(p.x)), 'y': safe(float(p.y)),
            'yaw_rad': safe(quaternion_yaw(q)),
        }

    def observe_control(self, message):
        now = self.now_ns()
        source = header_stamp_ns(message)
        self.streams['control_command'].observe(source, now)
        if (self.last_ctrl_receive_ns is not None
                and now - self.last_ctrl_receive_ns > self.control_gap_ns
                and self.diagnostic_context.get('drive_status') == 'ACTIVE'):
            self.trigger('CONTROL_PERIOD_ANOMALY', 'control_command')
        self.last_ctrl_receive_ns = now
        expected = float(message.front_steer) * math.degrees(.610865)
        previous = (self.last_ctrl or {}).get('expected_front_angle_deg')
        self.last_ctrl = {
            'source_stamp_ns': source,
            'expected_front_angle_deg': expected,
            'front_steer_normalized': float(message.front_steer),
            'accel_command': float(message.accel),
            'brake_command': float(message.brake),
        }
        self.diagnostic_context['control_command'] = safe(self.last_ctrl)
        if previous is None or abs(expected - previous) >= 3.0:
            self.pending_steer = {
                'started_ns': now, 'expected_deg': expected,
                'command_source_stamp_ns': source,
            }
        self.check_steering_response(now)

    def check_steering_response(self, now):
        if self.pending_steer is None or self.actual_front_angle_deg is None:
            return
        error = abs(self.actual_front_angle_deg - self.pending_steer['expected_deg'])
        self.diagnostic_context['steering_response'] = {
            'error_deg': safe(error),
            'elapsed_ms': (now - self.pending_steer['started_ns']) / 1e6,
        }
        if error <= 3.0:
            self.pending_steer = None
        elif (now - self.pending_steer['started_ns'] > self.steering_timeout_ns
              and (self.diagnostic_context.get('actual_speed_kmh') or 0.0) > 5.0):
            self.trigger('ABNORMAL_STEERING_RESPONSE_DELAY', 'actuator_response')
            self.pending_steer = None

    def observe_plan(self, message):
        self.diagnostic_context['target_speed_kmh'] = safe(float(message.target_speed_kmh))
        self.diagnostic_context['selected_plan_module'] = message.module_id
        self.diagnostic_context['selected_plan_state'] = message.control_state
        self.find_events(message.reason, 'selected_plan')

    def observe_path_error(self, message):
        now = self.now_ns()
        value = abs(float(message.data))
        self.diagnostic_context['path_error_m'] = safe(value)
        if (self.last_path_error is not None and self.last_path_error_ns is not None
                and now - self.last_path_error_ns <= 1_000_000_000
                and value >= self.lateral_limit
                and value - self.last_path_error >= self.lateral_rise):
            self.trigger('RAPID_LATERAL_ERROR_INCREASE', 'control_path_error')
        self.last_path_error, self.last_path_error_ns = value, now

    def observe_state(self, key, value):
        self.diagnostic_context[key] = value
        if key == 'drive_status' and value == 'ACTIVE' and self.drive_start_ns is None:
            self.drive_start_ns = self.now_ns()
        if key == 'fsm_state':
            self.find_events(value, 'planning_fsm')

    def observe_selection(self, key, raw):
        try:
            payload = json.loads(raw)
            value = payload.get('actual_selected_module') or payload.get('selected_module')
        except (TypeError, ValueError, json.JSONDecodeError):
            payload, value = raw, raw
        self.diagnostic_context[key] = value
        self.module_states[key] = safe(payload)

    def observe_text(self, name, raw):
        now = self.now_ns()
        try:
            payload = json.loads(raw)
        except (TypeError, ValueError, json.JSONDecodeError):
            payload = raw
        self.stages[name] = {'received_ros_ns': now,
                             'value': compact(payload)}
        if name == 'lidar_status' and isinstance(payload, dict):
            source = payload.get('source_stamp_ns')
            self.streams['lidar'].observe(source, now)
        if (name in ('construction_yolo', 'school_zone_yolo',
                     'pedestrian_yolo', 'traffic_light_yolo')
                and isinstance(payload, dict)):
            self.streams['camera_4'].observe(
                payload.get('source_stamp_ns'), now)
        if name in ('construction', 'school_zone', 'pedestrian',
                    'crosswalk_lidar', 'traffic_light'):
            self.module_states[name] = compact(payload)
        if name == 'planning_sensor_gate' and isinstance(payload, dict):
            # last_hold_event describes an earlier transition and remains in
            # healthy samples. Only a current gate failure or latch is an event.
            self.find_events(payload.get('reason', ''), name)
            self.find_events(payload.get('latched_reason', ''), name)
        else:
            self.find_events(raw, name)

    def find_events(self, text, stage):
        upper = str(text).upper()
        for event in EVENT_NAMES:
            if event in upper:
                self.trigger(event, stage)
                return
        if ('SOURCE_STALE' in upper or 'STATUS_TIMEOUT' in upper
                or 'RECOVERY_TIMEOUT' in upper):
            self.trigger('EXISTING_SENSOR_FRESHNESS_EXCEEDED', stage)

    def trigger(self, event, stage):
        now = self.now_ns()
        if now - self.last_trigger.get(event, -10**18) < 1_000_000_000:
            return
        self.last_trigger[event] = now
        snapshot = self.snapshot(now)
        snapshot['first_anomaly_stage'] = stage
        self.buffer.trigger(event, now, snapshot)

    def snapshot(self, now):
        return safe({
            'ros_stamp_ns': now,
            'kst': datetime.now(KST).isoformat(timespec='milliseconds'),
            'drive_elapsed_sec': (
                None if self.drive_start_ns is None else
                max(0.0, (now - self.drive_start_ns) / 1e9)),
            'context': dict(self.diagnostic_context),
            'active_modules': list(self.active_modules),
            'module_states': dict(self.module_states),
            'sensors': {name: stream.snapshot()
                        for name, stream in self.streams.items()},
            'processing_stages': dict(self.stages),
            'system_resources': self.resource,
            'measurement_boundaries': {
                'lidar_receipt_point': 'existing_lidar_status_after_processing',
                'gps_imu_ego_localization': 'direct_DDS_callback',
                'camera_4': 'existing_model_timing_topic_no_JPEG_subscription',
                'camera_payload_decoded': False,
                'pointcloud_payload_subscribed': False,
                'root_cause': 'UNKNOWN_UNLESS_DIRECT_EVENT_EVIDENCE',
            },
        })

    def sample(self):
        now = self.now_ns()
        self.check_steering_response(now)
        self.buffer.append(self.snapshot(now))
        event = self.buffer.due(now)
        if event is not None:
            self.write_event(event)

    def write_event(self, event):
        first = event['first_event']
        document = safe({
            'schema': 1,
            'first_anomaly': first,
            'timeline_events': event['events'],
            'before_10_sec': event['before'],
            'after_up_to_5_sec': event['after'],
            'safety_stop_direct_reason': first['event'],
            'confirmed_root_cause': 'UNKNOWN',
            'unconfirmed_hypotheses': [],
            'additional_checks_needed': [
                'correlate first producer gap, DDS receipt gap and processing time',
                'review host GPU/MORAI FPS if UNKNOWN_NOT_EXPOSED',
            ],
        })
        self.output_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(KST).strftime('%Y%m%d_%H%M%S')
        name = f"{stamp}_{first['event'].lower()}_{first['ros_stamp_ns']}.json"
        target = self.output_dir / name
        temporary = target.with_suffix('.tmp')
        temporary.write_text(json.dumps(
            document, ensure_ascii=False, separators=(',', ':'),
            allow_nan=False), encoding='utf-8')
        os.replace(temporary, target)
        self.get_logger().warning(f'diagnostic event saved: {target}')

    @staticmethod
    def read_cpu_lines():
        result = {}
        for line in Path('/proc/stat').read_text().splitlines():
            fields = line.split()
            if not fields or not fields[0].startswith('cpu'):
                continue
            numbers = [int(value) for value in fields[1:]]
            result[fields[0]] = (sum(numbers), numbers[3] + numbers[4])
        return result

    def cpu_snapshot(self):
        current = self.read_cpu_lines()
        previous, self._cpu_previous = self._cpu_previous, current
        if previous is None:
            return None
        output = {}
        for name, (total, idle) in current.items():
            old_total, old_idle = previous.get(name, (total, idle))
            delta = total - old_total
            output[name] = (None if delta <= 0 else
                            100.0 * (1.0 - (idle - old_idle) / delta))
        return output

    def process_cpu_snapshot(self):
        now = time.monotonic()
        hz = os.sysconf('SC_CLK_TCK')
        rows, next_previous = [], {}
        for name in os.listdir('/proc'):
            if not name.isdigit():
                continue
            try:
                cmdline = Path('/proc', name, 'cmdline').read_bytes().replace(
                    b'\0', b' ').decode(errors='replace').strip()
                if not ('edgenode_' in cmdline or 'Simulator.x86_64' in cmdline):
                    continue
                raw = Path('/proc', name, 'stat').read_text()
                fields = raw[raw.rfind(')') + 2:].split()
                ticks = int(fields[11]) + int(fields[12])
                pid = int(name)
                next_previous[pid] = (ticks, now)
                percent = None
                if pid in self._process_previous:
                    old_ticks, old_now = self._process_previous[pid]
                    elapsed = now - old_now
                    if elapsed > 0:
                        percent = 100.0 * (ticks - old_ticks) / hz / elapsed
                rows.append({'pid': pid, 'cpu_percent': percent,
                             'command': cmdline[:240]})
            except (OSError, ValueError, UnicodeError):
                continue
        self._process_previous = next_previous
        return sorted(rows, key=lambda row: row['cpu_percent'] or -1,
                      reverse=True)[:24]

    @staticmethod
    def udp_snapshot():
        lines = Path('/proc/net/snmp').read_text().splitlines()
        for index in range(len(lines) - 1):
            if lines[index].startswith('Udp:') and lines[index + 1].startswith('Udp:'):
                keys = lines[index].split()[1:]
                values = lines[index + 1].split()[1:]
                return {key: int(value) for key, value in zip(keys, values)}
        return None

    def gpu_snapshot(self):
        now = time.monotonic()
        if now - self._last_gpu_query < 2.0:
            return self.resource.get('gpu')
        self._last_gpu_query = now
        try:
            command = [
                'nvidia-smi',
                '--query-gpu=pstate,clocks.current.graphics,clocks.current.sm,clocks.current.memory,utilization.gpu,memory.used,temperature.gpu,power.draw,power.limit',
                '--format=csv,noheader,nounits',
            ]
            output = subprocess.run(
                command, capture_output=True, text=True,
                timeout=.6, check=True).stdout.strip().splitlines()
            fields = [value.strip() for value in output[0].split(',')]
            values = [float(value) for value in fields[1:]]
            return dict({'performance_state': fields[0]}, **dict(zip(
                ('graphics_clock_mhz', 'sm_clock_mhz', 'memory_clock_mhz',
                 'utilization_percent', 'vram_used_mib', 'temperature_c',
                 'power_draw_w', 'power_limit_w'), values)))
        except (OSError, ValueError, IndexError, subprocess.SubprocessError):
            return {'status': 'UNKNOWN_UNAVAILABLE'}

    def sample_resources(self):
        try:
            self.resource = safe({
                'cpu': self.cpu_snapshot(),
                'process_cpu': self.process_cpu_snapshot(),
                'gpu': self.gpu_snapshot(),
                'udp': self.udp_snapshot(),
                'morai_fps': 'UNKNOWN_NOT_EXPOSED',
                'simulator_focus': 'UNKNOWN_NOT_EXPOSED',
                'dds_errors': 'UNKNOWN_NOT_EXPOSED',
            })
        except (OSError, ValueError):
            self.resource['resource_sampling_error'] = 'READ_FAILED'


def main(args=None):
    rclpy.init(args=args)
    node = OverloadDiagnosticsNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

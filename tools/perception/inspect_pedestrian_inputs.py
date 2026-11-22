#!/usr/bin/env python3
"""Read-only, bounded sensor/ground-truth audit. No control publishers.

JSONL preserves message metadata and diagnostic/ground-truth values, not rosbag
payloads. --samples saves the first image and cloud for visual calibration review.
"""
import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path as FilePath
import time


def finite_json(value):
    if isinstance(value, dict):
        return {k: finite_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite_json(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def summarize(events, topics, duration):
    report = {}
    for topic in topics:
        rows = [e for e in events if e['topic'] == topic]
        stamps = [e['source_stamp_s'] for e in rows if e.get('source_stamp_s') is not None]
        gaps = [b['receive_elapsed_s']-a['receive_elapsed_s'] for a, b in zip(rows, rows[1:])]
        report[topic] = dict(count=len(rows), observed_hz=(len(rows)-1)/(rows[-1]['receive_elapsed_s']-rows[0]['receive_elapsed_s'])
                             if len(rows) > 1 and rows[-1]['receive_elapsed_s'] > rows[0]['receive_elapsed_s'] else None,
                             max_receive_gap_s=max(gaps, default=None),
                             nonincreasing_stamps=sum(b <= a for a, b in zip(stamps, stamps[1:])),
                             frames=sorted(set(e['frame_id'] for e in rows if e.get('frame_id'))),
                             last_receive_elapsed_s=rows[-1]['receive_elapsed_s'] if rows else None)
    lidar = [e['source_stamp_s'] for e in events if e['topic'] == '/lidar/points' and e.get('source_stamp_s') is not None]
    camera = [e['source_stamp_s'] for e in events if e['topic'] == '/camera/image/compressed' and e.get('source_stamp_s') is not None]
    distances = sorted(min(abs(a-b) for b in lidar) for a in camera) if lidar and camera else []
    sync = dict(camera_samples=len(camera), lidar_samples=len(lidar), nearest_pairs=len(distances),
                max_nearest_delta_s=max(distances, default=None),
                within_100ms_fraction=sum(d <= .1 for d in distances)/len(distances) if distances else None,
                # Timestamp proximity does not prove clock alignment or extrinsics.
                calibration_verified=False)
    return dict(duration_s=duration, topics=report, camera_lidar_stamp_proximity=sync,
                missing=[t for t, v in report.items() if not v['count']],
                real_tracking_accuracy_status='NOT_EVALUATED_REQUIRES_ALIGNED_GROUND_TRUTH',
                actuation_enabled=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=8.)
    parser.add_argument('--output', type=FilePath, help='New directory for summary.json and events.jsonl')
    parser.add_argument('--person-detections-topic', default='/perception/person_detections')
    parser.add_argument('--person-debug-topic', default='/perception/person/debug/compressed')
    parser.add_argument('--diagnostics-topic', default='/perception/pedestrian_diagnostics')
    parser.add_argument('--capture-rate-hz', type=float, default=0., help='Bounded original image/cloud capture rate per topic')
    parser.add_argument('--max-captures', type=int, default=60)
    parser.add_argument('--samples', action='store_true', help='Save first image/cloud; requires --output')
    args = parser.parse_args()
    if not math.isfinite(args.duration) or not 0 < args.duration <= 300:
        parser.error('duration must be in (0, 300] seconds')
    if not math.isfinite(args.capture_rate_hz) or not 0 <= args.capture_rate_hz <= 10 or not 1 <= args.max_captures <= 300:
        parser.error('capture-rate-hz must be in [0,10], max-captures in [1,300]')
    if (args.samples or args.capture_rate_hz) and args.output is None:
        parser.error('--samples requires --output')
    if args.output:
        args.output.mkdir(parents=True, exist_ok=False)
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from rosidl_runtime_py.convert import message_to_ordereddict
    from sensor_msgs.msg import PointCloud2, CompressedImage, CameraInfo
    from nav_msgs.msg import Odometry, Path
    from morai_ros2_msgs.msg import ObjectStatusList, EgoVehicleStatus
    from std_msgs.msg import String, Float32
    from tf2_msgs.msg import TFMessage
    from rosgraph_msgs.msg import Clock

    rclpy.init()
    node = Node('pedestrian_input_audit')
    started_utc = datetime.now(timezone.utc).isoformat()
    start = time.monotonic()
    events, errors, sampled = [], [], set()
    capture_times, capture_counts = {}, {}
    file = (args.output/'events.jsonl').open('w') if args.output else None
    specs = [('/lidar/points', PointCloud2), ('/camera/image/compressed', CompressedImage),
             ('/camera/image/compressed/info', CameraInfo), ('/localization/odometry', Odometry),
             ('/planning/local_path', Path), ('/object_status', ObjectStatusList),
             ('/ego_vehicle_status', EgoVehicleStatus), ('/planning/target_speed', Float32),
             (args.diagnostics_topic, String), (args.person_detections_topic, String),
             (args.person_debug_topic, CompressedImage), ('/route_editor/status', String), ('/tf', TFMessage), ('/tf_static', TFMessage), ('/clock', Clock)]
    subscriptions = []
    def receive(topic, msg):
        try:
            event = dict(topic=topic, receive_elapsed_s=time.monotonic()-start,
                         node_clock_s=node.get_clock().now().nanoseconds*1e-9)
            if hasattr(msg, 'header'):
                event.update(frame_id=msg.header.frame_id,
                             source_stamp_ns=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec,
                             source_stamp_s=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
            if isinstance(msg, PointCloud2):
                data = dict(width=msg.width, height=msg.height, point_step=msg.point_step,
                            row_step=msg.row_step, bigendian=msg.is_bigendian,
                            fields=[dict(name=f.name, offset=f.offset, datatype=f.datatype, count=f.count) for f in msg.fields])
                if args.samples and topic not in sampled:
                    import numpy as np
                    np.savez_compressed(args.output/'first_lidar.npz', data=np.frombuffer(msg.data, np.uint8),
                                        metadata=json.dumps(dict(header=message_to_ordereddict(msg.header), **data)))
                    sampled.add(topic)
            elif isinstance(msg, CompressedImage):
                data = dict(format=msg.format, bytes=len(msg.data))
                if args.samples and topic not in sampled:
                    import cv2
                    import numpy as np
                    frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
                    data['decoded'] = frame is not None
                    if frame is not None:
                        data['shape'] = list(frame.shape)
                        cv2.imwrite(str(args.output/('first_person_debug.png' if topic == args.person_debug_topic else 'first_camera.png')), frame)
                    sampled.add(topic)
            elif isinstance(msg, String):
                data = json.loads(msg.data) if topic in (args.diagnostics_topic, args.person_detections_topic) else dict(text=msg.data)
                if topic in (args.diagnostics_topic, args.person_detections_topic):
                    event['source_stamp_s'] = data.get('stamp_s')
            else:
                data = message_to_ordereddict(msg)
            if (args.capture_rate_hz and topic in ('/lidar/points', '/camera/image/compressed')
                    and capture_counts.get(topic, 0) < args.max_captures
                    and event['receive_elapsed_s']-capture_times.get(topic, -1e9) >= 1/args.capture_rate_hz):
                count = capture_counts.get(topic, 0)
                folder = args.output/'captures'
                folder.mkdir(exist_ok=True)
                if isinstance(msg, PointCloud2):
                    import numpy as np
                    relative = f'captures/lidar_{count:04d}.npz'
                    np.savez_compressed(args.output/relative, data=np.frombuffer(msg.data, np.uint8),
                                        metadata=json.dumps(dict(header=message_to_ordereddict(msg.header), **data)))
                else:
                    relative = f'captures/camera_{count:04d}.bin'
                    (args.output/relative).write_bytes(bytes(msg.data))
                data['capture_file'] = relative
                capture_times[topic] = event['receive_elapsed_s']
                capture_counts[topic] = count+1
            event['data'] = data
            event = finite_json(event)
            events.append(event)
            if file:
                file.write(json.dumps(event, allow_nan=False)+'\n')
                file.flush()
        except Exception as exc:
            errors.append(dict(topic=topic, error=str(exc)))

    for topic, cls in specs:
        qos = qos_profile_sensor_data
        if topic in ('/tf_static', '/route_editor/status'):
            qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        subscriptions.append(node.create_subscription(cls, topic, lambda m, t=topic: receive(t, m), qos))
    def graph():
        result = {}
        for topic, _ in specs:
            result[topic] = [dict(node=e.node_name, namespace=e.node_namespace, type=e.topic_type,
                                  reliability=e.qos_profile.reliability.name,
                                  durability=e.qos_profile.durability.name)
                             for e in node.get_publishers_info_by_topic(topic)]
        return result
    try:
        initial_graph = graph()
        while time.monotonic()-start < args.duration:
            rclpy.spin_once(node, timeout_sec=.05)
        result = summarize(events, [t for t, _ in specs], time.monotonic()-start)
        result.update(capture_counts=capture_counts, started_utc=started_utc, ros_domain_id=os.environ.get('ROS_DOMAIN_ID', '0'),
                      rmw=os.environ.get('RMW_IMPLEMENTATION', ''),
                      nodes=[dict(name=n, namespace=ns) for n, ns in node.get_node_names_and_namespaces()],
                      publishers_initial=initial_graph, publishers_final=graph(), errors=errors)
        output = json.dumps(finite_json(result), indent=2, allow_nan=False)
        if args.output:
            (args.output/'summary.json').write_text(output+'\n')
        print(output)
    finally:
        if file:
            file.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

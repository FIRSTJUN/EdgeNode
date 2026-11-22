#!/usr/bin/env python3
"""Read-only RViz bridge for retained old diagnostic processes.

Only renders existing real diagnostic inputs using the existing trial model.
Never publishes control_evidence, avoidance_shadow, target_speed or ctrl_cmd.
Do not run alongside the new diagnostic node's own Marker publisher.
"""
import argparse
import json
import math
from pathlib import Path
import time

from edgenode_planning.driving_path_safety import evaluate_driving_path
from edgenode_perception.driving_path_markers import markers

MARKER_TOPIC = '/planning/driving_path_markers'
STATUS_TOPIC = '/planning/driving_path_visualization'


def snapshot(source, now, monotonic_s, body):
    """Never upgrade visualization to a qualified safety producer."""
    normal = dict(status='PATH_UNKNOWN', reason=source.get('reason', ['NOT_EVALUATED']),
        execution_status='EXECUTION_NOT_AUTHORIZED', clearance_qualified=False)
    rendered = {}
    try:
        spatial = source['spatial_occupancy']
        stamp = spatial['stamp_s']
        aligned = source.get('spatial_context_aligned') is True
        for key in ('lidar', 'global', 'local'):
            item = source['inputs'][key]
            if (not 0 <= now-item['stamp_s'] <= .5
                    or not 0 <= monotonic_s-item['receipt_monotonic_s'] <= .5
                    or abs(item['stamp_s']-stamp) > .1):
                aligned = False
        packet = dict(spatial, occupied_voxels=source['spatial_occupied_voxels'])
        normal = evaluate_driving_path(packet, source['local_points_xyz'], source['ego_map'], now,
            body=body, aligned=aligned,
            receive_age_s=monotonic_s-source['inputs']['lidar']['receipt_monotonic_s'],
            speed_mps=source['ego_speed_kmh']/3.6)
        rendered = dict(source, driving_path_safety=normal)
        if not aligned or not 0 < stamp <= now <= stamp+.5:
            rendered = {}  # Clear old geometry, never display it as current.
    except (KeyError, TypeError, ValueError):
        normal = dict(status='PATH_UNKNOWN', reason=['SOURCE_CONTEXT_NOT_READY'],
            execution_status='EXECUTION_NOT_AUTHORIZED', clearance_qualified=False)
    normal.update(scope='READ_ONLY_TRIAL_VISUALIZATION_NOT_CONTROL_EVIDENCE',
        decision_stamp_s=now, safety_producer=False)
    return normal, rendered


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--design', required=True)
    args = parser.parse_args()
    design = json.loads(Path(args.design).read_text())
    if design.get('scope') != 'OFFLINE_TEST_MODEL_NOT_ACTIVE_VEHICLE_APPROVAL':
        raise ValueError('EXISTING_EXPLICIT_TRIAL_MODEL_REQUIRED')
    body = design['vehicle']
    if any(not math.isfinite(body[k]) or body[k] <= 0 for k in ('front_m','rear_m','left_m','right_m')):
        raise ValueError('INVALID_TRIAL_BODY')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from visualization_msgs.msg import MarkerArray
    rclpy.init(args=[])
    node = Node('path_occupancy_visualizer')
    # Bounded discovery before claiming the visualization-only topic.
    until = time.monotonic()+2.
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.05)
    if node.count_publishers(MARKER_TOPIC) or node.count_publishers(STATUS_TOPIC):
        node.destroy_node(); rclpy.shutdown()
        raise RuntimeError('VISUALIZATION_TOPIC_ALREADY_OWNED_NO_DUPLICATE_STARTED')
    publisher = node.create_publisher(MarkerArray, MARKER_TOPIC, 2)
    status = node.create_publisher(String, STATUS_TOPIC, 2)
    last_receipt = [None]
    retire = [False]

    def receive(msg):
        last_receipt[0] = time.monotonic()
        try:
            source = json.loads(msg.data)
            normal, rendered = snapshot(source, node.get_clock().now().nanoseconds*1e-9,
                last_receipt[0], body)
        except (ValueError, TypeError):
            normal, rendered = snapshot({}, node.get_clock().now().nanoseconds*1e-9, last_receipt[0], body)
        status.publish(String(data=json.dumps(normal, allow_nan=False)))
        publisher.publish(markers(rendered))

    def check_owner_and_expiry():
        if node.count_publishers(MARKER_TOPIC) > 1 or node.count_publishers(STATUS_TOPIC) > 1:
            node.get_logger().error('New visual publisher detected; retiring bridge without touching its owner')
            # Do not tear down a context from inside its own executor callback.
            # Return to the spin loop so DDS writers can be destroyed normally.
            retire[0] = True
            return
        if last_receipt[0] is None or time.monotonic()-last_receipt[0] > .5:
            status.publish(String(data=json.dumps(dict(status='PATH_UNKNOWN',
                reason=['VISUALIZATION_SOURCE_STALE'], safety_producer=False,
                execution_status='EXECUTION_NOT_AUTHORIZED'))))
            publisher.publish(markers({}))

    node.create_subscription(String, '/planning/avoidance_input_diagnostics', receive, qos_profile_sensor_data)
    node.create_timer(.2, check_owner_and_expiry)
    try:
        while rclpy.ok() and not retire[0]:
            rclpy.spin_once(node, timeout_sec=.1)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_publisher(publisher)
        node.destroy_publisher(status)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

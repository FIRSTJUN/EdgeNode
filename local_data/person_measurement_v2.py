from person_distance_estimator import estimate_distance
import json
import time
import math
import statistics
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
node = Node('person_measurement')

total = 0
detected = 0
invalid = 0
heights = []
confidences = []
ages = []
distances = []
new_distances = []
out_of_range = []
last_stamp = None
miss_start = None
max_miss = 0.0

def callback(msg):
    global total, detected, invalid
    global last_stamp, miss_start, max_miss

    data = json.loads(msg.data)

    stamp = data.get('source_stamp_ns', 0)

    if last_stamp is not None and stamp <= last_stamp:
        return

    last_stamp = stamp

    if (
        data.get('schema') != 1
        or not data.get('model_connected')
        or data.get('full_frame_status') != 'EVALUATED'
        or not 0 <= data.get('source_age_s', -1) <= 0.5
        or data.get('status') not in ('OK', 'NO_DETECTIONS')
    ):
        invalid += 1
        return

    total += 1
    ages.append(data['source_age_s'] * 1000)

    people = [
        x for x in data.get('detections', [])
        if x['class_id'] == 0
    ]

    if not people:
        if miss_start is None:
            miss_start = stamp
        max_miss = max(
            max_miss, (stamp - miss_start) / 1e9
        )
        return

    if miss_start is not None:
        max_miss = max(
            max_miss, (stamp - miss_start) / 1e9
        )
        miss_start = None

    box = max(people, key=lambda x: x['confidence'])
    x1, y1, x2, y2 = box['box_xyxy']
    h = y2 - y1

    if not math.isfinite(h) or h <= 0:
        return

    detected += 1
    heights.append(h)
    confidences.append(box['confidence'])
    distances.append(1068.26 / h + 1.85)

    new_distance = estimate_distance(h)

    if new_distance is not None:
        new_distances.append(new_distance)
    else:
        out_of_range.append(h)

node.create_subscription(
    String,
    '/perception/person_detections',
    callback,
    qos_profile_sensor_data
)

print('10-second measurement started...')

start = time.monotonic()

while time.monotonic() - start < 10:
    rclpy.spin_once(node, timeout_sec=0.1)

print('\n===== MEASUREMENT RESULT =====')
print('Evaluated frames:', total)
print('Detected frames:', detected)
print('Invalid frames:', invalid)

if total:
    print(f'Detection rate: {detected/total*100:.2f}%')

if heights:
    print(f'Mean box height: {statistics.mean(heights):.2f} px')
    print(f'Box height std: {statistics.pstdev(heights):.2f} px')
    print(f'Mean confidence: {statistics.mean(confidences)*100:.2f}%')
    print(f'Mean estimated distance: {statistics.mean(distances):.2f} m')
    print(f'Min estimated distance: {min(distances):.2f} m')
    print(f'Max estimated distance: {max(distances):.2f} m')

if ages:
    print(f'Mean latency: {statistics.mean(ages):.2f} ms')
    print(f'Max latency: {max(ages):.2f} ms')

print(f'Observed continuous miss: {max_miss:.3f} s')

print('\n===== NEW ESTIMATOR =====')
print('Valid estimates:', len(new_distances))
print('Out of range:', len(out_of_range))

if new_distances:
    print(f'Mean new distance: {statistics.mean(new_distances):.2f} m')
    print(f'Min new distance: {min(new_distances):.2f} m')
    print(f'Max new distance: {max(new_distances):.2f} m')

node.destroy_node()
rclpy.shutdown()

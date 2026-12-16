import json
import math
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from person_distance_estimator_v3 import estimate_distance
from person_distance_filter import PersonDistanceFilter


class PersonDistanceLive(Node):

    def __init__(self):

        super().__init__('person_distance_live')

        self.distance_filter = PersonDistanceFilter(
            window_size=5
        )

        self.last_stamp = 0
        self.last_log_time = 0.0

        self.publisher = self.create_publisher(
            String,
            '/perception/person_distance',
            10
        )

        self.subscription = self.create_subscription(
            String,
            '/perception/person_detections',
            self.callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            'Person distance estimation started'
        )

    def callback(self, msg):

        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return

        if not isinstance(data, dict):
            return

        stamp_ns = data.get('source_stamp_ns', 0)
        now_ns = self.get_clock().now().nanoseconds

        if type(stamp_ns) is not int or stamp_ns <= 0:
            return

        if stamp_ns <= self.last_stamp:
            return

        self.last_stamp = stamp_ns

        source_age = (now_ns - stamp_ns) / 1e9
        stamp = stamp_ns / 1e9

        detections = data.get('detections')

        if (
            data.get('schema') != 1
            or data.get('model_connected') is not True
            or data.get('full_frame_status') != 'EVALUATED'
            or not 0 <= source_age <= 0.5
            or not isinstance(detections, list)
            or data.get('status') != (
                'OK' if detections else 'NO_DETECTIONS'
            )
        ):

            self.distance_filter.reset()

            self.publish_result({
                'status': 'INVALID_DATA',
                'source_stamp_ns': stamp_ns,
                'filtered_distance_m': None
            })

            return

        people = [
            box for box in detections
            if isinstance(box, dict)
            and box.get('class_id') == 0
        ]

        if not people:

            filtered = self.distance_filter.update(
                {'status': 'NO_DETECTION'},
                stamp
            )

            self.publish_result({
                **filtered,
                'source_stamp_ns': stamp_ns,
                'person_count': 0
            })

            return

        # 현재 실험은 보행자 한 명을 대상으로 함
        if len(people) != 1:

            self.distance_filter.reset()

            self.publish_result({
                'status': 'MULTIPLE_PEOPLE_UNSUPPORTED',
                'source_stamp_ns': stamp_ns,
                'person_count': len(people),
                'filtered_distance_m': None
            })

            return

        person = people[0]

        try:

            x1, y1, x2, y2 = map(
                float,
                person['box_xyxy']
            )

            height = y2 - y1
            width = x2 - x1

            if (
                not all(math.isfinite(v)
                        for v in (x1, y1, x2, y2))
                or height <= 0
                or width <= 0
            ):
                raise ValueError('Invalid bounding box')

        except (KeyError, ValueError, TypeError):

            self.distance_filter.reset()

            self.publish_result({
                'status': 'INVALID_BOX',
                'source_stamp_ns': stamp_ns,
                'filtered_distance_m': None
            })

            return

        estimated = estimate_distance(height)

        filtered = self.distance_filter.update(
            estimated,
            stamp
        )

        result = {
            **estimated,
            **filtered,
            'source_stamp_ns': stamp_ns,
            'source_age_s': source_age,
            'person_count': len(people),
            'confidence': person.get('confidence'),
            'box_xyxy': [x1, y1, x2, y2],
            'box_height_px': height,
            'box_width_px': width,
            'box_center_x_px': (x1 + x2) / 2,
            'box_bottom_y_px': y2,
        }

        self.publish_result(result)

    def publish_result(self, result):

        result['mode'] = 'SHADOW_ONLY'
        result['actuation_enabled'] = False

        msg = String()
        msg.data = json.dumps(result)

        self.publisher.publish(msg)

        now = self.get_clock().now().nanoseconds / 1e9

        if now - self.last_log_time >= 1.0:

            self.last_log_time = now

            self.get_logger().info(
                f"Status={result.get('status')} | "
                f"Box={result.get('box_height_px')} | "
                f"Raw={result.get('decision_candidate_m')} | "
                f"Filtered={result.get('filtered_distance_m')}"
            )


def main():

    rclpy.init()

    node = PersonDistanceLive()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

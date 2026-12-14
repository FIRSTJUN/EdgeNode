import json
import math
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from person_lateral_estimator import estimate_lateral


class PersonPositionLive(Node):

    def __init__(self):

        super().__init__('person_position_live')

        self.last_log_time = 0.0

        self.publisher = self.create_publisher(
            String,
            '/perception/person_position',
            10
        )

        self.subscription = self.create_subscription(
            String,
            '/perception/person_distance',
            self.callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            'Person position estimation started'
        )

    def callback(self, msg):

        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return

        if not isinstance(data, dict):
            return

        status = data.get('status', 'INVALID')
        stamp = data.get('source_stamp_ns', 0)

        now = self.get_clock().now().nanoseconds

        result = {
            **data,
            'position_status': 'UNCERTAIN',
            'lateral_distance_m': None,
            'side': 'UNKNOWN',
        }

        if (
            type(stamp) is not int
            or stamp <= 0
            or not 0 <= (now - stamp) / 1e9 <= 0.5
        ):

            result['position_status'] = 'STALE_DATA'

        elif status == 'VALID_RANGE':

            distance = data.get('decision_candidate_m')
            center_x = data.get('box_center_x_px')

            lateral = estimate_lateral(
                distance,
                center_x
            )

            if lateral is not None:

                result['position_status'] = 'ESTIMATED'
                result['lateral_distance_m'] = lateral

                if lateral < -0.1:
                    result['side'] = 'LEFT'

                elif lateral > 0.1:
                    result['side'] = 'RIGHT'

                else:
                    result['side'] = 'CENTER'

        result['mode'] = 'SHADOW_ONLY'
        result['actuation_enabled'] = False

        output = String()
        output.data = json.dumps(result)

        self.publisher.publish(output)

        now_s = now / 1e9

        if now_s - self.last_log_time >= 1.0:

            self.last_log_time = now_s

            self.get_logger().info(
                f"Status={result['position_status']} | "
                f"Side={result['side']} | "
                f"Lateral={result['lateral_distance_m']}"
            )


def main():

    rclpy.init()

    node = PersonPositionLive()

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

import json
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from person_stop_decision import evaluate_stop


class PersonStopDecisionLive(Node):

    def __init__(self):

        super().__init__('person_stop_decision_live')

        self.last_stamp = 0
        self.last_decision = None
        self.last_log_time = 0.0

        self.publisher = self.create_publisher(
            String,
            '/perception/person_stop_decision',
            10
        )

        self.subscription = self.create_subscription(
            String,
            '/perception/person_stop_analysis',
            self.callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            'Person stop decision started'
        )

    def callback(self, msg):

        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return

        if not isinstance(data, dict):
            return

        now = self.get_clock().now().nanoseconds
        stamp = data.get('source_stamp_ns')

        if type(stamp) is not int or stamp <= 0:
            return

        if stamp <= self.last_stamp:
            return

        self.last_stamp = stamp

        source_age = (now - stamp) / 1e9

        if not 0 <= source_age <= 0.5:

            decision = {
                'decision': 'HOLD_REQUIRED',
                'reason': 'STALE_DATA',
                'stop_threshold_m': None,
                'release_threshold_m': None
            }

        else:

            decision = evaluate_stop(data)

        result = {
            **data,
            **decision,
            'decision_source_age_s': source_age,
            'mode': 'SHADOW_ONLY',
            'actuation_enabled': False
        }

        output = String()
        output.data = json.dumps(result)

        self.publisher.publish(output)

        now_s = now / 1e9
        current_decision = result['decision']

        if (
            current_decision != self.last_decision
            or now_s - self.last_log_time >= 1.0
        ):

            self.last_decision = current_decision
            self.last_log_time = now_s

            self.get_logger().info(
                f"Decision={current_decision} | "
                f"Reason={result['reason']} | "
                f"Distance="
                f"{result.get('evaluation_distance_m')} | "
                f"Lateral="
                f"{result.get('lateral_distance_m')} | "
                f"Threshold="
                f"{result.get('stop_threshold_m')}"
            )


def main():

    rclpy.init()

    node = PersonStopDecisionLive()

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

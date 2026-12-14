import json
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from person_risk_zone import classify_zone


class PersonRiskLive(Node):

    def __init__(self):

        super().__init__('person_risk_live')

        self.last_stamp = 0
        self.last_log_time = 0.0
        self.last_zone = None

        self.publisher = self.create_publisher(
            String,
            '/perception/person_risk',
            10
        )

        self.subscription = self.create_subscription(
            String,
            '/perception/person_position',
            self.callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            'Person risk zone estimation started'
        )

    def callback(self, msg):

        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return

        if not isinstance(data, dict):
            return

        stamp = data.get('source_stamp_ns', 0)
        now = self.get_clock().now().nanoseconds

        if type(stamp) is not int or stamp <= 0:
            return

        if stamp <= self.last_stamp:
            return

        self.last_stamp = stamp

        source_age = (now - stamp) / 1e9

        if not 0 <= source_age <= 0.5:
            zone = 'UNCERTAIN'
        else:
            zone = classify_zone(data)

        result = {
            **data,
            'risk_zone': zone,
            'risk_source_age_s': source_age,
            'mode': 'SHADOW_ONLY',
            'actuation_enabled': False
        }

        output = String()
        output.data = json.dumps(result)

        self.publisher.publish(output)

        now_s = now / 1e9

        if (
            zone != self.last_zone
            or now_s - self.last_log_time >= 1.0
        ):

            self.last_log_time = now_s
            self.last_zone = zone

            self.get_logger().info(
                f"Zone={zone} | "
                f"Distance={result.get('filtered_distance_m')} | "
                f"Lateral={result.get('lateral_distance_m')}"
            )


def main():

    rclpy.init()

    node = PersonRiskLive()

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

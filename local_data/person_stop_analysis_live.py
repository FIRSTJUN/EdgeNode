import json
import math
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from morai_ros2_msgs.msg import EgoVehicleStatus

from person_stopping_distance import calculate_stopping_distance


class PersonStopAnalysisLive(Node):

    def __init__(self):

        super().__init__('person_stop_analysis_live')

        self.speed_kmh = None
        self.speed_stamp_ns = None
        self.last_log_time = 0.0

        # 저속 시험 목표 속도
        self.test_speed_kmh = 3.0

        self.publisher = self.create_publisher(
            String,
            '/perception/person_stop_analysis',
            10
        )

        self.ego_subscription = self.create_subscription(
            EgoVehicleStatus,
            '/ego_vehicle_status',
            self.ego_callback,
            qos_profile_sensor_data
        )

        self.risk_subscription = self.create_subscription(
            String,
            '/perception/person_risk',
            self.risk_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            'Person stop analysis started'
        )

    def ego_callback(self, msg):

        vx = msg.velocity.x
        vy = msg.velocity.y

        if not all(math.isfinite(v) for v in (vx, vy)):
            self.speed_kmh = None
            self.speed_stamp_ns = None
            return

        # 수평면 속력: m/s -> km/h
        speed_mps = math.hypot(vx, vy)

        self.speed_kmh = speed_mps * 3.6

        self.speed_stamp_ns = (
            msg.header.stamp.sec * 1000000000
            + msg.header.stamp.nanosec
        )

    def risk_callback(self, msg):

        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return

        if not isinstance(data, dict):
            return

        now = self.get_clock().now().nanoseconds

        risk_stamp = data.get('source_stamp_ns')

        speed_age = (
            (now - self.speed_stamp_ns) / 1e9
            if self.speed_stamp_ns is not None
            else None
        )

        risk_age = (
            (now - risk_stamp) / 1e9
            if type(risk_stamp) is int and risk_stamp > 0
            else None
        )

        result = {
            **data,
            'vehicle_speed_kmh': self.speed_kmh,
            'speed_age_s': speed_age,
            'analysis_status': 'UNCERTAIN',
            'current_stopping_distance_m': None,
            'test_stopping_distance_m': None,
            'mode': 'SHADOW_ONLY',
            'actuation_enabled': False
        }

        if (
            self.speed_kmh is not None
            and speed_age is not None
            and 0 <= speed_age <= 0.5
            and risk_age is not None
            and 0 <= risk_age <= 0.5
        ):

            current = calculate_stopping_distance(
                self.speed_kmh
            )

            test = calculate_stopping_distance(
                max(self.speed_kmh, self.test_speed_kmh)
            )

            if current is not None and test is not None:

                result['analysis_status'] = 'CALCULATED'

                result['current_stopping_distance_m'] = (
                    current['stopping_distance_m']
                )

                result['test_stopping_distance_m'] = (
                    test['stopping_distance_m']
                )

                result['reaction_distance_m'] = (
                    current['reaction_distance_m']
                )

                result['braking_distance_m'] = (
                    current['braking_distance_m']
                )

        output = String()
        output.data = json.dumps(result)

        self.publisher.publish(output)

        now_s = now / 1e9

        if now_s - self.last_log_time >= 1.0:

            self.last_log_time = now_s

            self.get_logger().info(
                f"Status={result['analysis_status']} | "
                f"Speed={self.speed_kmh} | "
                f"StopDistance="
                f"{result['current_stopping_distance_m']} | "
                f"TestDistance="
                f"{result['test_stopping_distance_m']} | "
                f"Zone={result.get('risk_zone')}"
            )


def main():

    rclpy.init()

    node = PersonStopAnalysisLive()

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

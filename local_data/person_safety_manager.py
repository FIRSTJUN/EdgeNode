import json
import math
import time
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String


TIMEOUT_S = 0.5
CLEAR_DURATION_S = 1.0
MIN_CLEAR_FRAMES = 5


class PersonSafetyManager(Node):

    def __init__(self):

        super().__init__('person_safety_manager')

        self.hold = True
        self.reason = 'STARTUP'
        self.last_stamp = None
        self.last_receipt = None
        self.clear_since = None
        self.clear_frames = 0
        self.last_log = None

        self.publisher = self.create_publisher(
            String,
            '/perception/person_safety_state',
            10
        )

        self.subscription = self.create_subscription(
            String,
            '/perception/person_stop_decision',
            self.callback,
            qos_profile_sensor_data
        )

        self.timer = self.create_timer(
            0.1,
            self.watchdog
        )

        self.get_logger().info(
            'Person safety manager started'
        )

    def require_hold(self, reason):

        self.hold = True
        self.reason = reason
        self.clear_since = None
        self.clear_frames = 0

    def callback(self, msg):

        try:

            data = json.loads(msg.data)

            if not isinstance(data, dict):
                raise ValueError('Invalid payload')

        except (ValueError, TypeError):

            self.require_hold('INVALID_MESSAGE')
            return

        now = time.monotonic()
        now_ns = self.get_clock().now().nanoseconds

        stamp = data.get('source_stamp_ns')

        if type(stamp) is not int or stamp <= 0:

            self.require_hold('INVALID_TIMESTAMP')
            return

        age = (now_ns - stamp) / 1e9

        if not 0 <= age <= TIMEOUT_S:

            self.require_hold('STALE_DATA')
            return

        if self.last_stamp is not None:

            if stamp <= self.last_stamp:

                self.require_hold('INVALID_SEQUENCE')
                return

            if (stamp - self.last_stamp) / 1e9 > TIMEOUT_S:

                self.require_hold('SOURCE_GAP')

        if (
            self.last_receipt is not None
            and now - self.last_receipt > TIMEOUT_S
        ):

            self.require_hold('RECEIPT_GAP')

        self.last_stamp = stamp
        self.last_receipt = now

        if data.get('analysis_status') != 'CALCULATED':

            self.require_hold('INVALID_ANALYSIS')
            return

        speed_age = data.get('speed_age_s')
        analysis_age = data.get('decision_source_age_s')

        if not all(
            isinstance(v, (int, float))
            and math.isfinite(v)
            and 0 <= v <= TIMEOUT_S
            for v in (speed_age, analysis_age)
        ):

            self.require_hold('INVALID_AGE')
            return

        # 상위 노드에서 측정한 속도 데이터 나이에
        # 이후 처리 및 전달 지연을 보수적으로 추가
        if speed_age + age > TIMEOUT_S:

            self.require_hold('STALE_SPEED')
            return

        decision = data.get('decision')

        if decision in (
            'STOP_CANDIDATE',
            'HOLD_REQUIRED'
        ):

            self.require_hold(decision)
            return

        clear_candidate = False

        if decision == 'NO_OBSERVATION':

            clear_candidate = (
                data.get('person_count') == 0
                and data.get('status') == 'NO_DETECTION'
            )

        elif decision in ('MONITOR', 'SIDE_MONITOR'):

            distance = data.get('evaluation_distance_m')

            threshold = data.get(
                'release_threshold_m'
                if self.hold
                else 'stop_threshold_m'
            )

            if (
                isinstance(distance, (int, float))
                and isinstance(threshold, (int, float))
                and math.isfinite(distance)
                and math.isfinite(threshold)
                and distance > threshold > 0
                and data.get('status') == 'VALID_RANGE'
            ):

                clear_candidate = True

        if not clear_candidate:

            self.require_hold('CLEAR_NOT_CONFIRMED')
            return

        if not self.hold:

            self.reason = 'MONITORING'
            return

        if self.clear_since is None:

            self.clear_since = stamp
            self.clear_frames = 1

        else:

            self.clear_frames += 1

        clear_duration = (
            stamp - self.clear_since
        ) / 1e9

        if (
            clear_duration >= CLEAR_DURATION_S
            and self.clear_frames >= MIN_CLEAR_FRAMES
        ):

            self.hold = False
            self.reason = 'CLEAR_CANDIDATE_CONFIRMED'

        else:

            self.reason = 'WAITING_CLEAR'

    def watchdog(self):

        now = time.monotonic()
        now_ns = self.get_clock().now().nanoseconds

        age = (
            (now_ns - self.last_stamp) / 1e9
            if self.last_stamp is not None
            else None
        )

        if (
            self.last_receipt is None
            or now - self.last_receipt > TIMEOUT_S
        ):

            self.require_hold('WATCHDOG_TIMEOUT')

        elif age is None or not 0 <= age <= TIMEOUT_S:

            self.require_hold('STALE_SOURCE')

        result = {
            'state': (
                'HOLD' if self.hold
                else 'CLEAR_CANDIDATE'
            ),
            'reason': self.reason,
            'shadow_stop_required': self.hold,
            'source_stamp_ns': self.last_stamp,
            'source_age_s': age,
            'clear_frames': self.clear_frames,
            'mode': 'SHADOW_ONLY',
            'actuation_enabled': False
        }

        msg = String()
        msg.data = json.dumps(result)

        self.publisher.publish(msg)

        log = (result['state'], self.reason)

        if log != self.last_log:

            self.last_log = log

            self.get_logger().info(
                f"State={result['state']} | "
                f"Reason={self.reason}"
            )


def main():

    rclpy.init()

    node = PersonSafetyManager()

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

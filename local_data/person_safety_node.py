import json
import math
import rclpy

from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from morai_ros2_msgs.msg import EgoVehicleStatus

from person_distance_estimator_v3 import estimate_distance
from person_distance_filter import PersonDistanceFilter
from person_lateral_estimator import estimate_lateral
from person_risk_zone import classify_zone
from person_stopping_distance import calculate_stopping_distance
from person_stop_decision import evaluate_stop
from person_safety_manager import PersonSafetyManager


class PersonSafetyNode(PersonSafetyManager):

    def __init__(self):
        super().__init__()

        # 기존 중간 토픽 구독 제거
        self.destroy_subscription(self.subscription)

        self.distance_filter = PersonDistanceFilter(
            window_size=5
        )

        self.last_detection_stamp = 0
        self.speed_kmh = None
        self.speed_stamp_ns = None
        self.test_speed_kmh = 3.0

        self.detection_subscription = self.create_subscription(
            String,
            '/perception/person_detections',
            self.detection_callback,
            qos_profile_sensor_data
        )

        self.ego_subscription = self.create_subscription(
            EgoVehicleStatus,
            '/ego_vehicle_status',
            self.ego_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            'Integrated Person Safety Node READY'
        )

    # 1. 차량 속도 수신
    def ego_callback(self, msg):

        vx = msg.velocity.x
        vy = msg.velocity.y

        if not all(math.isfinite(v) for v in (vx, vy)):
            self.speed_kmh = None
            self.speed_stamp_ns = None
            return

        self.speed_kmh = math.hypot(vx, vy) * 3.6

        self.speed_stamp_ns = (
            msg.header.stamp.sec * 10**9
            + msg.header.stamp.nanosec
        )

    # 2. YOLO 검출 데이터 수신
    def detection_callback(self, msg):

        try:
            self.process_detection(msg)

        except Exception as exc:
            self.distance_filter.reset()
            self.require_hold('PROCESSING_ERROR')

            self.get_logger().error(
                f'Processing error: {exc}'
            )

    def process_detection(self, msg):

        data = json.loads(msg.data)

        if not isinstance(data, dict):
            self.require_hold('INVALID_MESSAGE')
            return

        stamp = data.get('source_stamp_ns', 0)
        now = self.get_clock().now().nanoseconds

        if type(stamp) is not int or stamp <= 0:
            self.require_hold('INVALID_TIMESTAMP')
            return

        if stamp == self.last_detection_stamp:
            return

        if stamp < self.last_detection_stamp:
            self.require_hold('INVALID_SEQUENCE')
            return

        self.last_detection_stamp = stamp

        source_age = (now - stamp) / 1e9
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
            self.require_hold('INVALID_DATA')
            return

        people = [
            box for box in detections
            if isinstance(box, dict)
            and box.get('class_id') == 0
        ]

        # 3. 거리 추정
        if len(people) == 0:

            result = self.distance_filter.update(
                {'status': 'NO_DETECTION'},
                stamp / 1e9
            )

            result['person_count'] = 0

        elif len(people) != 1:

            self.distance_filter.reset()
            self.require_hold(
                'MULTIPLE_PEOPLE_UNSUPPORTED'
            )
            return

        else:

            person = people[0]

            x1, y1, x2, y2 = map(
                float,
                person['box_xyxy']
            )

            height = y2 - y1
            width = x2 - x1

            if (
                not all(
                    math.isfinite(v)
                    for v in (x1, y1, x2, y2)
                )
                or height <= 0
                or width <= 0
            ):
                self.distance_filter.reset()
                self.require_hold('INVALID_BOX')
                return

            estimated = estimate_distance(height)

            filtered = self.distance_filter.update(
                estimated,
                stamp / 1e9
            )

            result = {
                **estimated,
                **filtered,
                'person_count': 1,
                'confidence': person.get('confidence'),
                'box_xyxy': [x1, y1, x2, y2],
                'box_height_px': height,
                'box_width_px': width,
                'box_center_x_px': (x1 + x2) / 2,
                'box_bottom_y_px': y2
            }

        result['source_stamp_ns'] = stamp
        result['source_age_s'] = source_age

        # 4. 좌우 위치 추정
        result['position_status'] = 'UNCERTAIN'
        result['lateral_distance_m'] = None
        result['side'] = 'UNKNOWN'

        if result.get('status') == 'VALID_RANGE':

            lateral = estimate_lateral(
                result.get('decision_candidate_m'),
                result.get('box_center_x_px')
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

        # 5. 위험 영역 판단
        result['risk_zone'] = classify_zone(result)

        # 6. 정지 거리 계산
        now = self.get_clock().now().nanoseconds

        speed_age = (
            (now - self.speed_stamp_ns) / 1e9
            if self.speed_stamp_ns is not None
            else None
        )

        risk_age = (now - stamp) / 1e9

        result.update({
            'vehicle_speed_kmh': self.speed_kmh,
            'speed_age_s': speed_age,
            'analysis_status': 'UNCERTAIN',
            'current_stopping_distance_m': None,
            'test_stopping_distance_m': None,
            'mode': 'SHADOW_ONLY',
            'actuation_enabled': False
        })

        if (
            self.speed_kmh is not None
            and speed_age is not None
            and 0 <= speed_age <= 0.5
            and 0 <= risk_age <= 0.5
        ):

            current = calculate_stopping_distance(
                self.speed_kmh
            )

            test = calculate_stopping_distance(
                max(self.speed_kmh, self.test_speed_kmh)
            )

            if current is not None and test is not None:

                result.update({
                    'analysis_status': 'CALCULATED',
                    'current_stopping_distance_m':
                        current['stopping_distance_m'],
                    'test_stopping_distance_m':
                        test['stopping_distance_m'],
                    'reaction_distance_m':
                        current['reaction_distance_m'],
                    'braking_distance_m':
                        current['braking_distance_m']
                })

        # 7. 정지 여부 결정
        now = self.get_clock().now().nanoseconds
        age = (now - stamp) / 1e9

        if not 0 <= age <= 0.5:
            self.require_hold('STALE_DATA')
            return

        result.update(evaluate_stop(result))
        result['decision_source_age_s'] = age

        # 8. 기존 Safety Manager 로직 재사용
        internal_msg = String()
        internal_msg.data = json.dumps(result)

        super().callback(internal_msg)

    # 9. 기존 Watchdog 유지
    def watchdog(self):

        now = self.get_clock().now().nanoseconds

        if (
            self.speed_stamp_ns is None
            or self.speed_kmh is None
            or not 0 <= (
                now - self.speed_stamp_ns
            ) / 1e9 <= 0.5
        ):
            self.require_hold('STALE_SPEED')

        super().watchdog()


def main():

    rclpy.init()

    node = PersonSafetyNode()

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

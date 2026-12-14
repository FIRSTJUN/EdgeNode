"""Combine school-sign entry with sustained road color and confirmed exit."""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Int64, String
from std_srvs.srv import Trigger


class SchoolZoneState:
    NORMAL = 'NORMAL'
    WAITING_FOR_RED = 'SCHOOL_ZONE_WAITING_FOR_RED'
    RED_CONFIRMED = 'SCHOOL_ZONE_RED_CONFIRMED'
    EXIT_CANDIDATE = 'EXIT_CANDIDATE'
    EXIT_CONFIRMED = 'EXIT_CONFIRMED'
    ACTIVE = (WAITING_FOR_RED, RED_CONFIRMED, EXIT_CANDIDATE)

    def __init__(self):
        self.state = self.NORMAL
        self.last_color = None
        self.gray_since = None

    def sign(self, detected):
        if detected and self.state in (self.NORMAL, self.EXIT_CONFIRMED):
            self.state = self.WAITING_FOR_RED
            self.last_color = self.gray_since = None

    def color(self, label, now_ns):
        if self.state not in self.ACTIVE:
            return
        if self.last_color is not None and not 0 < now_ns - self.last_color <= 700_000_000:
            self.gray_since = None
        self.last_color = now_ns
        if label == 'RED':
            self.state = self.RED_CONFIRMED
            self.gray_since = None
            return
        if self.state == self.WAITING_FOR_RED:
            return
        if label != 'GRAY':
            self.gray_since = None
            self.state = self.RED_CONFIRMED
            return
        if self.gray_since is None:
            self.gray_since = now_ns
        self.state = (self.EXIT_CANDIDATE if now_ns - self.gray_since >= 1_500_000_000
                      else self.RED_CONFIRMED)

    def confirm_exit(self, now_ns):
        if (self.state != self.EXIT_CANDIDATE or self.last_color is None
                or not 0 <= now_ns - self.last_color <= 700_000_000):
            return False
        self.state = self.EXIT_CONFIRMED
        return True


class SchoolZoneManager(Node):
    def __init__(self):
        super().__init__('school_zone_manager')
        self.zone = SchoolZoneState()
        self.state_pub = self.create_publisher(String, '/school_zone/state', 10)
        self.active_pub = self.create_publisher(Bool, '/school_zone/active', 10)
        self.exit_candidate_pub = self.create_publisher(Bool, '/school_zone/exit_candidate', 10)
        self.exit_confirmed_pub = self.create_publisher(Bool, '/school_zone/exit_confirmed', 10)
        self.create_subscription(Bool, '/perception/school_zone/sign_detected', self.on_sign, 10)
        self.create_subscription(String, '/perception/road_color/state', self.on_color, 1)
        self.create_service(Trigger, '/school_zone_manager/confirm_exit', self.on_confirm_exit)
        self.create_subscription(Int64, '/school_zone/relocated', self.on_relocation, 10)
        self.create_timer(.5, self.publish_status)

    def on_relocation(self, msg):
        self.zone = SchoolZoneState()
        self.publish_status()

    def on_sign(self, msg):
        self.zone.sign(msg.data)
        self.publish_status()

    def on_color(self, msg):
        previous = self.zone.state
        self.zone.color(msg.data, self.get_clock().now().nanoseconds)
        if self.zone.state != previous:
            self.publish_status()

    def on_confirm_exit(self, request, response):
        response.success = self.zone.confirm_exit(self.get_clock().now().nanoseconds)
        response.message = ('School-zone exit confirmed' if response.success
                            else 'A fresh RED-to-GRAY exit candidate is required')
        if response.success:
            self.publish_status()
        return response

    def publish_status(self):
        state = self.zone.state
        self.state_pub.publish(String(data=state))
        self.active_pub.publish(Bool(data=state in SchoolZoneState.ACTIVE))
        self.exit_candidate_pub.publish(Bool(data=state == SchoolZoneState.EXIT_CANDIDATE))
        self.exit_confirmed_pub.publish(Bool(data=state == SchoolZoneState.EXIT_CONFIRMED))


def main(args=None):
    rclpy.init(args=args)
    node = SchoolZoneManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

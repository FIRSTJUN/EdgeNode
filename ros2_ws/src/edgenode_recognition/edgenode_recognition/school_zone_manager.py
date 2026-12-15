"""Combine school-sign entry with sustained road color and confirmed exit."""

import json
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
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

    def __init__(self, pavement_exit=False):
        self.pavement_exit = pavement_exit
        self.reentry_armed = False
        self.gray_count = 0
        self.state = self.NORMAL
        self.last_color = None
        self.gray_since = None

        self.position = self.sign_position = self.clear_stamp = None
        self.clear_count = 0
        self.last_pose = None
        self.wait_started = None
        self.dark_start = self.dark_last = None
        self.dark_confirmed = False

    def dark_frame(self, stamp):
        if self.state != self.WAITING_FOR_RED or not self.wait_started:
            return
        if stamp <= self.wait_started:
            self.dark_last = None
            return
        if not self.dark_last or not 0 < stamp-self.dark_last <= 350_000_000:
            self.dark_start = stamp
        self.dark_last = stamp
        if stamp-self.dark_start >= 1_000_000_000:
            self.dark_confirmed = True

    def pose(self, xy, stamp):
        if not all(map(math.isfinite, xy)):
            self.sign_position = None
            return
        if self.position is not None:
            dt = (stamp - self.last_pose) / 1e9
            if not 0 < dt <= .5 or math.dist(xy, self.position) > 1 + 25*dt:
                self.sign_position = None
                self.gray_since = None
        self.position, self.last_pose = xy, stamp

    def sign_clear(self, stamp):
        if self.state == self.RED_CONFIRMED:
            return
        if not stamp or not self.clear_stamp or not 0 < stamp-self.clear_stamp <= 500_000_000:
            self.clear_count = 0
            self.gray_since = None
        if stamp and (not self.clear_stamp or stamp > self.clear_stamp):
            self.clear_count += 1
            self.clear_stamp = stamp
        elif not stamp:
            self.clear_stamp = None

    def sign(self, detected, now_ns=None):
        if detected and self.pavement_exit:
            self.sign_clear(0)
            self.dark_confirmed = False
            self.dark_last = None
            self.wait_started = now_ns
            self.sign_position = (self.position if self.last_pose and now_ns is not None
                                  and 0 <= now_ns-self.last_pose <= 500_000_000 else None)
        if detected and self.state in (self.NORMAL, self.EXIT_CONFIRMED):
            self.state = self.WAITING_FOR_RED
            self.last_color = self.gray_since = None

    def color(self, label, now_ns):
        if self.pavement_exit and self.reentry_armed and label == 'RED':
            self.state = self.RED_CONFIRMED
            self.reentry_armed = False
        if self.state not in self.ACTIVE:
            return
        max_gap = 350_000_000 if self.pavement_exit else 700_000_000
        if self.last_color is not None and not 0 < now_ns - self.last_color <= max_gap:
            self.gray_since = None
        self.last_color = now_ns
        if label == 'RED':
            self.state = self.RED_CONFIRMED
            self.gray_since = None
            return
        if self.state == self.WAITING_FOR_RED:
            # An unconfirmed sign has its own recovery. No clock-only expiry,
            # no release on stale/unknown pavement or discontinuous odometry.
            if not (self.pavement_exit and self.dark_confirmed and label == 'GRAY' and self.sign_position is not None
                    and 0 <= now_ns-self.last_pose <= 500_000_000
                    and math.dist(self.position, self.sign_position) >= 60.
                    and self.clear_count >= 5 and self.clear_stamp > self.wait_started
                    and 0 <= now_ns-self.clear_stamp <= 500_000_000):
                self.gray_since = None
                return
            if self.gray_since is None:
                self.gray_since, self.gray_count = now_ns, 0
            self.gray_count += 1
            if self.gray_count >= 10 and now_ns-self.gray_since >= 2_000_000_000:
                self.state = self.EXIT_CONFIRMED
                self.reentry_armed = True
            return
        if label != 'GRAY':
            self.gray_since = None
            self.state = self.RED_CONFIRMED
            return
        if self.gray_since is None:
            self.gray_since = now_ns
            self.gray_count = 0
        self.gray_count += 1
        if self.pavement_exit:
            if self.gray_count >= 5 and now_ns - self.gray_since >= 600_000_000:
                self.state = self.EXIT_CONFIRMED
                self.reentry_armed = True
            return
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
        self.pavement_exit = self.declare_parameter('morai_pavement_exit', False).value
        self.zone = SchoolZoneState(self.pavement_exit)
        self.last_published = None
        self.diagnostics = self.create_publisher(String, '/school_zone/diagnostics', 10)
        self.state_pub = self.create_publisher(String, '/school_zone/state', 10)
        self.active_pub = self.create_publisher(Bool, '/school_zone/active', 10)
        self.exit_candidate_pub = self.create_publisher(Bool, '/school_zone/exit_candidate', 10)
        self.exit_confirmed_pub = self.create_publisher(Bool, '/school_zone/exit_confirmed', 10)
        self.create_subscription(Bool, '/perception/school_zone/sign_detected', self.on_sign, 10)
        self.create_subscription(String, '/perception/road_color/state', self.on_color, 1)
        self.create_service(Trigger, '/school_zone_manager/confirm_exit', self.on_confirm_exit)
        self.create_subscription(Int64, '/school_zone/relocated', self.on_relocation, 10)
        if self.pavement_exit:
            self.create_subscription(Int64, '/perception/road_color/dark_stamp',
                                     lambda msg: self.zone.dark_frame(msg.data), 10)
            self.create_subscription(Odometry, '/localization/odometry', self.on_pose, qos_profile_sensor_data)
            self.create_subscription(Int64, '/perception/school_zone/sign_clear_stamp',
                                     lambda msg: self.zone.sign_clear(msg.data), 10)
        self.create_timer(.5, self.publish_status)

    def on_relocation(self, msg):
        self.zone = SchoolZoneState(self.pavement_exit)
        self.publish_status()

    def on_pose(self, msg):
        pos = msg.pose.pose.position
        stamp = msg.header.stamp
        self.zone.pose((pos.x, pos.y), stamp.sec * 10**9 + stamp.nanosec)

    def on_sign(self, msg):
        self.zone.sign(msg.data, self.get_clock().now().nanoseconds)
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
        now = self.get_clock().now().nanoseconds
        if self.diagnostics.get_subscription_count():
            zone = self.zone
            self.diagnostics.publish(String(data=json.dumps(dict(
                previous_school_zone_state=self.last_published, school_zone_state=state,
                dark_confirmed=zone.dark_confirmed, sign_clear_count=zone.clear_count,
                sign_detection_age_sec=(now-zone.wait_started)/1e9 if zone.wait_started else None,
                displacement_m=math.dist(zone.position, zone.sign_position) if zone.sign_position else None,
                gray_stable_sec=(now-zone.gray_since)/1e9 if zone.gray_since else 0.,
                exit_confirmed=state == zone.EXIT_CONFIRMED))))
        self.last_published = state
        self.state_pub.publish(String(data=state))
        self.active_pub.publish(Bool(data=state in SchoolZoneState.ACTIVE))
        self.exit_candidate_pub.publish(Bool(data=state == SchoolZoneState.EXIT_CANDIDATE))
        self.exit_confirmed_pub.publish(Bool(data=state == SchoolZoneState.EXIT_CONFIRMED))
        # Planning clears its latch only on the explicit confirmation event.
        if self.pavement_exit and state == SchoolZoneState.EXIT_CONFIRMED:
            self.zone.state = SchoolZoneState.NORMAL
            self.state_pub.publish(String(data=SchoolZoneState.NORMAL))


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

"""Conservative observation gate; never writes route state or drive parameters."""
import math


def angle_error(a, b):
    return abs(math.atan2(math.sin(a-b), math.cos(a-b)))


class AutoProgressRecovery:
    """Require independently fresh sensors and a stable stationary EKF/GPS agreement.

    Distances are metres, angles radians and times monotonic nanoseconds. These
    additional recovery gates do not change any driving safety threshold.
    """
    def __init__(self):
        self.samples = {}
        self.last_stamps = {}
        self.ignored_nonadvancing = {'gps': 0, 'imu': 0}
        self.gps_sequence = 0
        self.last_commit_ns = None
        self.last_commit_pose = None
        self.armed = True
        self.route = None
        self.candidate_key = None
        self.replan_attempt = None
        self.last_check_ns = None
        self.reset_stability()

    def reset_stability(self):
        self.anchor = None
        self.since_ns = None
        self.first_gps_sequence = None

    def receive(self, channel, msg, now, ros_now):
        try:
            stamp = None
            frame = None
            if channel in ('gps', 'imu'):
                stamp = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
                if stamp <= 0:
                    raise ValueError('zero stamp')
                if stamp <= self.last_stamps.get(channel, 0):
                    # Repeated/out-of-order packets are not new observations.
                    # Preserve the last valid sample AND its original age; a
                    # duplicate-only stream still expires through the watchdog.
                    self.ignored_nonadvancing[channel] += 1
                    return
                if not 0 <= (ros_now-stamp)/1e9 < .6:
                    raise ValueError('source stale')
                self.last_stamps[channel] = stamp
                frame = msg.header.frame_id
            if channel == 'gps':
                value = (msg.pose.pose.position.x, msg.pose.pose.position.y)
                if not all(math.isfinite(v) for v in value):
                    raise ValueError('invalid position')
                self.gps_sequence += 1
            elif channel == 'imu':
                q = msg.orientation
                norm = math.hypot(q.x, q.y, q.z, q.w)
                if not math.isfinite(norm) or norm < 1e-12 or msg.orientation_covariance[0] == -1:
                    raise ValueError('invalid orientation')
                x, y, z, w = (v/norm for v in (q.x, q.y, q.z, q.w))
                value = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
                rates = msg.angular_velocity
                if (msg.angular_velocity_covariance[0] == -1
                        or not all(math.isfinite(v) for v in (rates.x, rates.y, rates.z))
                        or math.hypot(rates.x, rates.y, rates.z) > .05):
                    raise ValueError('rotating or invalid gyro')
            elif channel == 'speed':
                value = msg.data
                if not math.isfinite(value) or not 0 <= value*3.6 <= .1:
                    raise ValueError('not stationary')
            elif channel == 'status':
                value = msg.data
                if value != 'EKF_READY':
                    raise ValueError('localization unhealthy')
            else:
                raise ValueError('unknown sensor')
            self.samples[channel] = (value, now, stamp, frame)
        except (ValueError, TypeError, OverflowError, AttributeError):
            self.samples.pop(channel, None)
            self.reset_stability()

    def observe_localization(self, pose):
        if (pose is None or self.anchor is not None and (
                math.dist(pose[:2], self.anchor[:2]) > .3
                or angle_error(pose[2], self.anchor[2]) > math.radians(2))):
            self.reset_stability()

    def observe_motion(self, pose):
        # A successful recovery disarms until genuinely leaving that location.
        if (self.last_commit_pose is not None and pose is not None
                and all(math.isfinite(v) for v in pose)
                and math.dist(pose[:2], self.last_commit_pose[:2]) >= 5):
            self.armed = True

    def check(self, pose, frame, now, ros_now, route, candidate_key=None):
        if self.last_check_ns is not None and not 0 <= now-self.last_check_ns < 600_000_000:
            self.reset_stability()
        self.last_check_ns = now
        if self.route is not route or self.candidate_key != candidate_key:
            self.route = route
            self.candidate_key = candidate_key
            self.reset_stability()
        if not self.armed:
            return 'WAIT_FOR_MOVEMENT_AFTER_RECOVERY'
        if self.last_commit_ns is not None and now-self.last_commit_ns < 5_000_000_000:
            return 'RECOVERY_COOLDOWN'
        for channel in ('gps', 'imu', 'speed', 'status'):
            sample = self.samples.get(channel)
            if sample is None:
                return 'MISSING_OR_INVALID_' + channel.upper()
            _, receive, stamp, _ = sample
            limit = 1.5 if channel == 'status' else .6
            if not 0 <= (now-receive)/1e9 < limit:
                return 'STALE_' + channel.upper()
            if stamp is not None and not 0 <= (ros_now-stamp)/1e9 < .6:
                return 'SOURCE_STALE_' + channel.upper()
        gps = self.samples['gps'][0]
        imu = self.samples['imu'][0]
        if self.samples['gps'][3] != frame:
            return 'GPS_FRAME_MISMATCH'
        if math.dist(gps, pose[:2]) > .5:
            return 'GPS_EKF_POSITION_DISAGREEMENT'
        if angle_error(imu, pose[2]) > math.radians(5):
            return 'IMU_EKF_YAW_DISAGREEMENT'
        # Both independent GPS and EKF positions must stay within 30 cm.
        observation = (*pose, *gps, imu)
        if (self.anchor is None or math.dist(pose[:2], self.anchor[:2]) > .3
                or math.dist(gps, self.anchor[3:5]) > .3
                or angle_error(pose[2], self.anchor[2]) > math.radians(2)
                or angle_error(imu, self.anchor[5]) > math.radians(2)):
            self.anchor = observation
            self.since_ns = now
            self.first_gps_sequence = self.gps_sequence
        if now-self.since_ns < 2_000_000_000 or self.gps_sequence-self.first_gps_sequence < 5:
            return 'STABILIZING'
        return 'READY'

    def begin_replan(self, route, key, now):
        """Bound failed-search load, even if candidate links fluctuate."""
        previous = self.replan_attempt
        if (previous is not None and previous[0] is route and previous[1] == key
                and 0 <= now-previous[2] < 10_000_000_000):
            return False
        self.replan_attempt = (route, key, now)
        return True

    def committed(self, pose, now):
        self.last_commit_pose = pose
        self.last_commit_ns = now
        self.armed = False
        self.reset_stability()

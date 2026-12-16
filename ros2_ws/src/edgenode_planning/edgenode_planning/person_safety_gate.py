import time
import math


INPUT_TIMEOUT_NS = 500_000_000
RECEIPT_TIMEOUT_S = 0.5


def fresh(stamp, now):
    return (
        type(stamp) is int
        and stamp > 0
        and 0 <= now - stamp <= INPUT_TIMEOUT_NS
    )


class PersonSafetyGate:

    def __init__(self):
        self.hold = True
        self.last_stamp = None
        self.last_receipt = None
        self.reason = 'STARTUP'

    def require_hold(self, reason):
        self.hold = True
        self.reason = reason

    def record_state(self, payload, now):

        if not isinstance(payload, dict):
            self.require_hold('INVALID_MESSAGE')
            return

        stamp = payload.get('source_stamp_ns')
        state = payload.get('state')
        stop = payload.get('shadow_stop_required')

        if (
            payload.get('mode') != 'SHADOW_ONLY'
            or payload.get('actuation_enabled') is not False
        ):
            self.require_hold('INVALID_MODE')
            return

        if not fresh(stamp, now):
            self.require_hold('STALE_SOURCE')
            return

        if (
            self.last_stamp is not None
            and stamp < self.last_stamp
        ):
            self.require_hold('INVALID_SEQUENCE')
            return

        previous_stamp = self.last_stamp

        self.last_stamp = stamp
        self.last_receipt = time.monotonic()

        if state == 'HOLD' and stop is True:
            self.require_hold('PERSON_SAFETY_HOLD')
            return

        if (
            state != 'CLEAR_CANDIDATE'
            or stop is not False
        ):
            self.require_hold('INVALID_STATE')
            return

        frames = payload.get('clear_frames')

        if type(frames) is not int or frames < 5:
            self.require_hold('INSUFFICIENT_CLEAR_FRAMES')
            return

        if (
            self.hold
            and previous_stamp is not None
            and stamp <= previous_stamp
        ):
            return

        self.hold = False
        self.reason = 'CLEAR_CANDIDATE'

    def stop_required(
        self, *, now, route, path, pose, pose_stamp
    ):

        if (
            path is None
            or len(path) < 2
            or pose is None
            or not all(map(math.isfinite, pose))
            or not fresh(pose_stamp, now)
        ):
            self.require_hold('INVALID_PATH_OR_POSE')
            return True

        if (
            self.last_receipt is None
            or time.monotonic() - self.last_receipt
            > RECEIPT_TIMEOUT_S
        ):
            self.require_hold('WATCHDOG_TIMEOUT')
            return True

        if not fresh(self.last_stamp, now):
            self.require_hold('STALE_SOURCE')
            return True

        return self.hold
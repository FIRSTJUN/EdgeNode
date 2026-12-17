"""Independent pedestrian speed-cap state machine; no steering or reset APIs."""

import math

from .person_stopping_distance import maximum_safe_speed_kmh


INPUT_TIMEOUT_NS = 500_000_000
CLEAR_DURATION_NS = 1_000_000_000
MIN_CLEAR_FRAMES = 5
APPROACH_PREVIEW_MARGIN_M = 10.0


class PersonSafetyManager:
    STATES = frozenset((
        'CLEAR', 'APPROACH', 'DECELERATING', 'HOLD', 'CLEAR_CONFIRMING'))

    def __init__(self):
        self.state = 'HOLD'
        self.reason = 'STARTUP'
        self.cap_kmh = 0.0
        self.last_stamp_ns = None
        self.clear_since_ns = None
        self.clear_frames = 0
        self.observation = {}

    def require_hold(self, reason):
        self.state = 'HOLD'
        self.reason = str(reason)
        self.cap_kmh = 0.0
        self.clear_since_ns = None
        self.clear_frames = 0

    def _clear_candidate(self, stamp_ns):
        if self.state == 'CLEAR':
            self.reason = 'CLEAR'
            self.cap_kmh = None
            self.clear_since_ns = None
            self.clear_frames = 0
            return
        if self.clear_since_ns is None:
            self.clear_since_ns = stamp_ns
            self.clear_frames = 1
        else:
            self.clear_frames += 1
        if (stamp_ns - self.clear_since_ns >= CLEAR_DURATION_NS
                and self.clear_frames >= MIN_CLEAR_FRAMES):
            self.state = 'CLEAR'
            self.reason = 'CLEAR_CANDIDATE_CONFIRMED'
            self.cap_kmh = None
            self.clear_since_ns = None
            self.clear_frames = 0
        else:
            # Keep the restriction being confirmed. A real stop remains at
            # zero; the loss of an approach-only detection must not create
            # a new stop command when the path is clear.
            self.state = 'CLEAR_CONFIRMING'
            self.reason = 'WAITING_CLEAR'

    def update(self, observation, stamp_ns, now_ns, path_safe):
        if (not isinstance(observation, dict)
                or type(stamp_ns) is not int or stamp_ns <= 0
                or type(now_ns) is not int
                or not 0 <= now_ns - stamp_ns <= INPUT_TIMEOUT_NS):
            self.require_hold('INVALID_OR_STALE_OBSERVATION')
            return self.snapshot(now_ns)
        if self.last_stamp_ns is not None:
            if stamp_ns <= self.last_stamp_ns:
                if stamp_ns < self.last_stamp_ns:
                    self.require_hold('INVALID_SEQUENCE')
                return self.snapshot(now_ns)
            if stamp_ns - self.last_stamp_ns > INPUT_TIMEOUT_NS:
                self.require_hold('SOURCE_GAP')
        self.last_stamp_ns = stamp_ns
        self.observation = dict(observation)
        if not observation.get('valid'):
            self.require_hold(observation.get('reason') or 'INVALID_ANALYSIS')
            return self.snapshot(now_ns)
        if observation.get('collision_risk'):
            self.clear_since_ns = None
            self.clear_frames = 0
            distance = observation.get('evaluation_distance_m')
            speed = observation.get('vehicle_speed_kmh')
            threshold = observation.get('stop_threshold_m')
            if (not all(isinstance(value, (int, float))
                        and not isinstance(value, bool) and math.isfinite(value)
                        for value in (distance, speed, threshold))
                    or distance <= 0 or speed < 0 or threshold <= 0):
                self.require_hold('INVALID_RISK_METRICS')
            elif (observation.get('decision') in
                  ('STOP_CANDIDATE', 'HOLD_REQUIRED')
                  or distance <= threshold):
                self.require_hold(observation.get('reason') or 'PERSON_HOLD')
            else:
                # Begin a smooth upper-bound reduction before the original
                # stop threshold. The original 2.5 m stop margin remains
                # unchanged and still owns the HOLD transition.
                cap = maximum_safe_speed_kmh(
                    distance, extra_margin_m=2.5+APPROACH_PREVIEW_MARGIN_M)
                if cap is None:
                    self.require_hold('INVALID_SPEED_CAP')
                else:
                    self.cap_kmh = max(0.0, cap)
                    self.state = ('DECELERATING'
                                  if self.cap_kmh + 0.5 < speed
                                  else 'APPROACH')
                    self.reason = observation.get('reason') or 'PERSON_APPROACH'
            return self.snapshot(now_ns)
        if observation.get('uncertain'):
            # A far, uncalibrated visible person does not stop a previously
            # clear vehicle merely for being on screen. It can never release
            # an existing pedestrian restriction.
            if self.state == 'CLEAR':
                self.reason = observation.get('reason') or 'FAR_MONITOR'
                self.cap_kmh = None
            else:
                self.require_hold(observation.get('reason') or 'UNCERTAIN_PERSON')
            return self.snapshot(now_ns)
        if not observation.get('clear_candidate'):
            self.require_hold('CLEAR_NOT_CONFIRMED')
        elif not path_safe:
            # A valid D stop remains in the selected plan. Do not latch
            # it a second time on an empty frame or release a real hold.
            if (self.state == 'CLEAR' and observation.get('person_count') == 0
                    and observation.get('traffic_stop') is True):
                return self.snapshot(now_ns)
            self.require_hold('UNDERLYING_PATH_UNSAFE')
        else:
            self._clear_candidate(stamp_ns)
        return self.snapshot(now_ns)

    def watchdog(self, now_ns):
        if (self.last_stamp_ns is None
                or not 0 <= now_ns - self.last_stamp_ns <= INPUT_TIMEOUT_NS):
            self.require_hold('WATCHDOG_TIMEOUT')
        return self.snapshot(now_ns)

    def snapshot(self, now_ns):
        return {
            **self.observation,
            'state': self.state,
            'reason': self.reason,
            'active': self.state != 'CLEAR',
            'cap_kmh': self.cap_kmh,
            'source_stamp_ns': self.last_stamp_ns,
            'source_age_s': ((now_ns-self.last_stamp_ns)/1e9
                             if self.last_stamp_ns is not None else None),
            'clear_frames': self.clear_frames,
            'clear_duration_s': ((self.last_stamp_ns-self.clear_since_ns)/1e9
                                 if self.clear_since_ns is not None
                                 and self.last_stamp_ns is not None else 0.0),
        }

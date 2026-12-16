"""Asymmetric filter: approaching risk is immediate; release is delayed."""

from collections import deque
import math
import statistics


class PersonDistanceFilter:
    def __init__(self, window_size=5):
        self.history = deque(maxlen=window_size)
        self.filtered_distance = None
        self.last_stamp = None

    def reset(self):
        self.history.clear()
        self.filtered_distance = None
        self.last_stamp = None

    def update(self, result, stamp):
        status = result.get('status', 'INVALID')
        distance = result.get('decision_candidate_m')
        if not isinstance(stamp, (int, float)) or not math.isfinite(stamp):
            return self.output('INVALID_TIMESTAMP')
        if self.last_stamp is not None:
            if stamp <= self.last_stamp:
                return self.output('INVALID_TIMESTAMP')
            if stamp - self.last_stamp > 0.5:
                self.history.clear()
                self.filtered_distance = None
        self.last_stamp = stamp
        if status != 'VALID_RANGE':
            self.history.clear()
            if status == 'NEAR_RANGE':
                self.filtered_distance = None
            return self.output(status)
        if (not isinstance(distance, (int, float))
                or not math.isfinite(distance) or distance <= 0):
            return self.output('INVALID')
        self.history.append(distance)
        if self.filtered_distance is None or distance < self.filtered_distance:
            self.filtered_distance = distance
            self.history.clear()
            self.history.append(distance)
        elif len(self.history) == self.history.maxlen:
            self.filtered_distance = min(distance, statistics.median(self.history))
        return self.output('VALID_RANGE')

    def output(self, status):
        return {
            'status': status,
            'filtered_distance_m': self.filtered_distance,
            'history_size': len(self.history),
        }

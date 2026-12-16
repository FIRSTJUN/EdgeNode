"""Pure bounded metrics used by the ROS diagnostics node."""

from collections import deque
import math
import statistics


def percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1,
                       max(0, math.ceil(fraction * len(ordered)) - 1))]


class StreamStats:
    """Separate producer timestamps, DDS receipt times and observed ages."""

    def __init__(self, history=512):
        self.source_gaps_ms = deque(maxlen=history)
        self.receive_gaps_ms = deque(maxlen=history)
        self.ages_ms = deque(maxlen=history)
        self.last_source_ns = None
        self.last_receive_ns = None
        self.duplicates = 0
        self.out_of_order = 0
        self.estimated_missing = 0
        self.samples = 0

    def observe(self, source_ns, receive_ns):
        self.samples += 1
        if self.last_receive_ns is not None:
            self.receive_gaps_ms.append((receive_ns - self.last_receive_ns) / 1e6)
        self.last_receive_ns = receive_ns
        if type(source_ns) is not int or source_ns <= 0:
            return
        self.ages_ms.append((receive_ns - source_ns) / 1e6)
        if self.last_source_ns is not None:
            delta = source_ns - self.last_source_ns
            if delta == 0:
                self.duplicates += 1
            elif delta < 0:
                self.out_of_order += 1
            else:
                gap_ms = delta / 1e6
                baseline = (statistics.median(self.source_gaps_ms)
                            if len(self.source_gaps_ms) >= 5 else None)
                if baseline and gap_ms > 1.5 * baseline:
                    self.estimated_missing += max(0, round(gap_ms / baseline) - 1)
                self.source_gaps_ms.append(gap_ms)
        self.last_source_ns = max(source_ns, self.last_source_ns or source_ns)

    @staticmethod
    def summary(values):
        return {
            'latest_ms': values[-1] if values else None,
            'average_ms': statistics.fmean(values) if values else None,
            'p95_ms': percentile(values, .95),
            'maximum_ms': max(values) if values else None,
        }

    def snapshot(self):
        baseline = (statistics.median(self.source_gaps_ms)
                    if len(self.source_gaps_ms) >= 5 else None)
        return {
            'samples': self.samples,
            'source_interval': self.summary(self.source_gaps_ms),
            'receive_interval': self.summary(self.receive_gaps_ms),
            'receive_age': self.summary(self.ages_ms),
            'duplicate_timestamps': self.duplicates,
            'out_of_order_timestamps': self.out_of_order,
            'estimated_missing_frames': self.estimated_missing,
            'missing_estimate_basis': (
                None if baseline is None else
                {'median_source_interval_ms': baseline,
                 'gap_threshold_multiplier': 1.5}),
        }


class EventBuffer:
    def __init__(self, before_samples=100, after_ns=5_000_000_000):
        self.ring = deque(maxlen=before_samples)
        self.after_ns = after_ns
        self.active = None

    def append(self, snapshot):
        self.ring.append(snapshot)
        if self.active is not None:
            self.active['after'].append(snapshot)

    def trigger(self, event, now_ns, snapshot):
        row = {'event': event, 'ros_stamp_ns': now_ns,
               'snapshot': snapshot}
        if self.active is None:
            self.active = {
                'first_event': row,
                'before': list(self.ring),
                'after': [],
                'events': [row],
                'deadline_ns': now_ns + self.after_ns,
            }
            return True
        self.active['events'].append(row)
        return False

    def due(self, now_ns):
        if self.active is None or now_ns < self.active['deadline_ns']:
            return None
        result, self.active = self.active, None
        return result

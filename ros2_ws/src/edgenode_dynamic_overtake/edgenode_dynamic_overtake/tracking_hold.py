"""D-only STOP interlock for a fresh raw frame with unusable tracking.

Raw sensor freshness and derived tracking permission are independent.  A
same-source tracking rejection may advance the genuine raw clock, but it must
first close every positive target-speed publication path.  Cross-topic DDS
ordering also means that an older ready atomic snapshot cannot supersede a
newer unready health observation.
"""
import math
import threading


def _integer(value):
    return type(value) is int


def _finite_number(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


class TrackingHoldState:
    """Shared source watermark and outer target-speed publication gate."""

    def __init__(self):
        self.lock = threading.RLock()
        self.active = False
        self.validation_required = False
        self.stop_required = False
        self.events = 0
        self.validation_cycles = 0
        self.clamped_nonzero_speeds = 0
        self.stale_health_ignored = 0
        self.generation = 0
        self.last_source_ns = None
        self.last_reason = ''
        self.last_origin = ''
        self.last_zero_published_ns = None
        self.held_session = None
        self.highest_unready_source_ns = None
        self.validation_source_ns = None
        self.validation_session = None
        self.validation_generation = None
        self.released_source_ns = None

    @property
    def publication_blocked(self):
        return self.stop_required and self.lateral_permission_blocked

    @property
    def lateral_permission_blocked(self):
        return self.active or self.validation_required

    def activate(self, value, origin, now_ns, *, stop_required=True):
        source = value.get('source_stamp_ns') if isinstance(value, dict) else None
        session = value.get('tracker_session_id') if isinstance(value, dict) else None
        reason = ((value.get('reason') if isinstance(value, dict) else None)
                  or 'D_TRACKING_SOURCE_UNAVAILABLE')
        with self.lock:
            key = (source, session, reason)
            previous = (self.last_source_ns, self.held_session,
                        self.last_reason)
            if key != previous:
                self.events += 1
                self.generation += 1
            # source_stamp_ns belongs to the unchanged MORAI source clock,
            # not to a tracker process session.  A session change therefore
            # cannot erase a newer cross-topic STOP watermark.
            if _integer(source):
                highest = self.highest_unready_source_ns
                self.highest_unready_source_ns = (source if highest is None
                    else max(highest, source))
            self.active = True
            self.stop_required = bool(stop_required)
            self.validation_required = False
            self.validation_source_ns = None
            self.validation_session = None
            self.validation_generation = None
            self.last_source_ns = source
            self.last_reason = str(reason)
            self.last_origin = str(origin)
            self.held_session = session
            self.last_zero_published_ns = now_ns

    def note_stale_health(self, source_ns):
        with self.lock:
            self.stale_health_ignored += 1
            self.last_stale_health_source_ns = source_ns

    def begin_atomic_validation(self, value):
        """Keep output closed until one complete plan validates this atomic."""
        if not isinstance(value, dict) or value.get('ready') is not True:
            return False
        source = value.get('source_stamp_ns')
        session = value.get('tracker_session_id')
        if not _integer(source):
            return False
        with self.lock:
            if not self.lateral_permission_blocked:
                return False
            if (self.validation_required
                    and self.validation_source_ns is not None
                    and source <= self.validation_source_ns):
                return False
            if (self.highest_unready_source_ns is not None
                    and source <= self.highest_unready_source_ns):
                return False
            self.active = False
            self.validation_required = True
            self.validation_source_ns = source
            self.validation_session = session
            self.validation_generation = self.generation
            return True

    def finish_validation(self, source_ns, session):
        with self.lock:
            if (self.active or not self.validation_required
                    or source_ns != self.validation_source_ns
                    or session != self.validation_session
                    or self.validation_generation != self.generation):
                return False
            self.validation_required = False
            self.stop_required = False
            self.validation_cycles += 1
            self.released_source_ns = source_ns
            return True

    def snapshot(self):
        with self.lock:
            return dict(
                active=self.active,
                validation_required=self.validation_required,
                stop_required=self.stop_required,
                lateral_permission_blocked=self.lateral_permission_blocked,
                publication_blocked=self.publication_blocked,
                events=self.events,
                validation_cycles=self.validation_cycles,
                clamped_nonzero_speeds=self.clamped_nonzero_speeds,
                stale_health_ignored=self.stale_health_ignored,
                generation=self.generation,
                last_source_ns=self.last_source_ns,
                last_reason=self.last_reason,
                last_origin=self.last_origin,
                last_zero_published_ns=self.last_zero_published_ns,
                held_session=self.held_session,
                highest_unready_source_ns=self.highest_unready_source_ns,
                validation_source_ns=self.validation_source_ns,
                validation_session=self.validation_session,
                validation_generation=self.validation_generation,
                released_source_ns=self.released_source_ns,
                zero_precedes_raw_admission=True,
                positive_permission=not self.publication_blocked,
                lateral_permission=not self.lateral_permission_blocked,
            )


class TrackingHoldOutputs:
    """Outermost speed gate; a late plan cannot overwrite the STOP target.

    The already committed/reference path deliberately continues to refresh:
    tracking rejection removes motion permission, not the safe stop reference.
    """

    def __init__(self, speed_publisher, state):
        self.speed = _HeldSpeedPublisher(speed_publisher, state)


class _HeldSpeedPublisher:
    def __init__(self, publisher, state):
        self.publisher = publisher
        self.state = state

    def __getattr__(self, name):
        return getattr(self.publisher, name)

    def publish(self, message):
        with self.state.lock:
            value = getattr(message, 'data', None)
            if (self.state.publication_blocked
                    and (not _finite_number(value) or value != 0.)):
                self.state.clamped_nonzero_speeds += 1
                zero = type(message)()
                zero.data = 0.
                return self.publisher.publish(zero)
            return self.publisher.publish(message)

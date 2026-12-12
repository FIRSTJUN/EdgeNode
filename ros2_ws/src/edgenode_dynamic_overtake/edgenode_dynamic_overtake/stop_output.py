"""D STOP output: zero target precedes loss of a drivable reference.

The preserved planner publishes an empty safety path before diagnostics and
its final FSM/target update. D must not leave a positive target in that gap.
No empty path is suppressed, populated, restamped or reclassified here.
"""
from std_msgs.msg import Float32


class StopBeforeEmptyPathPublisher:
    def __init__(self, publisher, target_speed_publisher):
        self.publisher = publisher
        self.target_speed_publisher = target_speed_publisher

    def __getattr__(self, name):
        return getattr(self.publisher, name)

    def publish(self, message):
        if len(message.poses) >= 2:
            return self.publisher.publish(message)
        # Install below NormalOutputs: its pending path must be discarded by
        # the caller before this direct zero, never flushed by a STOP target.
        try:
            self.target_speed_publisher.publish(Float32(data=0.))
        finally:
            # An unavailable target publisher must not swallow the original
            # empty-path STOP, which independently brakes the real Control.
            result = self.publisher.publish(message)
        return result

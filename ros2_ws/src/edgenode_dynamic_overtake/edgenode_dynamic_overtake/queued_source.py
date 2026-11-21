"""Cancel an expired NORMAL calculation before admitting a queued original.

No checked geometry can borrow the new frame's age. The owner discards the
calculation, admits the real message through the original guard, and only a
later complete validation can publish motion. Real gaps/faults still stop.
"""
import json
from .snapshot_wire import decode_snapshot
from edgenode_planning.sensor_readiness import READY


class ObservedPathPublisher:
    """Record publication; never buffer, restamp or suppress any command."""
    def __init__(self,publisher,owner):self.publisher=publisher;self.owner=owner
    def __getattr__(self,name):return getattr(self.publisher,name)
    def publish(self,message):
        if getattr(self.owner,'_d_normal_transaction',False) and message.poses:
            self.owner._d_transaction_path_published=True
        return self.publisher.publish(message)


class NormalOutputs:
    """Stage a NORMAL path until the preserved final speed gate completes.

    STOP paths and zero speed always pass immediately. Positive paths keep
    their original headers/geometry. An expired transaction can be cancelled
    without ever lending its pending path a newer observation timestamp.
    Active maneuvers and the default disabled mode retain their old ordering.
    """
    def __init__(self,path_publisher,speed_publisher,owner):
        self.owner=owner;self.pending=None
        self.path=_PendingPath(path_publisher,owner,self)
        self.speed=_GatedSpeed(speed_publisher,self)
    def discard(self):self.pending=None
    def flush(self):
        pending=self.pending;self.pending=None
        if pending is not None:ObservedPathPublisher.publish(self.path,pending)


class _PendingPath(ObservedPathPublisher):
    def __init__(self,publisher,owner,outputs):
        super().__init__(publisher,owner);self.outputs=outputs
    def publish(self,message):
        if getattr(self.owner,'_d_normal_transaction',False) and message.poses:
            self.outputs.pending=message
            return
        self.outputs.discard()
        return super().publish(message)


class _GatedSpeed:
    def __init__(self,publisher,outputs):self.publisher=publisher;self.outputs=outputs
    def __getattr__(self,name):return getattr(self.publisher,name)
    def publish(self,message):
        outputs=self.outputs
        if message.data<=0.:
            # Zero cannot wait for any validation, parsing or publication.
            result=self.publisher.publish(message)
            outputs.flush()
            return result
        if outputs.pending is not None:
            owner=outputs.owner
            reason=owner.sensor_reason(owner.get_clock().now().nanoseconds)
            if reason:
                outputs.discard();owner.stop_for_sensor(reason)
                return
            outputs.flush()
        return self.publisher.publish(message)


def contiguous_original(message, *, wire_format, source_ns, session, now_ns, fingerprint):
    try:
        frame=json.loads(decode_snapshot(message.data,expected=wire_format))
        status=frame['status'];tracks=frame['d_tracking_snapshot'];new=status['source_stamp_ns']
        return bool(type(source_ns)is int and type(new)is int
            and 0<new-source_ns<=350_000_000
            and 0<=now_ns-new<=500_000_000
            and status['session_id']==session
            and status['state']in READY
            and 0<=now_ns-status['frame_received_ns']<=500_000_000
            and 0<=now_ns-status['published_ns']<=500_000_000
            and tracks.get('ready') is True
            and tracks.get('source_stamp_ns')==new
            and tracks.get('implementation_sha256')==fingerprint)
    except (ValueError,TypeError,KeyError,AttributeError):
        return False

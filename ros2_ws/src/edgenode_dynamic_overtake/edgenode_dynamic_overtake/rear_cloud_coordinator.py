"""D three-view scheduling over the unchanged calibrated CDR coordinator."""
import rclpy
from std_msgs.msg import String
from .cloud_coordinator import CloudCoordinator
from .paired_clouds import CloudPairSchedule


class ThreeViewCloudSchedule(CloudPairSchedule):
    def acknowledge(self,kind,stamp,ready):
        if kind=='rear':
            if self.inflight is not None and ready and self.inflight['roof']==stamp:
                self.inflight['done'].add('rear')
        else:super().acknowledge(kind,stamp,ready)

    def take(self,now):
        if self.inflight is not None:
            if self.inflight['done']!={'main','roof','rear'}:
                if now-self.inflight['sent_ns']<=350_000_000:return None
                self.timeouts+=1
            self.inflight=None
        # Original source selection, 20ms pairing, .15s admission, complete
        # CDR files, integrity checks and .35s processing deadline survive.
        return super().take(now)


class PipelinedThreeViewCloudSchedule(ThreeViewCloudSchedule):
    """Overlap detector work without changing source admission or joining.

    A slow rear ROI must not prevent the other detectors from starting the
    next complete original epoch. At most two epochs can be outstanding;
    the tracker still accepts only a complete, source-matched triple.
    """
    def __init__(self):
        super().__init__()
        self.flights=[]

    def acknowledge(self,kind,stamp,ready):
        if not ready or kind not in ('main','roof','rear'):return
        for flight in self.flights:
            if flight['roof' if kind=='rear' else kind]==stamp:
                flight['done'].add(kind)

    def take(self,now):
        remaining=[]
        for flight in self.flights:
            if flight['done']=={'main','roof','rear'}:continue
            if now-flight['sent_ns']>350_000_000:
                self.timeouts+=1
            else:remaining.append(flight)
        self.flights=remaining
        self.inflight=self.flights[0] if self.flights else None
        if len(self.flights)>=2:return None
        # Reuse the certified original pair selector: .15s source admission,
        # 20ms main/roof tolerance, monotonically increasing original sources.
        self.inflight=None
        pair=CloudPairSchedule.take(self,now)
        if pair is not None:self.flights.append(self.inflight)
        self.inflight=self.flights[0] if self.flights else None
        return pair


class ThreeViewCloudCoordinator(CloudCoordinator):
    def __init__(self):
        super().__init__()
        self.schedule=PipelinedThreeViewCloudSchedule()
        from .epoch_ingress import install_pair_publishers
        install_pair_publishers(self)
        self.create_subscription(String,'/perception/rear_lidar_frame',lambda msg:self.ack('rear',msg),5)

    def status(self):
        import json
        from .provenance import implementation_sha256
        self.status_pub.publish(String(data=json.dumps(dict(
            mode='BOUNDED_TWO_EPOCH_ORIGINAL_THREE_VIEW_PIPELINE',
            implementation_sha256=implementation_sha256(),
            published_ns=self.get_clock().now().nanoseconds,pairs_sent=self.sent,
            errors=self.errors,processing_timeouts=self.schedule.timeouts,
            maximum_inflight_epochs=2,
            inflight=[dict(flight,done=sorted(flight['done'])) for flight in self.schedule.flights],
            original_source_clocks_and_all_points_unchanged=True,
            sensor_configuration_changed=False,vehicle_commands_published=False))))


def main(args=None):
    rclpy.init(args=args);node=ThreeViewCloudCoordinator()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()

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


class ThreeViewCloudCoordinator(CloudCoordinator):
    def __init__(self):
        super().__init__()
        self.schedule=ThreeViewCloudSchedule()
        self.create_subscription(String,'/perception/rear_lidar_frame',lambda msg:self.ack('rear',msg),5)


def main(args=None):
    rclpy.init(args=args);node=ThreeViewCloudCoordinator()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()

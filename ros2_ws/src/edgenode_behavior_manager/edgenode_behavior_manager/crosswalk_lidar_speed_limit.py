"""Fail-safe adapter for the independent LiDAR crosswalk speed ceiling."""

from .pedestrian_speed_limit import PedestrianSpeedLimit


class CrosswalkLidarSpeedLimit(PedestrianSpeedLimit):
    def __init__(self, timeout_sec=.75, maximum_cap_kmh=80.):
        super().__init__(source='crosswalk_lidar', timeout_sec=timeout_sec,
                         maximum_cap_kmh=maximum_cap_kmh)

    def motion_blocked(self, now_ns):
        """Prevent lateral/overtake handoff while crosswalk risk owns a cap."""
        cap = self.cap(now_ns)
        return cap is not None and self.state != 'CLEAR'

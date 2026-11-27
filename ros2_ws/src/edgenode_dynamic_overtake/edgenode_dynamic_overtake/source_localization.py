"""D opt-in GPS/IMU source velocity, preserving the completed B filter.

Reported simulator speed can use a different motion clock from ROS source
stamps. GPS displacement already measures velocity in those source units.
Reuse B's GPS/IMU callbacks, Q/R, reset and freshness guards; never fuse the
reported physical speed as source-clock velocity. No Ego position or Actor
API enters the filter.
"""
import base64
from collections import deque
import json
import math
import os
from pathlib import Path
import time

import rclpy
from builtin_interfaces.msg import Time
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.serialization import serialize_message
from std_msgs.msg import String
from edgenode_static20_experiment.source_time_localization import SourceTimeLocalizationNode,source_ns
from edgenode_static20_experiment.provenance import implementation_sha256 as b_sha
from .provenance import implementation_sha256

BASIS='GPS_IMU_SOURCE_MOTION_V1'


class SourceGPSLocalizationNode(SourceTimeLocalizationNode):
    def __init__(self):
        self._d_gps_velocity_ns=None
        self._d_gps_velocity_epochs=deque(maxlen=8)
        self._d_pending_imu_odometry_ns=None
        self._d_last_odometry_source_ns=None
        self._d_late_gps_odometry_completions=0
        self._d_trace=None
        super().__init__()
        self.declare_parameter('d_localization_velocity_basis',BASIS,ParameterDescriptor(read_only=True))
        self.declare_parameter('d_localization_trace_file','',ParameterDescriptor(read_only=True))
        if self.get_parameter('d_localization_velocity_basis').value!=BASIS:
            raise ValueError('Unsupported D localization velocity basis')
        if not self.gps_velocity_update_enabled:
            raise ValueError('D source velocity requires the existing GPS velocity updates')
        name=self.get_parameter('d_localization_trace_file').value
        if name:self._d_trace=Path(name).open('x')

    def _trace_input(self,kind,message,began):
        if self._d_trace is None:return
        row=dict(kind=kind,source_ns=source_ns(message),callback_began_ns=began,
            callback_ended_ns=time.monotonic_ns(),ros_ns=self.get_clock().now().nanoseconds,
            original_cdr_base64=base64.b64encode(serialize_message(message)).decode(),
            state_source_ns=self.ekf.last_output_ns,gps_velocity_source_ns=self._d_gps_velocity_ns,
            state=self.ekf.get_state().tolist()if self.ekf.initialized else None,
            covariance=self.ekf.get_covariance().tolist()if self.ekf.initialized else None)
        self._d_trace.write(json.dumps(row,separators=(',',':'))+'\n')
        self._d_trace.flush()

    def vehicle_velocity_callback(self,message):
        began=time.monotonic_ns()
        try:
            stamp=source_ns(message);speed=math.hypot(message.velocity.x,message.velocity.y)
            if (stamp<=0 or not math.isfinite(speed)or not 0<=speed<=60
                    or self._source_velocity_ns is not None and stamp<=self._source_velocity_ns):return
            # Retain B's additional fresh original Ego stream requirement.
            # This stamp grants no measurement update and renews no GPS epoch.
            self._source_velocity_ns=stamp
        finally:self._trace_input('reported_speed_not_fused',message,began)

    def gps_callback(self,message):
        began=time.monotonic_ns()
        try:
            result=super().gps_callback(message)
            stamp=source_ns(message)
            if 'gps_velocity'in self.ekf.events.get(stamp,{}):self._d_gps_velocity_epochs.append(stamp)
            self._complete_pending_imu_after_gps(stamp)
            return result
        finally:self._trace_input('gps',message,began)

    def imu_callback(self,message):
        began=time.monotonic_ns()
        try:return super().imu_callback(message)
        finally:self._trace_input('imu',message,began)

    def _commit_reset(self,x,y,stamp_ns):
        self._d_gps_velocity_ns=None
        self._d_gps_velocity_epochs.clear()
        self._d_pending_imu_odometry_ns=None
        return super()._commit_reset(x,y,stamp_ns)

    def _source_freshness_faults(self,now_ns):
        rows=(('gps',getattr(self,'_valid_gps_stamp_ns',None)),
              ('imu',self._source_imu_ns),('reported_speed',self._source_velocity_ns))
        return tuple(name for name,stamp in rows if stamp is None or
            not -.05<=(now_ns-stamp)/1e9<=.6)

    def _complete_pending_imu_after_gps(self,gps_ns):
        """Complete one real IMU epoch when its sole missing input arrives.

        MORAI can deliver equal-source IMU just before GPS.  If the preceding
        GPS has crossed the unchanged .6 s gate, the IMU state is validly
        computed but its Odometry publication is withheld.  A subsequent
        original GPS at that exact same IMU epoch may complete it once.
        No timestamp is synthesized and future GPS cannot enter an older pose.
        """
        pending=self._d_pending_imu_odometry_ns
        if (type(pending)is not int or type(gps_ns)is not int or gps_ns!=pending
                or not self.ekf.initialized or getattr(self,'_reset_pending',False)
                or self.ekf.last_output_ns!=pending
                or self._d_last_odometry_source_ns is not None
                and pending<=self._d_last_odometry_source_ns
                or getattr(self,'_valid_gps_stamp_ns',None)!=gps_ns
                or not {'gps','imu'}<=self.ekf.events.get(pending,{}).keys()
                or not all(math.isfinite(value)for value in self.ekf.get_state())
                or not all(math.isfinite(value)for value in self.ekf.get_covariance().flat)):
            return False
        # The source-time EKF already records late observations and replays
        # them with its unchanged Q/R/history equations.  Re-evaluate only the
        # still-current real IMU epoch, then run the original three-stream
        # freshness gate before publishing its original source stamp.
        self.ekf._replay(pending)
        self._publish_ekf_odometry(Time(
            sec=pending//1_000_000_000,nanosec=pending%1_000_000_000))
        completed=self._d_last_odometry_source_ns==pending
        if completed:self._d_late_gps_odometry_completions+=1
        return completed

    def _publish_ekf_odometry(self,stamp):
        epoch=stamp.sec*10**9+stamp.nanosec
        # Diagnostics name only a source speed already applied to this state.
        # GPS-derived speed remains the original optional pseudo-measurement;
        # a missing update never renews a source epoch or reduces covariance.
        applied=[ns for ns in self._d_gps_velocity_epochs if ns<=epoch]
        self._d_gps_velocity_ns=max(applied)if applied else None
        faults=self._source_freshness_faults(self.get_clock().now().nanoseconds)
        result=super()._publish_ekf_odometry(stamp)
        if self._pose_source_reason=='':
            self._d_last_odometry_source_ns=epoch
            self._d_pending_imu_odometry_ns=None
        elif (self._pose_source_reason=='SOURCE_EPOCH_STALE_OR_UNAVAILABLE'
              and faults==('gps',)and self.ekf.last_output_ns==epoch):
            self._d_pending_imu_odometry_ns=epoch
        else:self._d_pending_imu_odometry_ns=None
        return result

    def publish_source_time(self):
        value=dict(mode=BASIS,implementation_sha256=implementation_sha256(),
            base_localization_implementation_sha256=b_sha(),state_source_ns=self.ekf.last_output_ns,
            gps_source_ns=self._source_gps_ns,imu_source_ns=self._source_imu_ns,
            gps_velocity_source_ns=self._d_gps_velocity_ns,
            reported_speed_source_ns=self._source_velocity_ns,reported_speed_fused=False,
            gps_speed_is_optional_pseudomeasurement=True,
            pending_imu_odometry_source_ns=self._d_pending_imu_odometry_ns,
            last_odometry_source_ns=self._d_last_odometry_source_ns,
            late_gps_odometry_completions=self._d_late_gps_odometry_completions,
            late_gps_completion_restamps_source=False,
            source_freshness_limits_changed=False,
            reason=self._pose_source_reason,history_events=len(self.ekf.events),
            dropped_before_history=self.ekf.dropped_before_history,
            filter_equations_and_noise_unchanged=True,absolute_ego_position_used=False,actor_api_used=False)
        self.source_time_pub.publish(String(data=json.dumps(value,sort_keys=True)))

    def destroy_node(self):
        try:
            if self._d_trace is not None:
                self._d_trace.flush();os.fsync(self._d_trace.fileno());self._d_trace.close();self._d_trace=None
        finally:result=super().destroy_node()
        return result


def main(args=None):
    rclpy.init(args=args);node=SourceGPSLocalizationNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()

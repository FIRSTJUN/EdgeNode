"""Read-only adapter for existing lane_occupancy packets. No detector or node.

The existing static controlled-MORAI qualification alone does not qualify a
time-parameterized maneuver or dynamic prediction. The Planning validator keeps
those missing inputs UNKNOWN rather than converting existing booleans to trust.
"""
from edgenode_planning.avoidance_collision import AvoidanceCollisionValidator
from .apf_simple_evidence import load_simple_evidence,runtime_evidence_errors
from .lidar_visibility import in_sensor_view


def validate_recorded_path(path,packet,request,now):
    return AvoidanceCollisionValidator(sensor_view=in_sensor_view,
        qualification_loader=load_simple_evidence,runtime_errors=runtime_evidence_errors).evaluate(path,packet,request,now)

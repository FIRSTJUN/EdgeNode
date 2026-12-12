"""Exact normal Global Path support after a completed paired-lane return.

The lateral corridor/return limit is NEVER extended. Only the unchanged
native handoff preview may use the saved route's exact successor vertices.
Map/body/controller checks must still certify the complete resulting path.
"""
from copy import copy
import math
from edgenode_planning.lane_geometry import arc
from edgenode_planning.lattice_path import center_suffix

MAXIMUM_NATIVE_HANDOFF_EXTENSION_M=16.


def with_native_handoff(pair,global_reference,extension_m):
    if (not math.isfinite(extension_m) or
            not 0.<extension_m<=MAXIMUM_NATIVE_HANDOFF_EXTENSION_M):
        raise ValueError('D_NATIVE_HANDOFF_EXTENSION_INVALID')
    endpoint=pair.original[-1]
    matches=[i for i,p in enumerate(global_reference) if math.dist(p[:2],endpoint[:2])<=1e-6]
    if len(matches)!=1 or matches[0]+1>=len(global_reference):
        raise ValueError('D_GLOBAL_NATIVE_HANDOFF_ENDPOINT_UNPROVEN')
    source_index=matches[0];suffix=global_reference[source_index:];available=arc(suffix)[-1]
    if available<=0.:raise ValueError('D_GLOBAL_NATIVE_HANDOFF_SUFFIX_UNPROVEN')
    tail=center_suffix(suffix,0.,min(extension_m,available))
    result=copy(pair);result.native_handoff_reference=tuple(pair.original)+tuple(tail[1:])
    result.native_handoff_evidence=dict(basis='EXACT_ACTIVE_GLOBAL_PATH_SUCCESSOR_AFTER_PAIRED_RETURN',
        original_endpoint=tuple(endpoint),global_path_endpoint_index=source_index,
        paired_lateral_limit_s=pair.length,extension_m=arc(tail)[-1],
        original_waypoints_preserved=True,no_lateral_permission_beyond_pair=True)
    return result

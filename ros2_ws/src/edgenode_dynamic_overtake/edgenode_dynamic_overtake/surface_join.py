"""Same D surface-association predicate, with cheap overlap checked first.

No mapped same-body test can make disjoint measured surfaces overlap. Avoid
map projections for those pairs; retain the exact intersection and body gates.
The calibrated shared_view implementation remains available as the reference.
"""
import numpy as np
from shapely.geometry import Polygon
from shapely.ops import unary_union
from edgenode_dynamic_tracking.kinematics import Observation


def join_shared_surfaces(main, roof, matcher, length, width, *,
                         main_provenance=None, roof_provenance=None,
                         return_provenance=False):
    from .view_tracker import joint_surface_support
    provenance_enabled = (main_provenance is not None
                          or roof_provenance is not None
                          or return_provenance)
    if provenance_enabled and (main_provenance is None
            or roof_provenance is None
            or len(main_provenance) != len(main)
            or len(roof_provenance) != len(roof)):
        raise ValueError('surface provenance must align with both source views')
    combined=list(main)
    combined_provenance=(list(main_provenance)
                         if provenance_enabled else None)
    original_member=[True for _ in main]
    shapes=[unary_union([Polygon(piece) for piece in old.footprints]) for old in main]
    for roof_index,observed in enumerate(roof):
        shape=unary_union([Polygon(piece) for piece in observed.footprints]);matches=[]
        for i,old in enumerate(combined):
            if not original_member[i]:continue
            previous=shapes[i]
            a,b=shape.bounds,previous.bounds
            # Positive-area disjoint bounding boxes cannot satisfy the
            # original half-minimum-area intersection predicate.
            if min(shape.area,previous.area)>0 and (a[2]<b[0] or b[2]<a[0] or a[3]<b[1] or b[3]<a[1]):continue
            if shape.intersection(previous).area<.5*min(shape.area,previous.area):continue
            if joint_surface_support(old,observed,matcher,length,width):matches.append(i)
        if len(matches)!=1:
            combined.append(observed);original_member.append(False);shapes.append(shape)
            if provenance_enabled:combined_provenance.append(roof_provenance[roof_index])
            continue
        i=matches[0];old=combined[i];pieces=old.footprints+observed.footprints
        vertices=np.asarray([p for piece in pieces for p in piece])
        combined[i]=Observation(tuple((vertices.min(axis=0)+vertices.max(axis=0))/2),pieces)
        shapes[i]=unary_union([Polygon(piece) for piece in pieces])
        if provenance_enabled:
            from .component_provenance import merge_component_provenance
            combined_provenance[i]=merge_component_provenance(
                combined_provenance[i],roof_provenance[roof_index])
    if provenance_enabled:
        return combined,combined_provenance
    return combined

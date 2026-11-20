"""Same D surface-association predicate, with cheap overlap checked first.

No mapped same-body test can make disjoint measured surfaces overlap. Avoid
map projections for those pairs; retain the exact intersection and body gates.
The calibrated shared_view implementation remains available as the reference.
"""
import numpy as np
from shapely.geometry import Polygon
from shapely.ops import unary_union
from edgenode_dynamic_tracking.kinematics import Observation


def join_shared_surfaces(main, roof, matcher, length, width):
    from .view_tracker import joint_surface_support
    combined=list(main)
    original_member=[True for _ in main]
    shapes=[unary_union([Polygon(piece) for piece in old.footprints]) for old in main]
    for observed in roof:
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
            combined.append(observed);original_member.append(False);shapes.append(shape);continue
        i=matches[0];old=combined[i];pieces=old.footprints+observed.footprints
        vertices=np.asarray([p for piece in pieces for p in piece])
        combined[i]=Observation(tuple((vertices.min(axis=0)+vertices.max(axis=0))/2),pieces)
        shapes[i]=unary_union([Polygon(piece) for piece in pieces])
    return combined

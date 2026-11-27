"""D opt-in identity association from positive support at one source epoch.

Never changes raw collision solids, statistical gates, clocks or covariance.
Overlapping duplicate views are refitted once; contained tiny body fragments
are ownership metadata after a mature moving track has actually been updated.
"""
from dataclasses import replace
import math
import numpy as np
from shapely.geometry import Polygon
from shapely.ops import unary_union
from edgenode_dynamic_tracking.kinematics import Observation

BASIS = 'SAME_SOURCE_OVERLAP_AND_CONTAINED_PARTS_V1'


def merge_overlapping_views(observations, owners, ego, matcher, predicted, length, width, *, return_owners=False):
    from .vehicle_observation import vehicle_observation
    from .view_tracker import joint_surface_support
    merged=[]; identities=[]; shapes=[]; evidence=[]
    for observed, owner in zip(observations, owners):
        shape=unary_union([Polygon(p) for p in observed.footprints])
        matches=[]
        for i, previous in enumerate(merged):
            if owner is not None and identities[i] is not None and owner!=identities[i]:continue
            if min(shape.area, shapes[i].area)<=0:continue
            if shape.intersection(shapes[i]).area<.5*min(shape.area,shapes[i].area):continue
            if np.linalg.norm(np.asarray(observed.center_xy)-np.asarray(previous.center_xy))>.75:continue
            if joint_surface_support(previous, observed, matcher, length, width):matches.append(i)
        if len(matches)!=1:
            merged.append(observed);identities.append(owner);shapes.append(shape);continue
        i=matches[0];previous=merged[i];pieces=previous.footprints+observed.footprints
        vertices=np.asarray([p for part in pieces for p in part])
        raw=Observation(tuple((vertices.min(axis=0)+vertices.max(axis=0))/2),pieces)
        fitted, _=vehicle_observation(raw,ego,matcher,length_m=length,width_m=width,predicted_centers=predicted)
        if fitted is None:
            merged.append(observed);identities.append(owner);shapes.append(shape);continue
        merged[i]=fitted;shapes[i]=shapes[i].union(shape)
        identities[i]=identities[i] if identities[i] is not None else owner
        evidence.append(dict(kind='POSITIVE_OVERLAPPING_SAME_SOURCE_SURFACES',owner=identities[i],
                             original_collision_parts_preserved=True))
    return (merged,evidence,identities) if return_owners else (merged,evidence)


def attach_unmatched_body_part(observation, tracks, stamp, heading_provider, process_modes):
    """Only a unique, freshly measured MOVING body can own a tiny fragment.

    This runs after unchanged KF assignment and before birth of unmatched IDs.
    A fragment is not an independent car-face position measurement. Ownership
    cannot move its parent's state or improve its covariance or motion history.
    """
    if heading_provider is None:return None
    vertices=np.asarray([p for part in observation.footprints for p in part])
    if vertices.ndim!=2 or vertices.shape[1]!=2 or not np.isfinite(vertices).all():return None
    shape=unary_union([Polygon(p) for p in observation.footprints])
    if shape.is_empty or not shape.is_valid or shape.area<=0:return None
    owners=[]
    for track in tracks:
        if track.observed_ns!=stamp or track.frames<5 or track.motion!='MOVING' or not process_modes.get(track.identifier):continue
        length=track.observation.model_length_m;width=track.observation.model_width_m
        yaw=heading_provider(track.state[:2])
        if yaw is None or length is None or width is None or min(length,width)<=0:continue
        forward=np.array((math.cos(yaw),math.sin(yaw)));left=np.array((-forward[1],forward[0]))
        delta=vertices-track.state[:2]
        if (np.ptp(vertices@forward)<=.75 and np.ptp(vertices@left)<=.75
                and np.max(np.abs(delta@forward))<=length/2
                and np.max(np.abs(delta@left))<=width/2):owners.append(track)
    if len(owners)!=1:return None
    owner=owners[0]
    owner.observation=replace(owner.observation,footprints=owner.observation.footprints+observation.footprints)
    return owner.identifier

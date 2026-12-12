"""Experimental D source ownership of small observed moving-body fragments.

Only the published observation ownership changes. Original collision points,
status/source clocks, KF position/velocity/covariance and safety gates do not.
A fragment must fit strictly inside exactly one freshly observed, usable,
road-conditioned moving passenger prior. Unassigned fragments remain static.
"""
import math

import numpy as np
from shapely.geometry import Polygon

from .traffic import rectangle
from .source_body_prior import observed_body_priors

BASIS = 'SOURCE_CONTAINED_MOVING_BODY_ANCILLARY_V1'
MAXIMUM_FRAGMENT_EXTENT_M = .75


def add_source_body_parts(value):
    source=value.get('source_stamp_ns');scene=value.get('observation_scene',{})
    if (not value.get('ready') or type(source) is not int or
            scene.get('source_ns') != source):
        return value
    tracks=value.get('tracks',[])
    def key(piece):return tuple(sorted(tuple(p) for p in piece))
    owned={key(p) for track in tracks if track.get('observed_ns')==source
           for p in track.get('source_footprints_raw',[])}
    eligible=[]
    for track in tracks:
        if (not track.get('usable') or track.get('missed') or
                track.get('observed_ns')!=source or
                track.get('state_source_ns')!=source or
                track.get('motion')!='MOVING' or
                not track.get('road_motion_conditioned') or
                not track.get('source_footprints_raw')):
            continue
        center=track.get('center_xy');yaw=track.get('heading_rad')
        length=track.get('vehicle_length_model_m');width=track.get('vehicle_width_model_m')
        if (center is None or yaw is None or length is None or width is None or
                not all(math.isfinite(x) for x in (*center,yaw,length,width)) or
                min(length,width)<=0):
            continue
        forward=np.array((math.cos(yaw),math.sin(yaw)))
        left=np.array((-forward[1],forward[0]))
        priors=[(Polygon(rectangle(center,yaw,length,width)),None)]+observed_body_priors(value,track)
        eligible.append((track,priors,forward,left))
    accepted=0;ambiguous=0;points=scene.get('points',[])
    for first in range(0,len(points),8):
        piece=points[first:first+8]
        if len(piece)!=8 or key(piece) in owned:
            continue
        physical_source=source;role='main'
        main_end=scene.get('supplemental_start_index',len(points))
        if first>=main_end:
            offset=main_end;physical_source=None
            for frame in scene.get('supplemental_frames',[]):
                end=offset+frame['point_count']
                if offset<=first<end:
                    physical_source=frame['source_ns'];role=frame['role'];break
                offset=end
        if type(physical_source) is not int or abs(physical_source-source)>20_000_000:
            continue
        vertices=np.asarray(piece,dtype=float)
        if vertices.shape!=(8,2) or not np.isfinite(vertices).all():
            continue
        shape=Polygon(piece)
        if not shape.is_valid or shape.is_empty or shape.area<=0:
            continue
        owners=[]
        for track,priors,forward,left in eligible:
            if (float(np.ptp(vertices@forward))<=MAXIMUM_FRAGMENT_EXTENT_M and
                    float(np.ptp(vertices@left))<=MAXIMUM_FRAGMENT_EXTENT_M):
                contained=next(((body,proof) for body,proof in priors if body.covers(shape)),None)
                if contained is not None:owners.append((track,contained[1]))
        if len(owners)!=1:
            ambiguous+=int(len(owners)>1)
            continue
        owner,source_prior=owners[0]
        owner.setdefault('base_source_footprints_raw',list(owner['source_footprints_raw']))
        owner['source_footprints_raw']=list(owner['source_footprints_raw'])+[piece]
        owner.setdefault('source_body_part_evidence',[]).append(dict(
            tracking_source_ns=source,physical_source_ns=physical_source,
            physical_role=role,scene_point_offset=first,
            scene_main_points=scene.get('supplemental_start_index'),
            strict_prior_containment=True,prior_expansion_m=0.,
            position_velocity_covariance_unchanged=True,observed_body_prior=source_prior))
        owned.add(key(piece));accepted+=1
    value['source_body_part_ownership']=dict(
        basis=BASIS,source_ns=source,accepted_fragments=accepted,
        ambiguous_fragments=ambiguous,maximum_fragment_extent_m=MAXIMUM_FRAGMENT_EXTENT_M,
        all_raw_collision_points_unchanged=True,no_historical_static_record_removed=True)
    return value

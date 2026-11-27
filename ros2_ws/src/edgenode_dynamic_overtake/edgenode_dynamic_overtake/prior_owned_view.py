"""Keep an already proven source owner after one-to-one KF assignment.

This is extra observation ownership, never a second measurement update. The
existing unique bounded prior and statistical gate must already have passed.
A mature freshly updated moving body must strictly contain the entire extra
partial view, or a positively overlapping full end-face, with zero expansion.
Independent/uncertain views still birth their original hypotheses. Raw
collision geometry is never removed.
"""
from dataclasses import replace
import math
import numpy as np
from shapely.geometry import Polygon
from shapely.ops import unary_union
from .traffic import rectangle


def attach_prior_owned_view(observation, owner, stamp, heading_provider, process_modes):
    axes=getattr(observation,'point_axes',None)
    if (axes is None or len(axes) not in (1,2) or heading_provider is None or
            owner.observed_ns!=stamp or owner.frames<5 or owner.motion!='MOVING'
            or not process_modes.get(owner.identifier)):
        return False
    length=owner.observation.model_length_m;width=owner.observation.model_width_m
    if (length is None or width is None or
            not all(math.isfinite(value)for value in (length,width)) or
            min(length,width)<=0 or
            observation.model_length_m!=length):return False
    # A full-span primary side support may conservatively retain its observed
    # width (up to the calibrated 0.3 m view-model allowance), while the
    # already-owned end-face still carries the nominal width.  The ancillary
    # face may therefore be narrower, never wider.  All of its raw vertices
    # must still pass the unchanged zero-buffer current-body containment below.
    if (len(axes)==1 and (observation.model_width_m is None
            or not math.isfinite(observation.model_width_m)
            or not 0<=width-observation.model_width_m<=.3)):
        return False
    if (len(axes)==2 and (getattr(observation,'interval_axes',())
            or observation.model_width_m is None
            or not math.isfinite(observation.model_width_m)
            or not 0<=width-observation.model_width_m<=.3)):
        return False
    yaw=heading_provider(owner.state[:2])
    if yaw is None or not math.isfinite(yaw):return False
    body=Polygon(rectangle(owner.state[:2],yaw,length,width))
    if not observation.footprints:return False
    extra_shapes=[]
    for piece in observation.footprints:
        vertices=np.asarray(piece,dtype=float)
        if vertices.ndim!=2 or vertices.shape[1]!=2 or not np.isfinite(vertices).all():return False
        shape=Polygon(piece)
        if not shape.is_valid or shape.is_empty or shape.area<=0. or not body.covers(shape):return False
        extra_shapes.append(shape)
    forward=np.array((math.cos(yaw),math.sin(yaw)));left=np.array((-forward[1],forward[0]))
    if len(axes)==2:
        # R4 exposed the inverse of the earlier owned-partial case: a thin,
        # fully measured end-face retained the mature owner while the same
        # source's larger side support became the primary KF measurement.
        # It is ancillary only when positive raw support (not a prior buffer)
        # proves both pieces are the same current body.  The original 2-D KF
        # gate has already passed in RoadObstacleTracking.update().
        measured_axes=np.asarray(axes,dtype=float)
        if (measured_axes.shape!=(2,2) or not np.isfinite(measured_axes).all()
                or not np.allclose(measured_axes@measured_axes.T,np.eye(2),
                                   atol=1e-9,rtol=0.)
                or not all(any(abs(float(axis@basis))>math.cos(.05)
                               for axis in measured_axes)
                           for basis in (forward,left))):return False
        extra=np.asarray([p for piece in observation.footprints for p in piece])
        primary_shapes=[]
        for piece in owner.observation.footprints:
            shape=Polygon(piece)
            if not shape.is_valid or shape.is_empty or shape.area<=0.:return False
            primary_shapes.append(shape)
        if not primary_shapes:return False
        primary=unary_union(primary_shapes);ancillary=unary_union(extra_shapes)
        if primary.intersection(ancillary).area<=0.:return False
        surfaces=(observation.surface_center_xy,owner.observation.surface_center_xy)
        if (any(center is None or len(center)!=2 or
                not all(math.isfinite(value)for value in center)for center in surfaces)
                or math.dist(*surfaces)>.75):return False
        longitudinal=float(np.ptp(extra@forward));lateral=float(np.ptp(extra@left))
        if (longitudinal>.75 or lateral<.8*observation.model_width_m
                or lateral>width):return False
    # Retain the existing one-passenger union bounds as well as the stricter
    # current-body containment of every newly owned vertex.
    vertices=np.asarray([p for piece in owner.observation.footprints+observation.footprints for p in piece])
    if np.ptp(vertices@forward)>length+.6 or np.ptp(vertices@left)>width+.6:return False
    owner.observation=replace(owner.observation,footprints=owner.observation.footprints+observation.footprints)
    return ('UNIQUE_PRIOR_OWNED_PARTIAL_VIEW_AFTER_PRIMARY_KF_MATCH' if len(axes)==1
            else 'UNIQUE_PRIOR_OWNED_FULL_END_FACE_INSIDE_PRIMARY_RAW_BODY')

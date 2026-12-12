"""One measured body may resolve a uniquely owned partial view.

An interval containing the prediction has zero innovation; it must not steal
the identity from a same-source two-axis measurement of that very body. Use
the latter once, preserving every raw piece and the original KF gate. Bounds
come from its measured support planes, without filtered-centre padding.
An interior longitudinal patch is not another exterior face: resolve it only
inside that same fully measured body, retaining the primary measurement once.
"""
from dataclasses import replace
import math

import numpy as np
from shapely.geometry import Polygon
from shapely.ops import unary_union


def _model(measured, models):
    candidates=[m for m in models
        if m.get('reason')=='D_EGO_VIEW_CONSISTENT_PASSENGER_FACE_PRIOR'
        and tuple(m.get('fitted_center_xy') or ())==tuple(measured.center_xy)
        and m.get('observed_position_axes')==2
        and m.get('unobserved_position_intervals')==0
        and not m.get('stationary_hypothesis')
        and m.get('length_prior_m')==measured.model_length_m
        and m.get('width_prior_m')==measured.model_width_m]
    return candidates[0] if len(candidates)==1 else None


def _bounds(measured, models):
    model=_model(measured,models)
    if model is None:return None
    yaw=model.get('native_heading_rad')
    if yaw is None or not math.isfinite(yaw):return None
    axes=np.array(((math.cos(yaw),math.sin(yaw)),(-math.sin(yaw),math.cos(yaw))))
    if not np.array_equal(np.asarray(measured.point_axes),axes):return None
    vertices=np.asarray([v for p in measured.footprints for v in p])
    constraints=model.get('view_constraints',[])
    if len(constraints)!=2:return None
    bounds=[]
    for axis,name,size,c in zip(axes,('longitudinal','lateral'),
            (measured.model_length_m,measured.model_width_m),constraints):
        values=vertices@axis;lo,hi=float(values.min()),float(values.max())
        if c.get('axis')!=name or c.get('observed_bounds')!=[lo,hi]:return None
        if not math.isfinite(size) or size<=0:return None
        if c.get('kind')=='HIGH_VISIBLE_FACE':low,high=hi-size,hi
        elif c.get('kind')=='LOW_VISIBLE_FACE':low,high=lo,lo+size
        elif c.get('kind')=='FULL_SPAN_MIDPOINT':low,high=(lo+hi-size)/2,(lo+hi+size)/2
        else:return None
        if lo<low or hi>high:return None
        bounds.append((axis,low,high))
    return bounds


def _interior_longitudinal_patch(partial, bounds):
    """A short raw patch strictly between the measured body's end planes.

    Its one-axis face interpretation can disagree with the complete body.
    Do not use that inferred opposite end as a new vehicle measurement. The
    original raw support, unique fresh prior and unobserved interval still
    have to agree; the primary two-axis KF gate remains mandatory.
    """
    if len(partial.point_axes)!=1 or len(partial.interval_axes)!=1:return False
    axis,lo,hi=bounds[0]
    if float(np.asarray(partial.point_axes[0])@axis)<=math.cos(.05):return False
    vertices=np.asarray([v for p in partial.footprints for v in p])@axis
    return (float(np.ptp(vertices))<=.75
            and lo<float(vertices.min())<=float(vertices.max())<hi)


def _full_interior_face(secondary, primary, owner, track, bounds, models,
                        stamp, filter_source_ns, primary_gate_cost,
                        prediction_heading):
    """Prove a disconnected full face is raw support of one measured body.

    The secondary fitted centre is deliberately unused.  Both independent
    zero-buffer bodies must contain every raw vertex: the primary's current
    source support planes, and the mature owner's CV prediction from the
    filter's immediately preceding source epoch.  This cannot improve the KF
    state or covariance; only the already selected primary remains a
    measurement candidate.
    """
    primary_model=_model(primary,models);secondary_model=_model(secondary,models)
    if primary_model is None or secondary_model is None:return None
    if (primary_model.get('raw_support_owner') is not None
            or secondary_model.get('raw_support_owner')!=owner
            or not primary_model.get('native_link')
            or primary_model.get('native_link')!=secondary_model.get('native_link')):
        return None
    primary_yaw=primary_model.get('native_heading_rad')
    secondary_yaw=secondary_model.get('native_heading_rad')
    if (not all(isinstance(value,(int,float))and not isinstance(value,bool)
                and math.isfinite(value) for value in (primary_yaw,secondary_yaw))
            or abs(math.atan2(math.sin(secondary_yaw-primary_yaw),
                              math.cos(secondary_yaw-primary_yaw)))>.05):
        return None
    if (not isinstance(prediction_heading,(int,float))
            or isinstance(prediction_heading,bool)
            or not math.isfinite(prediction_heading)
            or abs(math.atan2(math.sin(prediction_heading-primary_yaw),
                              math.cos(prediction_heading-primary_yaw)))>.05):
        return None
    axes=np.asarray([axis for axis,_,_ in bounds],dtype=float)
    secondary_axes=np.asarray(getattr(secondary,'point_axes',()),dtype=float)
    if (secondary_axes.shape!=(2,2) or not np.isfinite(secondary_axes).all()
            or not np.allclose(secondary_axes@secondary_axes.T,np.eye(2),
                               atol=1e-9,rtol=0.)
            or not all(any(abs(float(axis@basis))>math.cos(.05)
                           for axis in secondary_axes)for basis in axes)):
        return None
    if (track.observation.model_length_m!=primary.model_length_m
            or track.observation.model_width_m!=primary.model_width_m):
        return None
    length=primary.model_length_m;width=primary.model_width_m
    if (not all(isinstance(value,(int,float))and not isinstance(value,bool)
                and math.isfinite(value) and value>0. for value in (length,width))):
        return None
    pieces=[];secondary_shapes=[]
    for piece in secondary.footprints:
        vertices=np.asarray(piece,dtype=float)
        if (vertices.ndim!=2 or vertices.shape[1]!=2 or len(vertices)<3
                or not np.isfinite(vertices).all()):return None
        shape=Polygon(vertices)
        if not shape.is_valid or shape.is_empty or shape.area<=0.:return None
        pieces.append(vertices);secondary_shapes.append(shape)
    if not pieces:return None
    primary_shapes=[]
    for piece in primary.footprints:
        shape=Polygon(piece)
        if not shape.is_valid or shape.is_empty or shape.area<=0.:return None
        primary_shapes.append(shape)
    if not primary_shapes:return None
    primary_union=unary_union(primary_shapes)
    secondary_union=unary_union(secondary_shapes)
    if not primary_union.disjoint(secondary_union):return None
    vertices=np.concatenate(pieces)
    measured_margins=[]
    for axis,low,high in bounds:
        projected=vertices@axis
        measured_margins.append((float(projected.min()-low),
                                 float(high-projected.max())))
    longitudinal=float(np.ptp(vertices@axes[0]))
    lateral=float(np.ptp(vertices@axes[1]))
    if (longitudinal>.75 or lateral<.8*width or lateral>width
            or measured_margins[0][0]<.3 or measured_margins[0][1]<.3
            or min(measured_margins[1])<=0.):
        return None
    dt=(stamp-filter_source_ns)/1e9
    predicted=np.asarray(track.state[:2],dtype=float)+dt*np.asarray(track.state[2:],dtype=float)
    predicted_axes=np.array(((math.cos(prediction_heading),math.sin(prediction_heading)),
                             (-math.sin(prediction_heading),math.cos(prediction_heading))))
    predicted_margins=[]
    for axis,size in zip(predicted_axes,(length,width)):
        projected=(vertices-predicted)@axis
        predicted_margins.append((float(projected.min()+size/2),
                                  float(size/2-projected.max())))
    if (predicted_margins[0][0]<.3 or predicted_margins[0][1]<.3
            or min(predicted_margins[1])<=0.):
        return None
    combined=np.asarray([vertex for observed in (primary,secondary)
                         for piece in observed.footprints for vertex in piece],dtype=float)
    combined_longitudinal=float(np.ptp(combined@axes[0]))
    combined_lateral=float(np.ptp(combined@axes[1]))
    if combined_longitudinal>length+.6 or combined_lateral>width+.6:return None
    return dict(
        secondary_fitted_center_excluded_from_kf=True,
        primary_original_2d_mahalanobis_cost=primary_gate_cost,
        primary_original_2d_mahalanobis_limit=9.21,
        primary_original_2d_mahalanobis_gate_passed=True,
        primary_and_predicted_heading_delta_rad=abs(math.atan2(
            math.sin(prediction_heading-primary_yaw),
            math.cos(prediction_heading-primary_yaw))),
        maximum_primary_to_predicted_heading_delta_rad=.05,
        primary_source_plane_body_zero_buffer=True,
        predicted_owner_body_zero_buffer=True,
        primary_secondary_positive_raw_overlap_area_m2=0.,
        primary_secondary_raw_support_distance_m=float(
            primary_union.distance(secondary_union)),
        filter_prediction_dt_s=dt,
        secondary_raw_longitudinal_span_m=longitudinal,
        secondary_raw_lateral_span_m=lateral,
        measured_longitudinal_end_margins_m=list(measured_margins[0]),
        measured_lateral_margins_m=list(measured_margins[1]),
        predicted_longitudinal_end_margins_m=list(predicted_margins[0]),
        predicted_lateral_margins_m=list(predicted_margins[1]),
        minimum_longitudinal_end_margin_m=.3,
        maximum_secondary_longitudinal_span_m=.75,
        minimum_secondary_owner_width_ratio=.8,
        combined_raw_longitudinal_span_m=combined_longitudinal,
        combined_raw_lateral_span_m=combined_lateral,
        maximum_combined_length_allowance_m=length+.6,
        maximum_combined_width_allowance_m=width+.6)


def merge_owned_intervals(observations, owners, models, tracks, stamp, process_modes,
                          filter_source_ns=None, filter_model=None):
    """Resolve only unique same-body support; ambiguous observations survive."""
    if type(stamp)is not int or stamp<=0:
        raise ValueError('positive integer source stamp required')
    if filter_source_ns is not None and (type(filter_source_ns)is not int
            or filter_source_ns<=0 or filter_source_ns>=stamp):
        raise ValueError('ordered positive filter source stamp required')
    matches={};kinds={};proofs={}
    for i,partial in enumerate(observations):
        owner=owners[i];track=tracks.get(owner)
        axes=getattr(partial,'point_axes',None)
        intervals=getattr(partial,'interval_axes',())
        interval_only=axes is not None and len(axes)==0 and len(intervals)==2
        one_axis=axes is not None and len(axes)==1 and len(intervals)==1
        full_face=axes is not None and len(axes)==2 and not intervals
        if (track is None or not (interval_only or one_axis or full_face)
                or not 0<=stamp-track.observed_ns<=600_000_000
                or track.frames<5 or track.motion!='MOVING'
                or not process_modes.get(owner)
                or (full_face and (filter_source_ns is None or filter_model is None))):
            continue
        vertices=np.asarray([v for p in partial.footprints for v in p])
        if vertices.ndim!=2 or vertices.shape[1]!=2 or not np.isfinite(vertices).all():continue
        candidates=[]
        for j,measured in enumerate(observations):
            if (owners[j]is not None or len(getattr(measured,'point_axes',()))!=2
                    or getattr(measured,'interval_axes',())
                    or measured.model_length_m!=partial.model_length_m
                    or measured.model_width_m!=partial.model_width_m):
                continue
            if (interval_only and np.linalg.norm(np.asarray(measured.center_xy)
                    -np.asarray(partial.center_xy))>.75):continue
            # Its measured center must also satisfy both original intervals.
            if any(not lo<=np.asarray(measured.center_xy)@np.asarray(axis)<=hi
                    for axis,lo,hi in partial.interval_axes):continue
            bounds=_bounds(measured,models)
            if bounds is None:continue
            if one_axis and not _interior_longitudinal_patch(partial,bounds):continue
            proof=None
            if full_face:
                if (getattr(filter_model,'source_ns',None)!=filter_source_ns
                        or getattr(filter_model,'tracks',{}).get(owner)is not track):
                    continue
                primary_gate_cost,current_conditioned=filter_model.original_gate(
                    track,stamp,measured)
                if (not current_conditioned or not math.isfinite(primary_gate_cost)
                        or primary_gate_cost>9.21):continue
                prediction_heading=(filter_model.heading_provider(track.state[:2])
                    if filter_model.heading_provider is not None else None)
                proof=_full_interior_face(partial,measured,owner,track,bounds,
                    models,stamp,filter_source_ns,primary_gate_cost,
                    prediction_heading)
                if proof is None:continue
            elif not all(float((vertices@axis).min())>=lo
                    and float((vertices@axis).max())<=hi
                    for axis,lo,hi in bounds):continue
            candidates.append((j,proof))
        if len(candidates)==1:
            matches[i]=candidates[0][0]
            if candidates[0][1] is not None:proofs[i]=candidates[0][1]
            kinds[i]=('UNIQUE_OWNED_INTERVAL_INSIDE_SAME_SOURCE_MEASURED_BODY'
                if interval_only else
                'UNIQUE_OWNED_INTERIOR_FACE_INSIDE_SAME_SOURCE_MEASURED_BODY'
                if one_axis else
                'UNIQUE_OWNED_FULL_INTERIOR_FACE_INSIDE_MEASURED_AND_PREDICTED_BODY')
    # A full two-axis secondary is fail-closed if its owner or measured body
    # participates in any other proposed same-source ownership.  The older
    # interval/one-axis contracts remain unchanged.
    full_indices={i for i in matches if i in proofs}
    ambiguous_full={i for i in full_indices
        if sum(target==matches[i] for target in matches.values())!=1
        or sum(owners[other]==owners[i] for other in full_indices)!=1}
    matches={i:j for i,j in matches.items()if i not in ambiguous_full}
    # A measured body cannot acquire two prior vehicle identities.
    ambiguous={j for j in matches.values()
        if len({owners[i]for i,target in matches.items()if target==j})!=1}
    matches={i:j for i,j in matches.items()if j not in ambiguous}
    result=list(observations);identities=list(owners);evidence=[]
    for i,j in matches.items():
        result[j]=replace(result[j],footprints=result[j].footprints+observations[i].footprints)
        identities[j]=owners[i]
        evidence.append(dict(kind=kinds[i],
            owner=owners[i],observed_position_axes=2,prior_expansion_m=0.,
            original_interval_constraints_satisfied=True,all_raw_collision_parts_preserved=True,
            original_statistical_gate_still_required=True,measurement_updates=1,
            **proofs.get(i,{})))
    return ([o for i,o in enumerate(result)if i not in matches],
            [o for i,o in enumerate(identities)if i not in matches],evidence)

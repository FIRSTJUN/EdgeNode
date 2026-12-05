"""D lane-internal clearance candidates; all original map/body gates still apply."""
import math
from shapely.geometry import Polygon
from shapely.ops import unary_union
from edgenode_planning.lane_geometry import LanePair,sample,arc
from edgenode_planning.avoidance_geometry import swept_body
from .traffic import projected_piece

def clearance_pair(pair,offset_m,*,maximum_offset_m=.6):
    if not 0.<=maximum_offset_m<=1. or not 0.<=offset_m<=maximum_offset_m:raise ValueError('D lane clearance candidate outside configured bound')
    if offset_m==0.:return pair
    lengths=arc(pair.adjacent);points=[];sign=1. if pair.side=='left' else -1.
    for point,s in zip(pair.adjacent,lengths):
        _,tangent=sample(pair.adjacent,s,lengths)
        points.append((point[0]-sign*offset_m*tangent[1],point[1]+sign*offset_m*tangent[0],*point[2:]))
    shifted=LanePair(pair.original,points,pair.ids,pair.side,pair.section_ends)
    for name in ('bank_crossings','bank_continuation','bank_lane_id',
                 'native_paired_handoff_evidence'):
        if hasattr(pair,name):setattr(shifted,name,getattr(pair,name))
    shifted.clearance_offset_m=offset_m;shifted.native_adjacent=pair.adjacent
    return shifted

def _fully_observed_body_centers(track,priors,source_stamp_ns):
    """Return only same-source, two-axis passenger-body centres.

    The tracker evidence is produced from current raw support and a fixed
    passenger-body prior.  A malformed, stale or dimension-changing proof is
    ignored as a unit, so it can never reduce the ordinary repeated-view
    reserve.
    """
    if (type(source_stamp_ns)is not int or not isinstance(priors,(tuple,list))
            or not priors):
        return ()
    centers=[]
    for proof in priors:
        if (not isinstance(proof,dict) or
                proof.get('basis')!='SAME_SOURCE_FULLY_OBSERVED_BODY_PRIOR_V1' or
                proof.get('source_ns')!=source_stamp_ns or
                proof.get('track_id')!=track.get('id') or
                proof.get('all_current_raw_support_contained') is not True or
                proof.get('observed_position_axes')!=2 or
                proof.get('prior_expansion_m')!=0. or
                proof.get('length_m')!=track.get('vehicle_length_model_m') or
                proof.get('width_m')!=track.get('vehicle_width_model_m')):
            return ()
        center=proof.get('center_xy')
        if (not isinstance(center,(tuple,list)) or len(center)!=2 or
                any(isinstance(value,bool) or
                    not isinstance(value,(int,float)) or
                    not math.isfinite(value) for value in center)):
            return ()
        centers.append(tuple(float(value) for value in center))
    return tuple(centers)


def parallel_clearance(pair,track,body,source_age_s=.6,*,
        source_body_priors=(),source_stamp_ns=None):
    # This is an extra geometry reservation, not motion permission. It keeps
    # the unchanged 2 s / 2-sigma prediction and the full .6 s source-age
    # bound.  The owner supplies the measured current age and rechecks it on
    # every admission; the conservative .6 s default remains for callers
    # without a current source clock.
    if (isinstance(source_age_s,bool) or not isinstance(source_age_s,(int,float))
            or not math.isfinite(source_age_s) or not 0.<=source_age_s<=.6):
        raise ValueError('D parallel clearance source age outside freshness bound')
    age=float(source_age_s);t=2.;future=tuple(a+(t+age)*v for a,v in zip(track['center_xy'],track['velocity_xy_mps']))
    station=pair.adjacent_index.project(future);station=max(0.,min(pair.adjacent_index.lengths[-1],station))
    point,tangent=sample(pair.adjacent,station);pose=(*point[:2],math.atan2(tangent[1],tangent[0]))
    ego=Polygon(swept_body(body,pose,pose))
    predicted=[Polygon(projected_piece(track,t,age,1.5))]
    observed_centers=_fully_observed_body_centers(
        track,source_body_priors,source_stamp_ns)
    for center in observed_centers:
        # Preserve the track's heading, velocity, covariance and complete
        # future uncertainty.  Only sweep its current centre through the
        # independently fitted same-source centre.  The convex hull therefore
        # contains both current-body hypotheses and every centre between them;
        # the observation proof does not replace or narrow the KF envelope.
        observed_track=dict(track,center_xy=center)
        predicted.append(Polygon(projected_piece(
            observed_track,t,age,1.5)))
    other=(predicted[0] if len(predicted)==1 else
        unary_union(predicted).convex_hull)
    gap=ego.distance(other)
    # Additional reservation for the changing visible surface during passing.
    # The unchanged .7 m proof remains the hard geometry reservation and the
    # live .25 m collision floor + .15 m tracking envelope remain mandatory.
    # Candidate selection additionally keeps .35 m for unobserved repeated-
    # view evolution while drawing alongside the vehicle; it never relaxes
    # either existing threshold. Two independent Case2 passes consumed about
    # .69 m between the preparation view and the closest live 2 s view.
    # A current same-source two-axis body proof removes that hidden-view term
    # only after the conservative envelope above has included both the KF and
    # raw-view fitted centres. The original .85 m selection threshold, .7 m
    # hard proof and .4 m live collision/tracking envelope remain unchanged.
    required=.7;selection_required=.85;preferred_offset=.5
    internal_offset=getattr(pair,'clearance_offset_m',None)
    offset=0. if internal_offset is None else internal_offset
    # A narrower lane-internal candidate must compensate for its missing
    # lateral offset with the same amount of additional predicted clearance.
    # This keeps 0.35 m available on a genuinely wider scene instead of
    # banning it outright. The repeatability reserve moves marginal candidates
    # to the next map/body-safe offset without weakening any gate.
    # Native adjacent-lane candidates keep the original 0.85 m contract.
    full_body_view_ready=bool(observed_centers)
    # A two-axis same-source fit removes the hidden-centre ambiguity, but not
    # all draw-along evolution.  r279 measured 0.6316 m from current selection
    # to the closest live view, 0.1816 m more than the original 0.85 -> 0.40 m
    # allowance. Keep a rounded 0.20 m residual reserve; the body prior earns
    # only 0.15 m of the configured 0.35 m reserve.
    repeatability_reserve=(.2 if full_body_view_ready else .35
                           if internal_offset is not None else 0.)
    offset_reserve=(max(0.,preferred_offset-offset)
                    if internal_offset is not None else 0.)
    candidate_selection_required=(selection_required+repeatability_reserve+
                                  offset_reserve)
    return dict(proven=gap>=required,
        selection_ready=gap>=candidate_selection_required,
        minimum_gap_m=gap,required_gap_m=required,
        selection_required_gap_m=selection_required,
        candidate_selection_required_gap_m=candidate_selection_required,
        preferred_repeatable_offset_m=preferred_offset,
        live_prediction_repeatability_reserve_m=repeatability_reserve,
        source_body_prior_repeatability_credit_m=(
            .35-repeatability_reserve
            if internal_offset is not None else 0.),
        source_body_prior_repeatability_ready=full_body_view_ready,
        source_body_prior_count=len(observed_centers),
        source_body_prior_filter_center_swept=full_body_view_ready,
        source_body_prior_filter_heading_retained=full_body_view_ready,
        subpreferred_offset_reserve_m=offset_reserve,
        live_collision_and_tracking_margin_m=.4,view_change_reserve_m=.3,
        repeated_view_evolution_reserve_m=.35,source_age_s=age,
        source_age_bound_s=.6,prediction_s=t,
        offset_m=offset,lane_internal_offset_applied=internal_offset is not None)

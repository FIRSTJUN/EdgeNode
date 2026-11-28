"""D lane-internal clearance candidates; all original map/body gates still apply."""
import math
from shapely.geometry import Polygon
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
    for name in ('bank_crossings','bank_continuation','bank_lane_id'):
        if hasattr(pair,name):setattr(shifted,name,getattr(pair,name))
    shifted.clearance_offset_m=offset_m;shifted.native_adjacent=pair.adjacent
    return shifted

def parallel_clearance(pair,track,body,source_age_s=.6):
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
    ego=Polygon(swept_body(body,pose,pose));other=Polygon(projected_piece(track,t,age,1.5))
    gap=ego.distance(other)
    # Additional reservation for the changing visible surface during passing.
    # The unchanged .7 m proof remains the hard geometry reservation and the
    # live .25 m collision floor + .15 m tracking envelope remain mandatory.
    # Candidate selection additionally keeps .15 m for repeated-view evolution
    # observed while drawing alongside the vehicle; it never relaxes either
    # existing threshold.
    required=.7;selection_required=.85
    return dict(proven=gap>=required,selection_ready=gap>=selection_required,
        minimum_gap_m=gap,required_gap_m=required,
        selection_required_gap_m=selection_required,
        live_collision_and_tracking_margin_m=.4,view_change_reserve_m=.3,
        repeated_view_evolution_reserve_m=.15,source_age_s=age,
        source_age_bound_s=.6,prediction_s=t,
        offset_m=getattr(pair,'clearance_offset_m',0.))

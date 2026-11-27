"""Exact Case1 full-2D interior face split at source 1795542854257000000."""
import copy
from dataclasses import replace
import json
import math
from pathlib import Path

import numpy as np
import pytest
from shapely.geometry import Polygon
from shapely.ops import nearest_points,unary_union

from edgenode_dynamic_tracking.kinematics import Observation,Track
from edgenode_dynamic_overtake.road_kinematics import RoadObstacleTracking
from edgenode_dynamic_overtake.source_body_measurement import _bounds,merge_owned_intervals
from edgenode_dynamic_overtake.vehicle_observation import PartialVehicleObservation


DATA=Path(__file__).parent/'data'/'d100-case1-full-id2-interior-face.json'


def _observation(row):
    return PartialVehicleObservation(
        tuple(row['center_xy']),
        tuple(tuple(tuple(point)for point in piece)for piece in row['footprints']),
        tuple(row['surface_center_xy']),row['model_length_m'],row['model_width_m'],
        tuple(tuple(axis)for axis in row['point_axes']),
        tuple((tuple(axis),low,high)for axis,low,high in row['interval_axes']))


def fixture():
    value=json.loads(DATA.read_text());before=value['before']
    tracker=RoadObstacleTracking(heading_provider=lambda center:value['heading_rad'])
    tracker.source_ns=value['tracker_source_ns'];tracker._next_id=2
    tracker.source_support_association=True;tracker.process_modes={1:True}
    previous=Observation(tuple(before['state'][:2]),(),None,4.93,2.12)
    track=Track(before['identifier'],np.asarray(before['state'],dtype=float),
        np.asarray(before['covariance'],dtype=float),before['first_ns'],
        before['observed_ns'],before['frames'],previous,history=[],
        motion_velocity=np.asarray(before['motion_velocity'],dtype=float),
        motion_sigma=before['motion_sigma'])
    tracker.tracks={track.identifier:track}
    return value,tracker,[_observation(row)for row in value['observations']]


def merge(value,tracker,observations,owners=None,models=None,*,filter_model=True):
    return merge_owned_intervals(observations,
        value['source_owners'] if owners is None else owners,
        value['models'] if models is None else models,tracker.tracks,
        value['source_ns'],tracker.process_modes,tracker.source_ns,
        tracker if filter_model else None)


def _shift(observed,vector):
    vector=np.asarray(vector,dtype=float)
    return replace(observed,footprints=tuple(tuple(
        tuple(np.asarray(point)+vector)for point in piece)
        for piece in observed.footprints))


def _span(observed,axis):
    vertices=np.asarray([point for piece in observed.footprints for point in piece])
    return float(np.ptp(vertices@axis))


def _scale_axis(observed,axis,target_span):
    axis=np.asarray(axis,dtype=float)
    vertices=np.asarray([point for piece in observed.footprints for point in piece])
    projected=vertices@axis;midpoint=float((projected.min()+projected.max())/2)
    ratio=target_span/float(np.ptp(projected))
    return replace(observed,footprints=tuple(tuple(tuple(
        np.asarray(point)+(ratio-1.)*(float(np.asarray(point)@axis)-midpoint)*axis)
        for point in piece)for piece in observed.footprints))


def test_exact_case1_baseline_births_id2_but_upstream_merge_retains_primary_only():
    value,baseline,observations=fixture()
    original=baseline.update(value['source_ns'],observations,
                             source_owners=value['source_owners'])
    assert [track.identifier for track in original]==[1,2]
    expected=value['expected_primary_after']
    assert np.array_equal(original[0].state,np.asarray(expected['state']))
    assert np.array_equal(original[0].covariance,np.asarray(expected['covariance']))

    _,candidate,observations=fixture();before=copy.deepcopy(candidate.tracks[1])
    combined,owners,evidence=merge(value,candidate,observations)
    assert len(combined)==1 and owners==[1]
    assert combined[0].center_xy==observations[0].center_xy
    assert combined[0].point_axes==observations[0].point_axes
    assert combined[0].footprints==observations[0].footprints+observations[1].footprints
    assert np.array_equal(candidate.tracks[1].state,before.state)
    assert np.array_equal(candidate.tracks[1].covariance,before.covariance)
    assert candidate.tracks[1].history==before.history
    result=candidate.update(value['source_ns'],combined,source_owners=owners)
    assert [track.identifier for track in result]==[1]
    old,new=baseline.tracks[1],candidate.tracks[1]
    for name in ('state','covariance','motion_velocity'):
        assert np.array_equal(getattr(old,name),getattr(new,name))
    for name in ('frames','first_ns','observed_ns','history','motion_sigma','motion',
                 'motion_history_variances'):
        assert getattr(old,name)==getattr(new,name)
    proof=evidence[0]
    assert proof['kind']=='UNIQUE_OWNED_FULL_INTERIOR_FACE_INSIDE_MEASURED_AND_PREDICTED_BODY'
    assert proof['secondary_fitted_center_excluded_from_kf']
    assert proof['primary_original_2d_mahalanobis_gate_passed']
    assert proof['primary_original_2d_mahalanobis_cost']<=9.21
    assert proof['measurement_updates']==1 and proof['prior_expansion_m']==0.
    assert proof['primary_source_plane_body_zero_buffer']
    assert proof['predicted_owner_body_zero_buffer']
    assert min(proof['measured_longitudinal_end_margins_m'])>=.3
    assert min(proof['predicted_longitudinal_end_margins_m'])>=.3
    assert min(proof['measured_lateral_margins_m'])>0.
    assert min(proof['predicted_lateral_margins_m'])>0.


def test_case1_exact_source_plane_and_filter_epoch_prediction_numbers_are_retained():
    value,tracker,observations=fixture();combined,owners,evidence=merge(
        value,tracker,observations)
    assert len(combined)==1 and owners==[1]
    proof=evidence[0]
    assert proof['filter_prediction_dt_s']==pytest.approx(.084,abs=1e-15)
    assert proof['secondary_raw_longitudinal_span_m']==pytest.approx(
        .41808073136871826,abs=1e-12)
    assert proof['secondary_raw_lateral_span_m']==pytest.approx(
        2.001332259587798,abs=1e-12)
    assert proof['measured_longitudinal_end_margins_m']==pytest.approx(
        [2.7315355305518096,1.7803837380795358],abs=1e-12)
    assert proof['predicted_longitudinal_end_margins_m']==pytest.approx(
        [2.341418944423724,2.1696035470747836],abs=1e-12)
    assert proof['combined_raw_longitudinal_span_m']<=4.93+.6
    assert proof['combined_raw_lateral_span_m']<=2.12+.6


@pytest.mark.parametrize('case',(
    'no_owner','stale_owner','unknown_owner','previous_unconditioned_owner',
    'current_unconditioned_owner','predicted_heading_mismatch',
    'nonfinite_primary_gate','secondary_partial','secondary_interval',
    'secondary_non_native','primary_partial','raw_owner_mismatch',
    'different_native_link','different_native_heading','adjacent_vehicle',
    'nose_to_tail_vehicle','longitudinal_margin_below_0_3','too_narrow',
    'too_wide','too_thick','lateral_boundary_contact','invalid_footprint',
    'positive_raw_overlap','raw_contact','missing_filter_model'))
def test_case1_uncertain_or_independent_full_faces_remain_separate(case):
    value,tracker,observations=fixture();owners=list(value['source_owners'])
    models=copy.deepcopy(value['models']);yaw=value['heading_rad']
    forward=np.array((math.cos(yaw),math.sin(yaw)))
    left=np.array((-forward[1],forward[0]))
    if case=='no_owner':owners[1]=None
    if case=='stale_owner':tracker.tracks[1].observed_ns=value['source_ns']-600_000_001
    if case=='unknown_owner':tracker.tracks[1].frames=1
    if case=='previous_unconditioned_owner':tracker.process_modes[1]=False
    if case=='current_unconditioned_owner':tracker.heading_provider=lambda center:yaw+math.pi/2
    if case=='predicted_heading_mismatch':
        tracker.heading_provider=lambda center:models[0]['native_heading_rad']+.0500001
    if case=='nonfinite_primary_gate':
        tracker.original_gate=lambda *args:(math.nan,True)
    if case=='secondary_partial':
        observations[1]=replace(observations[1],point_axes=(observations[1].point_axes[0],))
    if case=='secondary_interval':
        observations[1]=replace(observations[1],interval_axes=((forward,-1.,1.),))
    if case=='secondary_non_native':
        root=math.sqrt(.5);observations[1]=replace(observations[1],
            point_axes=((root,root),(-root,root)))
    if case=='primary_partial':
        observations[0]=replace(observations[0],point_axes=(observations[0].point_axes[0],))
    if case=='raw_owner_mismatch':models[1]['raw_support_owner']=2
    if case=='different_native_link':models[1]['native_link']='A_DIFFERENT_LINK'
    if case=='different_native_heading':
        models[1]['native_heading_rad']=models[0]['native_heading_rad']+.0500001
    if case=='adjacent_vehicle':observations[1]=_shift(observations[1],2.2*left)
    if case=='nose_to_tail_vehicle':observations[1]=_shift(observations[1],4.93*forward)
    if case=='longitudinal_margin_below_0_3':
        bounds=_bounds(observations[0],models);vertices=np.asarray([
            point for piece in observations[1].footprints for point in piece])
        margin=float((vertices@forward).min()-bounds[0][1])
        observations[1]=_shift(observations[1],(.299-margin)*forward)
    if case=='too_narrow':observations[1]=_scale_axis(observations[1],left,.79*2.12)
    if case=='too_wide':observations[1]=_scale_axis(observations[1],left,2.120001)
    if case=='too_thick':observations[1]=_scale_axis(observations[1],forward,.76)
    if case=='lateral_boundary_contact':
        axis,low,_=_bounds(observations[0],models)[1]
        vertices=np.asarray([point for piece in observations[1].footprints
                             for point in piece])
        observations[1]=_shift(observations[1],
            (low-float((vertices@axis).min()))*axis)
        shifted=np.asarray([point for piece in observations[1].footprints
                            for point in piece])
        assert float((shifted@axis).min()-low)==pytest.approx(0.,abs=1e-12)
    if case=='invalid_footprint':
        point=observations[1].footprints[0][0]
        observations[1]=replace(observations[1],
            footprints=((point,point,point),)+observations[1].footprints[1:])
    if case=='positive_raw_overlap':
        primary_forward=_bounds(observations[0],models)[0][0]
        observations[1]=_shift(observations[1],-1.3*primary_forward)
    if case=='raw_contact':
        primary=unary_union([Polygon(piece)for piece in observations[0].footprints])
        secondary=unary_union([Polygon(piece)for piece in observations[1].footprints])
        primary_point,secondary_point=nearest_points(primary,secondary)
        delta=(np.asarray(primary_point.coords[0])
               -np.asarray(secondary_point.coords[0]))
        observations[1]=_shift(observations[1],delta)
        contacted=unary_union([Polygon(piece)for piece in observations[1].footprints])
        assert primary.intersects(contacted) and primary.intersection(contacted).area==0.
    combined,actual_owners,evidence=merge(value,tracker,observations,owners,models,
                                           filter_model=case!='missing_filter_model')
    assert combined==observations
    assert actual_owners==owners
    assert not evidence


def test_case1_primary_original_gate_failure_cannot_suppress_secondary_birth():
    value,tracker,observations=fixture();yaw=value['heading_rad']
    forward=np.array((math.cos(yaw),math.sin(yaw)))
    tracker.tracks[1].state[:2]+=.9*forward
    cost,conditioned=tracker.original_gate(tracker.tracks[1],value['source_ns'],observations[0])
    assert conditioned and cost>9.21
    combined,owners,evidence=merge(value,tracker,observations)
    assert combined==observations and owners==value['source_owners'] and not evidence


@pytest.mark.parametrize('case',('multiple_secondaries','multiple_primaries'))
def test_case1_multiple_full_faces_are_ambiguous_and_remain_independent(case):
    value,tracker,observations=fixture();owners=list(value['source_owners'])
    if case=='multiple_secondaries':
        observations.append(copy.deepcopy(observations[1]));owners.append(1)
    else:
        observations.append(copy.deepcopy(observations[0]));owners.append(None)
    combined,actual_owners,evidence=merge(value,tracker,observations,owners)
    assert combined==observations and actual_owners==owners and not evidence


def test_full_face_path_requires_explicit_ordered_filter_epoch_but_old_calls_fail_closed():
    value,tracker,observations=fixture()
    combined,owners,evidence=merge_owned_intervals(observations,value['source_owners'],
        value['models'],tracker.tracks,value['source_ns'],tracker.process_modes)
    assert combined==observations and owners==value['source_owners'] and not evidence
    with pytest.raises(ValueError,match='ordered positive filter source'):
        merge_owned_intervals(observations,value['source_owners'],value['models'],
            tracker.tracks,value['source_ns'],tracker.process_modes,value['source_ns'],tracker)

"""Real R11b duplicate birth; do not change either KF or raw collision solids."""
import copy
from dataclasses import replace
import json
import math
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from shapely.geometry import Polygon
from edgenode_dynamic_tracking.kinematics import Observation,Track
from edgenode_dynamic_tracking.vehicle_observation import nearest_native
from edgenode_dynamic_overtake.road_kinematics import RoadObstacleTracking,measurement
from edgenode_dynamic_overtake.traffic import rectangle
from edgenode_dynamic_overtake.vehicle_observation import PartialVehicleObservation
from edgenode_dynamic_overtake.surface_owner import bounded_surface_owner


def observation(value):
    value=copy.deepcopy(value)
    for key in ('center_xy','surface_center_xy'):
        if value.get(key)is not None:value[key]=tuple(value[key])
    value['footprints']=tuple(tuple(tuple(p)for p in part)for part in value['footprints'])
    if 'point_axes'in value:
        value['point_axes']=tuple(tuple(a)for a in value['point_axes'])
        value['interval_axes']=tuple((tuple(a),lo,hi)for a,lo,hi in value['interval_axes'])
        return PartialVehicleObservation(**value)
    return Observation(**value)


def actual(fixture='d100-r11b-owned-partial-view.json'):
    value=json.loads((Path(__file__).parent/'data'/fixture).read_text())
    matcher=SimpleNamespace(links=value['native_links'],bbox_candidate=lambda *a:True)
    def heading(center):return math.radians(nearest_native(matcher,center)[1])
    result=RoadObstacleTracking(heading_provider=heading)
    state=copy.deepcopy(value['filter_before']);tracks=state.pop('tracks')
    state['process_modes']={int(k):v for k,v in state['process_modes'].items()}
    state['axis_histories']={int(k):v for k,v in state['axis_histories'].items()}
    for record in state['axis_histories'].values():record['axis']=np.asarray(record['axis'])
    result.__dict__.update(state)
    for key,record in tracks.items():
        extra=record.pop('axis_motion_evidence',None)
        variances=record.pop('motion_history_variances',None)
        for name in ('state','covariance','motion_velocity'):record[name]=np.asarray(record[name])
        record['observation']=observation(record['observation'])
        result.tracks[int(key)]=Track(**record)
        if extra is not None:result.tracks[int(key)].axis_motion_evidence=extra
        if variances is not None:result.tracks[int(key)].motion_history_variances=variances
    return value,result,[observation(o)for o in value['observations']]


def test_actual_existing_unique_owner_and_original_one_to_one_gate_are_reproduced():
    value,tracker,observations=actual();stamp=value['source_ns']
    dt=(stamp-tracker.source_ns)/1e9;owners=[]
    for observed,model in zip(observations,value['models']):
        parent=bounded_surface_owner(observed,tracker.tracks.values(),dt,stamp,
            model['native_heading_rad'],4.93,2.12)
        owners.append(parent.identifier if parent else None)
    assert owners==value['source_owners']==[1,None]
    original=tracker.update(stamp,observations)
    assert [t.identifier for t in original]==[1,2]
    for t in original:
        expected=value['filter_after'][str(t.identifier)]
        assert np.array_equal(t.state,np.asarray(expected['state']))
        assert np.array_equal(t.covariance,np.asarray(expected['covariance']))
    assert value['assignment']['columns']==[1]


def test_known_extra_partial_view_preserves_primary_state_and_every_original_piece():
    value,baseline,observations=actual();baseline.update(value['source_ns'],observations)
    _,tracker,observations=actual();result=tracker.update(value['source_ns'],observations,
        source_owners=value['source_owners'])
    assert [t.identifier for t in result]==[1]
    old,new=baseline.tracks[1],tracker.tracks[1]
    for name in ('state','covariance','motion_velocity'):
        assert np.array_equal(getattr(old,name),getattr(new,name))
    for name in ('frames','first_ns','observed_ns','history','motion_sigma'):
        assert getattr(old,name)==getattr(new,name)
    assert new.observation.footprints==observations[1].footprints+observations[0].footprints
    proof=tracker.source_part_associations[-1]
    assert proof['prior_expansion_m']==0. and proof['strict_current_body_containment']
    assert proof['original_statistical_gate_cost']==value['assignment']['cost'][0][0]
    assert proof['covariance_state_and_motion_history_unchanged_by_ownership']


def test_owned_one_axis_face_may_be_narrower_than_the_zero_buffer_primary_body():
    value,tracker,observations=actual()
    primary_width=observations[1].model_width_m
    observations[0]=replace(observations[0],model_width_m=primary_width-.2)
    result=tracker.update(value['source_ns'],observations,
        source_owners=value['source_owners'])
    assert [track.identifier for track in result]==[1]
    proof=tracker.source_part_associations[-1]
    assert proof['kind']=='UNIQUE_PRIOR_OWNED_PARTIAL_VIEW_AFTER_PRIMARY_KF_MATCH'
    assert proof['strict_current_body_containment']
    assert proof['prior_expansion_m']==0.


@pytest.mark.parametrize('width_delta',(-.01,.3000001,math.nan))
def test_owned_one_axis_face_never_widens_or_exceeds_the_calibrated_width_delta(width_delta):
    value,tracker,observations=actual()
    observations[0]=replace(observations[0],
        model_width_m=observations[1].model_width_m-width_delta)
    result=tracker.update(value['source_ns'],observations,
        source_owners=value['source_owners'])
    assert [track.identifier for track in result]==[1,2]
    assert not tracker.source_part_associations


@pytest.mark.parametrize('case',('no_owner','wrong_owner','stale_prior','unknown_prior',
    'unconditioned','statistical_rejection','full_position','outside_body','disabled'))
def test_uncertain_independent_or_invalid_view_keeps_its_original_hypothesis(case):
    value,tracker,observations=actual();owners=list(value['source_owners']);stamp=value['source_ns']
    if case=='no_owner':owners=[None,None]
    if case=='wrong_owner':owners[0]=999
    if case=='stale_prior':tracker.tracks[1].observed_ns=stamp-600_000_001
    if case=='unknown_prior':tracker.tracks[1].frames=1
    if case=='unconditioned':tracker.heading_provider=lambda center:None
    if case=='statistical_rejection':
        direction=np.asarray(observations[0].point_axes[0])
        observations[0]=replace(observations[0],center_xy=tuple(np.asarray(observations[0].center_xy)+100.*direction))
    if case=='full_position':observations[0]=replace(observations[0],point_axes=(observations[0].point_axes[0],observations[1].point_axes[0]),interval_axes=())
    if case=='outside_body':observations[0]=replace(observations[0],footprints=tuple(tuple((x+3.,y)for x,y in part)for part in observations[0].footprints))
    if case=='disabled':tracker.source_support_association=False
    assert len(tracker.update(stamp,observations,source_owners=owners))==2


def test_owner_metadata_mismatch_fails_before_advancing_source():
    value,tracker,observations=actual();before=tracker.source_ns
    with pytest.raises(ValueError,match='owner metadata'):
        tracker.update(value['source_ns'],observations,source_owners=[1])
    assert tracker.source_ns==before


def actual_r4_full_end_face():
    """Exact filter input at the R4 RETURN source which birthed ghost ID 2."""
    value=json.loads((Path(__file__).parent/'data'/'d100-r4-owned-full-end-face.json').read_text())
    def partial(row):
        row=copy.deepcopy(row);row.pop('raw_collision_piece_count',None)
        for key in ('center_xy','surface_center_xy'):
            row[key]=tuple(row[key])
        row['footprints']=tuple(tuple(tuple(p)for p in part)for part in row['footprints'])
        row['point_axes']=tuple(tuple(axis)for axis in row['point_axes'])
        row['interval_axes']=tuple((tuple(item['axis']),item['low'],item['high'])
                                   for item in row['interval_axes'])
        return PartialVehicleObservation(**row)
    before=value['filter_before'];heading=value['heading_rad']
    tracker=RoadObstacleTracking(
        measurement_std_m=math.sqrt(before['measurement_var']),
        acceleration_std_mps2=math.sqrt(before['acceleration_var']),
        max_missed_s=before['max_missed_ns']/1e9,
        lateral_std_mps2=math.sqrt(before['lateral_var']),
        heading_provider=lambda center:heading)
    tracker.source_ns=before['source_ns'];tracker._next_id=before['next_id']
    row=before['track'];prior=row['observation']
    track=Track(row['identifier'],np.asarray(row['state']),np.asarray(row['covariance']),
        row['first_ns'],row['observed_ns'],row['frames'],
        Observation(tuple(prior['center_xy']),(),tuple(prior['surface_center_xy']),
                    prior['model_length_m'],prior['model_width_m']),
        history=[],motion_velocity=np.asarray(row['motion_velocity']),
        motion_sigma=row['motion_sigma'])
    tracker.tracks={track.identifier:track};tracker.process_modes={1:True}
    return value,tracker,[partial(row)for row in value['observations']]


def test_actual_r4_owned_full_end_face_keeps_primary_update_and_all_raw_pieces():
    value,baseline,observations=actual_r4_full_end_face()
    original=baseline.update(value['source_ns'],observations)
    assert [track.identifier for track in original]==value['expected']['original_ids']
    # The portable fixture uses the recorded source-link heading as a constant;
    # the complete replay queries the exact native segment at each prediction.
    assert np.allclose(original[0].state,
                       np.asarray(value['expected']['retained_id1_state']),atol=5e-7,rtol=0.)
    assert np.allclose(original[0].covariance,
                       np.asarray(value['expected']['retained_id1_covariance']),atol=1e-5,rtol=0.)

    _,tracker,observations=actual_r4_full_end_face()
    tracker.source_support_association=True
    result=tracker.update(value['source_ns'],observations,
                          source_owners=value['source_owners'])
    assert [track.identifier for track in result]==value['expected']['candidate_ids']
    assert np.array_equal(result[0].state,original[0].state)
    assert np.array_equal(result[0].covariance,original[0].covariance)
    assert result[0].history==original[0].history
    assert np.array_equal(result[0].motion_velocity,original[0].motion_velocity)
    assert result[0].motion_sigma==original[0].motion_sigma
    assert result[0].frames==original[0].frames
    assert result[0].observed_ns==original[0].observed_ns
    assert len(result[0].observation.footprints)==value['expected']['candidate_piece_count']
    assert result[0].observation.footprints==observations[1].footprints+observations[0].footprints
    proof=tracker.source_part_associations[-1]
    assert proof['kind']=='UNIQUE_PRIOR_OWNED_FULL_END_FACE_INSIDE_PRIMARY_RAW_BODY'
    assert proof['original_statistical_gate_cost']==pytest.approx(
        value['expected']['original_statistical_gate_cost'])
    assert proof['strict_current_body_containment'] and proof['prior_expansion_m']==0.
    assert proof['covariance_state_and_motion_history_unchanged_by_ownership']


@pytest.mark.parametrize('case',('no_owner','statistical_rejection','different_length',
    'wider_model','much_narrower_model','has_interval','surface_too_far',
    'surface_missing','axes_not_native','axes_not_unit','nonfinite_owner_width',
    'no_positive_raw_overlap'))
def test_r4_full_end_face_requires_every_independent_safety_proof(case):
    value,tracker,observations=actual_r4_full_end_face();tracker.source_support_association=True
    owners=list(value['source_owners'])
    if case=='no_owner':owners[0]=None
    if case=='statistical_rejection':
        observations[0]=replace(observations[0],center_xy=(301.,1758.))
    if case=='different_length':observations[0]=replace(observations[0],model_length_m=4.8)
    if case=='wider_model':observations[0]=replace(observations[0],model_width_m=2.3)
    if case=='much_narrower_model':observations[0]=replace(observations[0],model_width_m=1.5)
    if case=='has_interval':
        observations[0]=replace(observations[0],interval_axes=((observations[0].point_axes[0],-1.,1.),))
    if case=='surface_too_far':
        observations[0]=replace(observations[0],surface_center_xy=(201.5,1657.))
    if case=='surface_missing':observations[0]=replace(observations[0],surface_center_xy=None)
    if case=='axes_not_native':
        root=math.sqrt(.5)
        observations[0]=replace(observations[0],point_axes=((root,root),(-root,root)))
    if case=='axes_not_unit':
        observations[0]=replace(observations[0],point_axes=tuple(
            tuple(2.*value for value in axis)for axis in observations[0].point_axes))
    if case=='nonfinite_owner_width':
        observations[1]=replace(observations[1],model_width_m=math.nan)
    if case=='no_positive_raw_overlap':
        observations[1]=replace(observations[1],footprints=observations[1].footprints[:-1])
    result=tracker.update(value['source_ns'],observations,source_owners=owners)
    assert [track.identifier for track in result]==[1,2]
    assert not tracker.source_part_associations


def test_two_full_end_faces_claiming_one_owner_remain_independent_hypotheses():
    value,tracker,observations=actual_r4_full_end_face();tracker.source_support_association=True
    observations.append(copy.deepcopy(observations[0]))
    result=tracker.update(value['source_ns'],observations,source_owners=[1,None,1])
    assert [track.identifier for track in result]==[1,2,3]
    assert not tracker.source_part_associations


def actual_r5_narrow_end_face():
    """Restore the exact R5 case2 filter input which birthed ghost ID 2."""
    value=json.loads((Path(__file__).parent/'data'/'d100-r5-owned-narrow-end-face.json').read_text())

    def partial(row):
        row=copy.deepcopy(row);row.pop('raw_collision_piece_count',None)
        for key in ('center_xy','surface_center_xy'):
            if row.get(key)is not None:row[key]=tuple(row[key])
        row['footprints']=tuple(tuple(tuple(point)for point in piece)
                                for piece in row['footprints'])
        row['point_axes']=tuple(tuple(axis)for axis in row['point_axes'])
        intervals=[]
        for interval in row['interval_axes']:
            if isinstance(interval,dict):
                intervals.append((tuple(interval['axis']),interval['low'],interval['high']))
            else:
                axis,low,high=interval;intervals.append((tuple(axis),low,high))
        row['interval_axes']=tuple(intervals)
        return PartialVehicleObservation(**row)

    matcher=SimpleNamespace(links=value['native_links'],bbox_candidate=lambda *args:True)
    def heading(center):
        native=nearest_native(matcher,center)
        return None if native is None else math.radians(native[1])

    before=copy.deepcopy(value['replay_filter_before'])
    tracker=RoadObstacleTracking(
        measurement_std_m=math.sqrt(before['measurement_var']),
        acceleration_std_mps2=math.sqrt(before['acceleration_var']),
        max_missed_s=before['max_missed_ns']/1e9,
        lateral_std_mps2=math.sqrt(before['lateral_var']),
        heading_provider=heading)
    tracks=before.pop('tracks')
    before['process_modes']={int(key):enabled
                             for key,enabled in before['process_modes'].items()}
    before['axis_histories']={int(key):history
                              for key,history in before['axis_histories'].items()}
    for history in before['axis_histories'].values():
        history['axis']=np.asarray(history['axis'])
    tracker.__dict__.update(before)
    tracker.source_support_association=True
    tracker.source_part_associations=[]
    for key,record in tracks.items():
        record=copy.deepcopy(record)
        evidence=record.pop('axis_motion_evidence',None)
        variances=record.pop('motion_history_variances',None)
        for name in ('state','covariance','motion_velocity'):
            record[name]=np.asarray(record[name])
        record['observation']=partial(record['observation'])
        tracker.tracks[int(key)]=Track(**record)
        if evidence is not None:
            tracker.tracks[int(key)].axis_motion_evidence=evidence
        if variances is not None:
            tracker.tracks[int(key)].motion_history_variances=variances
    observations=[partial(row)for row in value['replay_filter_input']['observations']]
    return value,tracker,observations


def r5_original_gate_costs(tracker,observations,stamp):
    """Recompute the unchanged source-time Mahalanobis costs before update."""
    track=copy.deepcopy(tracker.tracks[1]);dt=(stamp-tracker.source_ns)/1e9
    transition=np.eye(4);transition[0,2]=transition[1,3]=dt
    gain=np.array(((dt*dt/2,0.),(0.,dt*dt/2),(dt,0.),(0.,dt)))
    predicted_state=transition@track.state
    heading=tracker.heading_provider(predicted_state[:2])
    forward=np.array((math.cos(heading),math.sin(heading)))
    left=np.array((-forward[1],forward[0]))
    process=(tracker.acceleration_var*np.outer(forward,forward)
             +tracker.lateral_var*np.outer(left,left))
    predicted_covariance=(transition@track.covariance@transition.T
                          +gain@process@gain.T)
    costs=[]
    for observed in observations:
        matrix,measured=measurement(observed,predicted_state)
        residual=measured-matrix@predicted_state
        innovation=(matrix@predicted_covariance@matrix.T
                    +np.eye(len(measured))*tracker.measurement_var)
        costs.append(float(residual@np.linalg.inv(innovation)@residual))
    return costs


def test_actual_r5_native_link_headings_and_original_hungarian_assignment_are_exact():
    value,tracker,observations=actual_r5_narrow_end_face()
    matcher=SimpleNamespace(links=value['native_links'],bbox_candidate=lambda *args:True)
    for check in value['native_heading_checks']:
        native=nearest_native(matcher,check['center_xy'])
        assert native[2]==check['native_link']=='A219BS010310'
        assert math.radians(native[1])==check['heading_rad']
    costs=r5_original_gate_costs(tracker,observations,value['source_ns'])
    expected=value['expected'];gates=expected['statistical_gates']
    assert costs==pytest.approx([row['mahalanobis_cost']for row in gates],abs=1e-14)
    assert all(cost<=row['threshold']for cost,row in zip(costs,gates))
    assert costs[1]<costs[0]
    assignment=expected['hungarian_assignment']
    assert assignment['selected_observation_index']==1
    assert assignment['unmatched_prior_owner_observation_index']==0


def test_actual_r5_baseline_births_id2_but_candidate_retains_id1_without_second_update():
    value,baseline,observations=actual_r5_narrow_end_face()
    original=baseline.update(value['source_ns'],observations)
    expected=value['expected']
    assert [track.identifier for track in original]==expected['baseline_ids']==[1,2]
    for track,row in zip(original,expected['baseline_tracks']):
        assert track.identifier==row['id']
        assert np.array_equal(track.state,np.asarray(row['state']))
        assert np.array_equal(track.covariance,np.asarray(row['covariance']))

    _,candidate,observations=actual_r5_narrow_end_face()
    result=candidate.update(value['source_ns'],observations,
                            source_owners=value['replay_filter_input']['owners'])
    assert [track.identifier for track in result]==expected['candidate_ids']==[1]
    old,new=baseline.tracks[1],candidate.tracks[1]
    for name in ('state','covariance','motion_velocity'):
        assert np.array_equal(getattr(old,name),getattr(new,name))
    for name in ('frames','first_ns','observed_ns','history','motion_sigma','motion',
                 'axis_motion_evidence','motion_history_variances'):
        assert getattr(old,name)==getattr(new,name)
    expected_track=expected['candidate_tracks'][0]
    assert np.array_equal(new.state,np.asarray(expected_track['state']))
    assert np.array_equal(new.covariance,np.asarray(expected_track['covariance']))
    assert new.observation.footprints==observations[1].footprints+observations[0].footprints
    assert len(new.observation.footprints)==expected['candidate_combined_raw_piece_count']==6
    proof=candidate.source_part_associations
    assert proof==expected['candidate_source_part_associations']
    assert proof[0]['original_statistical_gate_cost']==pytest.approx(1.003958743071503)
    assert proof[0]['covariance_state_and_motion_history_unchanged_by_ownership']


def test_actual_r5_zero_buffer_body_width_and_union_bounds_are_proved_from_raw_pieces():
    value,tracker,observations=actual_r5_narrow_end_face()
    result=tracker.update(value['source_ns'],observations,
                          source_owners=value['replay_filter_input']['owners'])
    owner=result[0];expected=value['expected'];yaw=tracker.heading_provider(owner.state[:2])
    body=Polygon(rectangle(owner.state[:2],yaw,
                           owner.observation.model_length_m,
                           owner.observation.model_width_m))
    extra_shapes=[Polygon(piece)for piece in observations[0].footprints]
    assert all(body.covers(shape)for shape in extra_shapes)
    assert [shape.area for shape in extra_shapes]==pytest.approx(
        expected['extra_raw_piece_areas_m2'],abs=1e-15)
    width_delta=observations[1].model_width_m-observations[0].model_width_m
    assert width_delta==expected['owner_minus_extra_width_m']
    assert 0.<width_delta<=.3
    vertices=np.asarray([point for observed in observations
                         for piece in observed.footprints for point in piece])
    forward=np.array((math.cos(yaw),math.sin(yaw)))
    left=np.array((-forward[1],forward[0]))
    longitudinal=float(np.ptp(vertices@forward));lateral=float(np.ptp(vertices@left))
    assert longitudinal==pytest.approx(expected['combined_longitudinal_span_m'],abs=1e-12)
    assert lateral==pytest.approx(expected['combined_lateral_span_m'],abs=1e-12)
    assert longitudinal<=expected['allowed_combined_longitudinal_span_m']
    assert lateral<=expected['allowed_combined_lateral_span_m']
    assert tracker.source_part_associations[0]['strict_current_body_containment']
    assert tracker.source_part_associations[0]['prior_expansion_m']==0.


@pytest.mark.parametrize('case',(
    'candidate_wider','candidate_more_than_0_3m_narrower','width_missing',
    'width_nonfinite','outside_body','wrong_owner','no_owner','stale_owner',
    'immature_owner','nonmoving_owner','unconditioned_owner',
    'statistical_rejection'))
def test_actual_r5_candidate_requires_every_width_owner_body_motion_and_gate_proof(case):
    value,tracker,observations=actual_r5_narrow_end_face()
    owners=list(value['replay_filter_input']['owners']);stamp=value['source_ns']
    if case=='candidate_wider':
        observations[0]=replace(observations[0],
            model_width_m=observations[1].model_width_m+.001)
    if case=='candidate_more_than_0_3m_narrower':
        observations[0]=replace(observations[0],
            model_width_m=observations[1].model_width_m-.3000001)
    if case=='width_missing':
        observations[0]=replace(observations[0],model_width_m=None)
    if case=='width_nonfinite':
        observations[0]=replace(observations[0],model_width_m=math.nan)
    if case=='outside_body':
        observations[0]=replace(observations[0],footprints=tuple(
            tuple((x+3.,y)for x,y in piece)for piece in observations[0].footprints))
    if case=='wrong_owner':owners[0]=999
    if case=='no_owner':owners[0]=None
    if case=='stale_owner':tracker.tracks[1].observed_ns=stamp-600_000_001
    if case=='immature_owner':tracker.tracks[1].frames=1
    if case=='nonmoving_owner':
        tracker.tracks[1].motion_velocity=np.zeros(2);tracker.tracks[1].motion_sigma=.01
    if case=='unconditioned_owner':tracker.heading_provider=lambda center:None
    if case=='statistical_rejection':
        axis=np.asarray(observations[0].point_axes[0])
        observations[0]=replace(observations[0],center_xy=tuple(
            np.asarray(observations[0].center_xy)+100.*axis))
    result=tracker.update(stamp,observations,source_owners=owners)
    assert [track.identifier for track in result]==[1,2]
    assert not tracker.source_part_associations


def test_actual_r5_owner_metadata_shape_mismatch_fails_closed_without_advancing_source():
    value,tracker,observations=actual_r5_narrow_end_face();before=tracker.source_ns
    state=tracker.tracks[1].state.copy();covariance=tracker.tracks[1].covariance.copy()
    with pytest.raises(ValueError,match='owner metadata'):
        tracker.update(value['source_ns'],observations,source_owners=[1])
    assert tracker.source_ns==before
    assert np.array_equal(tracker.tracks[1].state,state)
    assert np.array_equal(tracker.tracks[1].covariance,covariance)

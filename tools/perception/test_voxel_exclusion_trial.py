import copy
import importlib.util
from pathlib import Path
import pytest

spec=importlib.util.spec_from_file_location('voxel_trial',Path(__file__).with_name('voxel_exclusion_trial.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
BODY=dict(front_m=2.9,rear_m=2.9,left_m=1.4,right_m=1.4)


def source(extra=()):
    return dict(spatial_occupancy=dict(frame_id='base_link',voxel_size_m=.35,stamp_s=100.,
        tf_status='EXACT_STAMP',raw_payload_sha256='a'*64),
        spatial_occupied_voxels=copy.deepcopy(m.TARGETS)+list(extra),
        local_points_xyz=[[0.,0.,0.],[20.,0.,0.]],ego_map=[0.,0.,0.],ego_speed_kmh=0.,
        inputs={k:dict(stamp_s=100.,receipt_monotonic_s=100.) for k in ('lidar','global','local')},
        tf=[dict(requested_stamp_s=100.)]*2,spatial_context_aligned=True)


def run(s,manifest=None,now=100.05):
    return m.compare(s,manifest or m.make_manifest(s),BODY,now_s=now,monotonic_s=now)


def test_only_explicit_four_ids_removed_and_original_not_mutated():
    s=source();original=copy.deepcopy(s);r=run(s)
    assert r['exclusion_applied']
    assert r['original']['status']=='PATH_BLOCKED'
    assert r['original_intersection_count']==4
    assert r['trial_intersection_count']==0
    assert r['trial']['status']=='PATH_UNKNOWN'
    assert not r['trial']['clearance_qualified']
    assert s==original
    assert 'control_evidence' not in r
    assert not r['safety_producer']
    assert r['retained_occupied_voxels']==[]
    assert r['operational_inputs_modified'] is False


def test_current_morai_design_wrapper_matches_existing_trial_model():
    model=dict(scope='OFFLINE_TEST_MODEL_NOT_ACTIVE_VEHICLE_APPROVAL',vehicle=BODY)
    assert m.trial_vehicle(model)==BODY
    assert m.trial_vehicle(dict(model=model))==BODY
    with pytest.raises(ValueError):m.trial_vehicle(dict(model=dict(vehicle=BODY)))


def test_simulation_manifest_cannot_be_marked_for_operational_application():
    s=source([[30,0,1]]);manifest=m.make_manifest(s)
    assert manifest['simulation_diagnostic_only'] is True
    manifest['apply_to_operational_inputs']=True
    result=run(s,manifest)
    assert not result['exclusion_applied']
    assert result['trial']['status']=='PATH_BLOCKED'


@pytest.mark.parametrize('extra,expected', [([[30,0,1]],'PATH_BLOCKED'),
    ([[30,1,1],[30,-1,1]],'PATH_BLOCKED'),([[9,0,1]],'PATH_BLOCKED'),
    ([[8,8,1]],'PATH_UNKNOWN'),([[8,0,2]],'PATH_BLOCKED')])
def test_other_forward_stopped_vehicle_nearby_and_offpath_voxels_retained(extra,expected):
    s=source(extra);r=run(s)
    assert r['trial_voxel_count']==len(extra)
    assert r['retained_occupied_voxels']==extra
    assert r['trial']['status']==expected
    if expected=='PATH_BLOCKED':assert r['trial_intersection_count']>0
    assert r['trial']['clearance_qualified'] is False


@pytest.mark.parametrize('change',['stamp','raw','new_cell','path','pose','grid'])
def test_manifest_never_excludes_new_scan_or_changed_scene(change):
    s=source();manifest=m.make_manifest(s)
    if change=='stamp':
        s['spatial_occupancy']['stamp_s']=100.01
    if change=='raw':s['spatial_occupancy']['raw_payload_sha256']='b'*64
    if change=='new_cell':s['spatial_occupied_voxels'].append([9,0,1])
    if change=='path':s['local_points_xyz'][-1][0]=19.
    if change=='pose':s['ego_map'][0]=.01
    if change=='grid':s['spatial_occupancy']['voxel_size_m']=.3
    r=run(s,manifest)
    assert r['exclusion_applied'] is False
    assert r['original_intersection_count']==r['trial_intersection_count']
    assert r['excluded_voxels']==[]


@pytest.mark.parametrize('change',['missing','tf','stale','path_invalid'])
def test_missing_tf_stale_or_path_error_never_excludes_or_clears(change):
    s=source();manifest=m.make_manifest(s);now=100.05
    if change=='missing':s.pop('spatial_occupancy')
    if change=='tf':s['tf']=[]
    if change=='stale':now=100.6
    if change=='path_invalid':s['spatial_context_aligned']=False
    r=run(s,manifest,now)
    assert not r['exclusion_applied']
    assert r['trial']['status']=='PATH_UNKNOWN'
    assert not r['trial']['clearance_qualified']


def test_trial_payload_cannot_be_used_as_control_safety_evidence():
    from edgenode_planning.control_safety_gate import ControlSafetyGate
    r=run(source());g=ControlSafetyGate();g.receive(r,100.05)
    output=g.evaluate(enabled=True,now=100.05,monotonic_s=100.05,target=20.,
        route_id='route',owners_valid=True,planning_valid=True)
    assert output['selected_target_speed_kmh']==0.
    assert output['state']=='INPUT_STALE'
    assert not output['overtake_execution_enabled']


def test_snapshot_markers_keep_original_positions_and_explicit_trial_colors():
    import publish_voxel_exclusion_snapshot as view
    s=source();r=run(s);r['original_source_sha256']=m.digest(s)
    record=dict(source=s,tf={'map<-base_link':dict(requested_stamp_s=100.,
        translation=[10.,20.,0.],quaternion=[0.,0.,0.,1.])})
    array=view.build(record,r)
    groups={v.ns:v for v in array.markers}
    removed=groups['counterfactual_excluded_magenta_NOT_FILTER_RULE']
    assert len(removed.points)==4
    assert (removed.color.r,removed.color.g,removed.color.b)==(1.,0.,1.)
    assert removed.points[0].x==pytest.approx(12.975)
    assert 'NOT LIVE SAFETY' in groups['COUNTERFACTUAL_RECORD_NOT_LIVE_SAFETY'].text
    assert all(v.header.frame_id=='map' and v.header.stamp.sec==100 for v in array.markers)
    altered=copy.deepcopy(s);altered['ego_map'][0]=1.
    with pytest.raises(ValueError,match='IDENTITY_MISMATCH'):
        view.build(dict(record,source=altered),r)

import copy
import importlib.util
from pathlib import Path

spec=importlib.util.spec_from_file_location('path_audit',Path(__file__).with_name('audit_path_unknown.py'))
a=importlib.util.module_from_spec(spec);spec.loader.exec_module(a)


def capture():
    return dict(source=dict(inputs={k:dict(stamp_s=100.,receipt_monotonic_s=100.) for k in ('lidar','global','local')},
        ego_map=[0.,0.,0.],spatial_context_aligned=True,localization=dict(before_stamp_s=100.,after_stamp_s=100.),
        global_points_xyz=[[0.,0.,0.],[20.,0.,0.]],local_points_xyz=[[0.,0.,0.],[20.,0.,0.]],
        tf=[dict(requested_stamp_s=100.)]*2),packet=dict(tf_status='EXACT_STAMP'))


def test_missing_body_does_not_hide_other_independent_checks_or_mutate_source():
    c=capture();before=copy.deepcopy(c)
    r=a.audit(c,{},dict(required_trial_swept_cells=10,missing_required_after_occlusion=8),now_s=100.1,monotonic_s=100.1)
    assert r['checks']['vehicle_outline']['status']=='UNVERIFIED'
    assert r['checks']['occupancy_freshness']['status']=='OBSERVED'
    assert r['checks']['tf']['status']=='OBSERVED_EXACT_REQUEST'
    assert r['checks']['forward_coverage']['status']=='INCOMPLETE_UNQUALIFIED'
    assert r['checks']['stop_latch']['status']=='NOT_A_PATH_INPUT'
    assert r['clearance_qualified'] is False
    assert c==before


def test_tf_failure_and_expiry_and_route_mismatch_are_not_collapsed_into_body_error():
    c=capture();c['source']['tf']=[]
    r=a.audit(c,{}, {},now_s=100.6,monotonic_s=100.6,expected_route='other')
    assert r['checks']['tf']['status']=='FAILED'
    assert r['checks']['occupancy_freshness']['status']=='FAILED'
    assert r['checks']['route_identity']['status']=='FAILED'
    assert r['checks']['vehicle_outline']['status']=='UNVERIFIED'


def test_even_complete_support_counts_are_never_a_clear_certificate():
    r=a.audit(capture(),{},dict(required_trial_swept_cells=10,missing_required_after_occlusion=0),now_s=100.1,monotonic_s=100.1)
    assert r['checks']['forward_coverage']['status']=='OBSERVED_SUPPORT_ONLY_UNQUALIFIED'
    assert r['execution_status']=='EXECUTION_NOT_AUTHORIZED'
    assert not r['safety_producer']
    assert 'control_evidence' not in r

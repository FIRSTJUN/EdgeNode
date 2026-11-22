"""Temporary contract fixtures only, not simulator qualification artifacts."""
import hashlib
import json
from edgenode_perception.apf_simple_evidence import load_simple_evidence,CHECKS


def test_boolean_claim_without_measured_artifacts_cannot_qualify(tmp_path):
    path=tmp_path/'claim.json'
    path.write_text(json.dumps(dict(schema=2,provenance='REAL_REVIEWED',scope='MORAI_KCITY_CONTROLLED_STATIC',
        checks={k:dict(status='VERIFIED',reference='test fixture',sample_count=1,
            metric=dict(value=0,acceptance_limit=1,units='fixture'),artifacts=[]) for k in CHECKS})))
    data,errors=load_simple_evidence(str(path));assert not data and 'ARTIFACT_MISSING' in errors[0]


def test_artifact_hash_scope_and_dimensions_checked(tmp_path):
    artifact=tmp_path/'measurement.txt';artifact.write_text('SYNTHETIC contract fixture only')
    reference=dict(path=artifact.name,sha256=hashlib.sha256(artifact.read_bytes()).hexdigest())
    record=dict(schema=2,provenance='REAL_REVIEWED',scope='MORAI_KCITY_CONTROLLED_STATIC',
        checks={k:dict(status='VERIFIED',reference='SYNTHETIC fixture',sample_count=1,
            metric=dict(value=0,acceptance_limit=1,units='fixture'),artifacts=[reference]) for k in CHECKS},
        vehicle=dict(half_length_m=2.9,half_width_m=1.4,wheelbase_m=2.84),
        decel_mps2=2,latency_s=.3,prediction_horizon_s=5,uncertainty_growth_mps=.1,
        velocity_error_bound_mps=.02,valid_until_s=100,lidar_frame='lidar',
        range_error_bound_m=.01,localization_xy_error_bound_m=.01,localization_yaw_error_bound_rad=.001,size_error_bound_m=.02,
        max_ego_speed_mps=.8,max_ego_yaw_rate_radps=.2,issued_at_s=20,measurement_start_s=1,measurement_end_s=10,valid_for_s=100,
        lidar_model=dict(horizontal_fov_deg=[-180,180],vertical_fov_deg=[-30,15],min_range_m=1,max_effective_range_m=40,scan_duration_s=.1,scan_period_s=.1),
        base_from_lidar=[[1,0,0,1],[0,1,0,0],[0,0,1,1],[0,0,0,1]],
        coverage_method='GROUND_SUPPORT_OCCLUSION_GRID_V1')
    path=tmp_path/'manifest.json';path.write_text(json.dumps(record))
    assert 'DERIVATION_MISSING' in load_simple_evidence(str(path))[1][0]
    artifact.write_text('changed')
    assert 'ARTIFACT_HASH_MISMATCH' in load_simple_evidence(str(path))[1][0]

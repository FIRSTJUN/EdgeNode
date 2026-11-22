"""Synthetic measurement-file contracts only. No real approval artifacts."""
import hashlib
import json
from pathlib import Path
from edgenode_perception.apf_measurement_evidence import build
from edgenode_perception.apf_simple_evidence import load_simple_evidence,runtime_evidence_errors


def test_missing_real_references_do_not_create_approval(tmp_path):
    session=tmp_path/'session.json';session.write_text(json.dumps(dict(provenance='REAL_RECORDED',inputs={})))
    out=tmp_path/'certificate.json';report=build(session,out,now=1000)
    assert report['status']=='BLOCKED' and not out.exists()
    assert 'INDEPENDENT_REFERENCE_REVIEW_MISSING' in report['blockers']
    assert Path(str(out)+'.report.json').exists()


def complete_fixture(tmp_path):
    original=tmp_path/'original_config.txt';original.write_text('SYNTHETIC fixture configuration, never deployed')
    common=dict(provenance='REAL_RECORDED',reference_source='SYNTHETIC fixture independent reference')
    vehicle=dict(length_m=4.9,width_m=1.9,wheelbase_m=2.84,vehicle_id='SYNTHETIC_ONLY',front_extent_m=2.5,rear_extent_m=2.4,left_extent_m=.95,right_extent_m=.95,height_m=1.5,top_extent_m=1.2,bottom_extent_m=-.3)
    sensor=dict(horizontal_fov_deg=[-180,180],vertical_fov_deg=[-30,15],min_range_m=1,max_effective_range_m=40,scan_duration_s=.1,scan_period_s=.1)
    settings=dict(common,vehicle=vehicle,lidar_model=sensor,lidar_frame='lidar',base_from_lidar=[[1,0,0,1],[0,1,0,0],[0,0,1,1],[0,0,0,1]],
        active_configuration_source=original.name,configuration_artifacts=[dict(path=original.name,sha256=hashlib.sha256(original.read_bytes()).hexdigest())],
        vehicle_dimension_samples=[dict(observed_m=[4.9,1.9,2.84],reference_m=[4.9,1.9,2.84],stamp_s=900+i) for i in range(10)])
    settings['base_link_extent_samples']=[dict(observed_m=[2.5,2.4,.95,.95],reference_m=[2.5,2.4,.95,.95],stamp_s=900+i) for i in range(10)]
    registration=dict(common,samples=[])
    for trial in range(3):
        for i in range(10):
            x=0 if trial==0 else i*.08;yaw=0 if trial<2 else i*.01
            registration['samples'].append(dict(observed_base_xyz_m=[10.001,0,0],reference_base_xyz_m=[10,0,0],
                ego_observed_xy_m=[x,0],ego_reference_xy_m=[x,0],ego_observed_yaw_rad=yaw,ego_reference_yaw_rad=yaw,
                stamp_s=900+trial*10+i*.1,trial_id=str(trial)))
    motion=dict(common,samples=[dict(observed_map_xy_m=[10.001,0],reference_map_xy_m=[10,0],observed_velocity_mps=[1.0001 if i%2 else .0001,0],
        reference_velocity_mps=[1 if i%2 else 0,0],observed_size_m=[1,1,1],reference_size_m=[1,1,1],classified_static=not i%2,visibility_case='fully_visible' if i%3 else 'partially_occluded',stamp_s=900+i) for i in range(10)])
    motion['prediction_trials']=[dict(samples=[dict(stamp_s=900+j,reference_map_xy_m=[10,0],observed_map_xy_m=[10.001,0]) for j in range(11)]) for _ in range(3)]
    visibility=dict(common,samples=[dict(case=case,algorithm_observed=case=='visible',reference_observed=case=='visible',sensor_range_m=10,stamp_s=900+i)
        for i,case in enumerate(['visible','occluded','outside_fov','beyond_range']*3)])
    braking=dict(common,trials=[dict(samples=[dict(stamp_s=920+run*5+i*.1,speed_mps=max(0,.8-i*.05),brake=.8) for i in range(20)]) for run in range(3)])
    for key,value in dict(settings=settings,registration=registration,distance_velocity=motion,visibility=visibility,braking=braking).items():
        (tmp_path/(key+'.json')).write_text(json.dumps(value))
    session=tmp_path/'session.json';session.write_text(json.dumps(dict(common,reviewer='SYNTHETIC unit fixture',
        inputs={k:k+'.json' for k in ['settings','registration','distance_velocity','visibility','braking']},
        acceptance=dict(controlled_prediction_horizon_s=10,valid_for_s=200,vehicle_dimension_error_m=.05,registration_error_m=.05,
            position_error_m=.05,velocity_error_mps=.01,size_error_m=.05,measured_uncertainty_growth_mps=.001,max_stop_distance_m=2))))
    return session


def test_measured_derivation_identity_expiry_and_artifact_change(tmp_path):
    session=complete_fixture(tmp_path);out=tmp_path/'certificate.json';report=build(session,out,now=1000)
    assert report['status']=='GENERATED',report['blockers']
    e,errors=load_simple_evidence(str(out));assert not errors
    assert e['decel_mps2']>.39 and e['valid_until_s']==1100
    assert e['lidar_model']['max_effective_range_m']==10
    assert runtime_evidence_errors(e,1001)==[]
    assert 'SIMPLE_QUALIFICATION_EXPIRED_OR_NOT_YET_VALID' in runtime_evidence_errors(e,1200)
    (tmp_path/'braking.json').write_text('{}')
    assert 'SIMPLE_EVIDENCE_ARTIFACT_CHANGED' in runtime_evidence_errors(e,1001)


def test_false_static_reference_prevents_generated_approval(tmp_path):
    session=complete_fixture(tmp_path);motion=tmp_path/'distance_velocity.json';raw=json.loads(motion.read_text())
    raw['samples'][1]['classified_static']=True;motion.write_text(json.dumps(raw))
    out=tmp_path/'certificate.json';report=build(session,out,now=1000)
    assert report['status']=='BLOCKED' and not out.exists()
    assert any('FALSE_STATIC' in r for r in report['blockers'])


def test_hand_editing_approved_numbers_cannot_bypass_reference_derivation(tmp_path):
    session=complete_fixture(tmp_path);out=tmp_path/'certificate.json'
    assert build(session,out,now=1000)['status']=='GENERATED'
    raw=json.loads(out.read_text());raw['decel_mps2']=100;out.write_text(json.dumps(raw))
    assert 'DERIVATION_MISMATCH' in load_simple_evidence(str(out))[1][0]


def test_failed_requalification_revokes_old_bundle_without_deleting_it(tmp_path):
    session=complete_fixture(tmp_path);out=tmp_path/'certificate.json'
    assert build(session,out,now=1000)['status']=='GENERATED'
    old,_=load_simple_evidence(str(out))
    source=json.loads(session.read_text());source['reviewer']='';session.write_text(json.dumps(source))
    assert build(session,out,now=1001)['status']=='BLOCKED' and out.exists()
    assert 'SIMPLE_QUALIFICATION_BUILD_BLOCKED' in runtime_evidence_errors(old,1001)

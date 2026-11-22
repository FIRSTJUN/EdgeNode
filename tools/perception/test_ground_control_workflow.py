"""All numerical maps/labels here are SYNTHETIC fixtures, never MORAI controls."""
import copy
import struct
import numpy as np
import pytest
from ground_control_workflow import read_surface_shapes,add_annotation,export_controls
from prepare_ground_reference import recorded_path
from audit_morai_native_failure import log_signature


def fixture():
    points=[[x,y,20.] for x in (3.,6.,10.) for y in (-1.,1.)]
    cat=dict(source_crs='EPSG:32652',features=[dict(layer='B3',source_id='SYNTHETIC',parts=[points])])
    bundle=dict(reference_image_sha256='synthetic-image',reference_stamp_ns=123456789,image_size=[640,480],T_map_base_at_image=np.eye(4).tolist())
    labels=dict(reference_image_sha256='synthetic-image',reference_stamp_ns=123456789,points=[])
    for i in range(6):
        add_annotation(cat,bundle,labels,f'B3/SYNTHETIC/0/{i}',[100.+i%2*250,200.+i//2*40],
            'Synthetic known ground corner '+str(i),'fixture',.5,.01,True)
    t=np.eye(4);t[2,3]=-20.
    registration=dict(verified=True,vertical_alignment_verified=True,independent_of_camera_model=True,
        source_crs='EPSG:32652',target_frame='map',evidence_id='SYNTHETIC_DATUM',catalogue_sha256='fixture-sha',
        reference_image_sha256='synthetic-image',reference_stamp_ns=123456789,T_map_source=t.tolist(),registration_uncertainty_m=.02)
    return cat,bundle,labels,registration


def test_verified_measured_coordinates_never_promote_calibration():
    cat,bundle,labels,registration=fixture();r=export_controls(cat,bundle,labels,registration,'fixture-sha')
    assert r['eligible_for_calibration_validation'] and not r['calibration_verified']
    assert np.allclose(np.asarray(r['ground_control_base_m'])[:,2],0)
    assert np.allclose(np.asarray(r['measured_points'][0]['source_utm52n_m'])[2],20)
    assert r['total_transform_uncertainty_m'] is None


@pytest.mark.parametrize('key',['verified','vertical_alignment_verified','independent_of_camera_model'])
def test_unverified_registration_does_not_invent_morai_coordinates(key):
    cat,bundle,labels,r=fixture();r[key]=False
    out=export_controls(cat,bundle,labels,r,'fixture-sha')
    assert out['status']=='UNKNOWN' and out['ground_control_base_m']==[]


def test_image_identity_time_and_source_versions_are_checked():
    cat,bundle,labels,r=fixture();labels['reference_stamp_ns']+=1
    with pytest.raises(ValueError,match='REFERENCE_IMAGE_OR_TIME'):export_controls(cat,bundle,labels,r,'fixture-sha')
    labels['reference_stamp_ns']-=1
    assert export_controls(cat,bundle,labels,r,'different-map')['ground_control_base_m']==[]


@pytest.mark.parametrize('sigma',[0.,float('nan'),True])
def test_uncertainty_is_required_not_defaulted(sigma):
    cat,bundle,labels,r=fixture();labels['points']=[]
    with pytest.raises(ValueError):add_annotation(cat,bundle,labels,'B3/SYNTHETIC/0/0',[100,200],'corner','operator',sigma,.1,False)


def test_unreviewed_points_and_insufficient_coverage_stay_unknown():
    cat,bundle,labels,r=fixture();labels['points'][0]['reviewed']=False
    assert not export_controls(cat,bundle,labels,r,'fixture-sha')['eligible_for_calibration_validation']
    labels['points'][0]['reviewed']=True
    for point in labels['points']:point['image_px']=[200,200]
    assert not export_controls(cat,bundle,labels,r,'fixture-sha')['eligible_for_calibration_validation']


def test_nonrigid_registration_is_rejected():
    cat,bundle,labels,r=fixture();r['T_map_source'][0][0]=2
    with pytest.raises(ValueError,match='RIGID'):export_controls(cat,bundle,labels,r,'fixture-sha')


def test_historical_path_is_preserved_or_absent_never_generated():
    assert recorded_path([],123456789) is None
    data=dict(header=dict(frame_id='map',stamp=dict(sec=0,nanosec=123456780)),poses=[{'original':'recorded-pose-1'},{'original':'recorded-pose-2'}])
    rows=[dict(topic='/planning/local_path',source_stamp_ns=123456780,data=data)]
    r=recorded_path(rows,123456789)
    assert r['data'] is data and r['image_delta_ns']==-9
    assert recorded_path(rows,999999999999) is None
    data['header']['stamp']['nanosec']+=1
    assert recorded_path(rows,123456789) is None


def test_stack_signature_is_not_an_exact_crash_timestamp():
    r=log_signature(b'Native stacktrace:\n/a/UnityPlayer.so(+0xb4cae8)')
    assert r['native_stacktraces']==1 and r['unity_player_stack_offsets']==['0xb4cae8']
    assert r['exact_crash_timestamp'] is None


def test_multipart_source_polygon_preserves_original_z(tmp_path):
    parts=[[[1.,2.,20.],[2.,2.,21.],[2.,3.,22.],[1.,2.,20.]],[[4.,5.,30.],[5.,5.,31.],[5.,6.,32.],[4.,5.,30.]]]
    points=parts[0]+parts[1];n=len(points)
    raw=struct.pack('<i4d2i2i',15,1,2,5,6,2,n,0,4)
    raw+=b''.join(struct.pack('<2d',*p[:2]) for p in points)+struct.pack('<2d',20,32)
    raw+=b''.join(struct.pack('<d',p[2]) for p in points)
    def header(length):
        h=bytearray(100);struct.pack_into('>i',h,0,9994);struct.pack_into('>i',h,24,length//2);struct.pack_into('<ii',h,28,1000,15);return h
    shp=tmp_path/'source.shp';shp.write_bytes(header(108+len(raw))+struct.pack('>ii',1,len(raw)//2)+raw)
    shp.with_suffix('.shx').write_bytes(header(108)+struct.pack('>ii',50,len(raw)//2))
    kind,result=read_surface_shapes(shp)
    assert kind==15 and result==[parts]
    damaged=bytearray(shp.read_bytes());damaged[100:104]=struct.pack('>i',2);shp.write_bytes(damaged)
    with pytest.raises(ValueError):read_surface_shapes(shp)


def test_unverified_camera_never_produces_measured_residuals():
    from edgenode_perception.lane_bev import GroundBEV
    from validate_ground_reference import evaluate
    cat,bundle,labels,registration=fixture()
    controls=export_controls(cat,bundle,labels,registration,'fixture-sha');bundle['image_frame']='test_camera'
    result=evaluate(controls,bundle,GroundBEV())
    assert result['status']=='UNKNOWN' and result['ground_error_m'] is None
    assert not result['calibration_approval_changed']


def test_control_residuals_with_existing_analytic_camera_fixture():
    import importlib.util
    from pathlib import Path
    from edgenode_perception.lane_bev import GroundBEV
    from validate_ground_reference import evaluate
    path=Path(__file__).resolve().parents[2]/'ros2_ws/src/edgenode_perception/test/test_lane_bev.py'
    spec=importlib.util.spec_from_file_location('analytic_ground_fixture',path);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    projector=GroundBEV(module.calibration(),allow_synthetic=True)
    cat,bundle,labels,registration=fixture();bundle['image_frame']='test_camera'
    controls=export_controls(cat,bundle,labels,registration,'fixture-sha')
    uv,valid=projector.ground_to_image(controls['ground_control_base_m'],[640,480],'test_camera')
    assert valid.all();uv[0,0]+=.5;controls['image_control_px']=uv.tolist()
    result=evaluate(controls,bundle,projector)
    assert np.isclose(result['max_reprojection_px'],.5)
    assert result['max_ground_error_m']>0 and result['calibration_scope']=='SYNTHETIC_TEST'
    assert result['local_path_offset_m'] is None and result['operational_valid_distance_m'] is None

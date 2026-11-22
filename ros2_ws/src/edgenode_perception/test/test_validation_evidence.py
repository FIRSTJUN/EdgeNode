import hashlib,json
import pytest
from edgenode_perception.validation_evidence import load_evidence


def evidence(tmp_path):
    calibration=tmp_path/'calibration.json';calibration.write_text('{"synthetic_only": true}')
    source=tmp_path/'measurement.txt';source.write_text('synthetic test data only')
    check=lambda key:dict(status='VERIFIED',scope='synthetic unit test only',sample_count=5,
      reference=dict(validated=True,frame='base_link' if key=='distance' else 'map',units='m' if key in ('calibration','distance') else 'm/s' if key=='velocity' else 's',
                     source='synthetic reference',point_definition='same synthetic point',common_point_verified=True,timebase_verified=True),
      metric=dict(value=.1,acceptance_limit=.5,units={'calibration':'px','distance':'m','velocity':'m/s','ttc':'s'}[key]),
      artifacts=[dict(path=source.name,sha256=hashlib.sha256(source.read_bytes()).hexdigest())])
    raw=dict(schema=1,calibration_sha256=hashlib.sha256(calibration.read_bytes()).hexdigest(),
             checks={k:check(k) for k in ('calibration','distance','velocity','ttc')})
    path=tmp_path/'evidence.json';path.write_text(json.dumps(raw));return path,calibration,source,raw


def test_missing_evidence_blocks_valid_risk():
    report=load_evidence('', '')
    assert not report['risk_ready'] and all(c['status']=='UNVERIFIED' for c in report['checks'].values())


def test_complete_synthetic_evidence_and_changed_source(tmp_path):
    path,cal,source,raw=evidence(tmp_path)
    assert load_evidence(path,cal)['risk_ready']
    source.write_text('changed')
    report=load_evidence(path,cal)
    assert not report['risk_ready'] and 'HASH_MISMATCH' in report['checks']['distance']['reason']


def test_changed_calibration_invalidates_all_previous_measurements(tmp_path):
    path,cal,_,_=evidence(tmp_path);cal.write_text('{}')
    report=load_evidence(path,cal)
    assert not report['risk_ready'] and all('HASH_MISMATCH' in c['reason'] for c in report['checks'].values())


@pytest.mark.parametrize('kind,field,value',[
 ('distance','common_point_verified',False),('distance','frame','ObjectInfo'),('velocity','timebase_verified',False),('ttc','timebase_verified',False)])
def test_reference_requirements_cannot_be_bypassed(tmp_path,kind,field,value):
    path,cal,_,raw=evidence(tmp_path);raw['checks'][kind]['reference'][field]=value;path.write_text(json.dumps(raw))
    report=load_evidence(path,cal)
    assert not report['risk_ready'] and report['checks'][kind]['status']=='UNVERIFIED'


@pytest.mark.parametrize('value,units',[(float('nan'),'m'),(True,'m'),(.1,'px'),(5.,'m')])
def test_invalid_or_exceeded_distance_metric_rejected(tmp_path,value,units):
    path,cal,_,raw=evidence(tmp_path);raw['checks']['distance']['metric'].update(value=value,units=units);path.write_text(json.dumps(raw))
    assert not load_evidence(path,cal)['kinematics_ready']

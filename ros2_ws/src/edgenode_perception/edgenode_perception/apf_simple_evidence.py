"""Artifact-backed qualification for the controlled MORAI simple policy."""
import hashlib
import json
import math
from pathlib import Path

CHECKS = ('vehicle', 'braking', 'lidar_registration', 'distance_velocity', 'visibility')


def load_simple_evidence(path):
    if not path or not Path(path).is_file():
        return {}, ['SIMPLE_EVIDENCE_MISSING']
    try:
        file = Path(path)
        if build_report_blocks(file):return {},['SIMPLE_QUALIFICATION_BUILD_BLOCKED']
        raw = json.loads(file.read_text())
        if not isinstance(raw,dict):raise ValueError('SIMPLE_EVIDENCE_OBJECT_REQUIRED')
        if raw.get('schema')!=2:raise ValueError('SIMPLE_EVIDENCE_SCHEMA_REQUIRES_MEASUREMENTS_V2')
        if raw.get('provenance') != 'REAL_REVIEWED' or raw.get('scope') != 'MORAI_KCITY_CONTROLLED_STATIC':
            raise ValueError('SIMPLE_EVIDENCE_SCOPE_UNVERIFIED')
        files=[dict(path=str(file.resolve()),sha256=hashlib.sha256(file.read_bytes()).hexdigest())]
        for key in CHECKS:
            check = raw['checks'][key]
            metric = check['metric']
            values = (metric['value'], metric['acceptance_limit'])
            count=check.get('sample_count')
            if check.get('status') != 'VERIFIED' or not check.get('reference') or not isinstance(count,int) or isinstance(count,bool) or count<=0:
                raise ValueError(key.upper()+'_REFERENCE_UNVERIFIED')
            if not all(isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v) for v in values) or not 0 <= values[0] <= values[1] or values[1] <= 0 or not metric.get('units'):
                raise ValueError(key.upper()+'_METRIC_INVALID')
            if not check.get('artifacts'):
                raise ValueError(key.upper()+'_ARTIFACT_MISSING')
            for artifact in check['artifacts']:
                if hashlib.sha256((file.parent/artifact['path']).read_bytes()).hexdigest() != artifact['sha256']:
                    raise ValueError(key.upper()+'_ARTIFACT_HASH_MISMATCH')
                files.append(dict(path=str((file.parent/artifact['path']).resolve()),sha256=artifact['sha256']))
        for key, expected in [('half_length_m',2.9),('half_width_m',1.4),('wheelbase_m',2.84)]:
            if not math.isfinite(float(raw['vehicle'][key])) or abs(float(raw['vehicle'][key])-expected) > 1e-6:
                raise ValueError('SIMPLE_VEHICLE_MODEL_MISMATCH')
        for key in ('decel_mps2','latency_s','prediction_horizon_s','uncertainty_growth_mps','velocity_error_bound_mps','valid_until_s','range_error_bound_m','localization_xy_error_bound_m','localization_yaw_error_bound_rad','size_error_bound_m','issued_at_s','measurement_start_s','measurement_end_s','valid_for_s','max_ego_speed_mps','max_ego_yaw_rate_radps'):
            value = raw[key]
            if not isinstance(value,(int,float)) or isinstance(value,bool) or not math.isfinite(value) or value <= 0:
                raise ValueError('SIMPLE_INVALID_'+key.upper())
        if raw.get('coverage_method') != 'GROUND_SUPPORT_OCCLUSION_GRID_V1':
            raise ValueError('SIMPLE_COVERAGE_MODEL_MISMATCH')
        sensor=raw['lidar_model']
        for key in ('min_range_m','max_effective_range_m','scan_duration_s','scan_period_s'):
            if not isinstance(sensor[key],(int,float)) or isinstance(sensor[key],bool) or not math.isfinite(sensor[key]) or sensor[key]<0:raise ValueError('SIMPLE_LIDAR_MODEL_INVALID')
        if sensor['max_effective_range_m']<=sensor['min_range_m'] or sensor['scan_duration_s']<=0 or sensor['scan_period_s']<=0:raise ValueError('SIMPLE_LIDAR_MODEL_INVALID')
        for key,limit in [('horizontal_fov_deg',180),('vertical_fov_deg',90)]:
            values=sensor[key]
            if len(values)!=2 or not all(isinstance(v,(int,float)) and math.isfinite(v) and abs(v)<=limit for v in values) or values[0]>=values[1]:raise ValueError('SIMPLE_LIDAR_FOV_INVALID')
        if not raw['measurement_start_s']<=raw['measurement_end_s']<=raw['issued_at_s']<=raw['valid_until_s'] or raw['valid_until_s']>raw['measurement_start_s']+raw['valid_for_s']:raise ValueError('SIMPLE_EVIDENCE_TIME_WINDOW_INVALID')
        import numpy as np
        matrix=np.asarray(raw['base_from_lidar'],float)
        if matrix.shape!=(4,4) or not np.isfinite(matrix).all() or not np.allclose(matrix[3],[0,0,0,1]) or not np.allclose(matrix[:3,:3].T@matrix[:3,:3],np.eye(3),atol=1e-6) or not np.isclose(np.linalg.det(matrix[:3,:3]),1) or not raw.get('lidar_frame'):
            raise ValueError('SIMPLE_REGISTERED_LIDAR_TRANSFORM_INVALID')
        provenance=raw.get('derivation',{})
        if provenance.get('generator')!='APF_MEASUREMENTS_V2':raise ValueError('SIMPLE_MEASUREMENT_DERIVATION_MISSING')
        source=Path(provenance['session_path'])
        if hashlib.sha256(source.read_bytes()).hexdigest()!=provenance.get('session_sha256'):raise ValueError('SIMPLE_MEASUREMENT_SESSION_CHANGED')
        from .apf_measurement_evidence import derive,certificate
        report=derive(source,now=raw['issued_at_s'])
        if report['blockers'] or certificate(report)!=raw:raise ValueError('SIMPLE_MEASUREMENT_DERIVATION_MISMATCH')
        raw['sha256'] = hashlib.sha256(file.read_bytes()).hexdigest()
        raw['_files']=files
        return raw, []
    except (OSError,ValueError,KeyError,TypeError) as exc:
        return {}, ['SIMPLE_EVIDENCE_INVALID:'+str(exc)]


def evidence_identity(path):
    if not path:return dict(path='',sha256=None,status='MISSING')
    try:return dict(path=str(Path(path).resolve()),sha256=hashlib.sha256(Path(path).read_bytes()).hexdigest(),status='PRESENT')
    except OSError:return dict(path=str(path),sha256=None,status='UNREADABLE')


def runtime_evidence_errors(evidence, now):
    if not evidence:return []
    errors=[]
    if evidence.get('_files') and build_report_blocks(Path(evidence['_files'][0]['path'])):errors.append('SIMPLE_QUALIFICATION_BUILD_BLOCKED')
    if now<evidence.get('issued_at_s',0) or now>evidence['valid_until_s']:errors.append('SIMPLE_QUALIFICATION_EXPIRED_OR_NOT_YET_VALID')
    for item in {x['path']:x for x in evidence.get('_files',[])}.values():
        try:
            if hashlib.sha256(Path(item['path']).read_bytes()).hexdigest()!=item['sha256']:errors.append('SIMPLE_EVIDENCE_ARTIFACT_CHANGED')
        except OSError:errors.append('SIMPLE_EVIDENCE_ARTIFACT_UNAVAILABLE')
    return list(dict.fromkeys(errors))


def build_report_blocks(path):
    report=Path(str(path)+'.report.json')
    if not report.exists():return False
    try:
        record=json.loads(report.read_text())
        return not isinstance(record,dict) or record.get('status')!='GENERATED'
    except (OSError,ValueError,TypeError):return True

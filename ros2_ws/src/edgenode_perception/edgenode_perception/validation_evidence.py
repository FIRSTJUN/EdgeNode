"""Evidence gates for shadow measurements. Boolean runtime flags are insufficient."""
import hashlib
import json
import math
from pathlib import Path

CHECKS = ('calibration', 'distance', 'velocity', 'ttc')


def blocked_report(reason='EVIDENCE_MISSING'):
    return dict(checks={key:dict(status='UNVERIFIED',reason=reason) for key in CHECKS},
                kinematics_ready=False,risk_ready=False)


def load_evidence(path, calibration_path):
    report=blocked_report()
    if not path:
        return report
    try:
        file=Path(path)
        raw=json.loads(file.read_text())
        if raw.get('schema')!=1 or not calibration_path:
            return blocked_report('EVIDENCE_SCHEMA_OR_CALIBRATION_MISSING')
        digest=hashlib.sha256(Path(calibration_path).read_bytes()).hexdigest()
        if raw.get('calibration_sha256')!=digest:
            return blocked_report('CALIBRATION_EVIDENCE_HASH_MISMATCH')
        for key in CHECKS:
            try:
                check=raw['checks'][key]
                if check.get('status')!='VERIFIED':
                    raise ValueError('MEASUREMENT_NOT_VERIFIED')
                reference=check['reference']
                if (reference.get('validated') is not True or not reference.get('frame')
                        or not reference.get('units') or not reference.get('point_definition')
                        or not reference.get('source') or not check.get('scope')):
                    raise ValueError('REFERENCE_NOT_VALIDATED')
                expected_units={'calibration':'px','distance':'m','velocity':'m/s','ttc':'s'}
                if key=='distance' and (reference.get('common_point_verified') is not True or reference.get('frame')!='base_link' or reference.get('units')!='m'):
                    raise ValueError('DISTANCE_REFERENCE_POINT_OR_FRAME_UNVERIFIED')
                if key in ('velocity','ttc') and reference.get('timebase_verified') is not True:
                    raise ValueError('REFERENCE_TIMEBASE_UNVERIFIED')
                metric=check['metric']
                value,limit=metric['value'],metric['acceptance_limit']
                if (not all(isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v) for v in (value,limit))
                        or value<0 or limit<=0 or value>limit or metric.get('units')!=expected_units[key]
                        or not isinstance(check['sample_count'],int) or isinstance(check['sample_count'],bool)
                        or check['sample_count']<=0):
                    raise ValueError('MEASUREMENT_OR_ACCEPTANCE_LIMIT_INVALID')
                artifacts=check['artifacts']
                if not artifacts:
                    raise ValueError('MEASUREMENT_ARTIFACT_MISSING')
                for artifact in artifacts:
                    source=(file.parent/artifact['path']).resolve()
                    if hashlib.sha256(source.read_bytes()).hexdigest()!=artifact['sha256']:
                        raise ValueError('MEASUREMENT_ARTIFACT_HASH_MISMATCH')
                report['checks'][key]=dict(status='VERIFIED',reason='RECORDED_REFERENCE_AND_METRIC',
                                          scope=check['scope'],sample_count=check['sample_count'],metric=metric,
                                          reference=reference)
            except Exception as exc:
                report['checks'][key]=dict(status='UNVERIFIED',reason=str(exc))
        report['kinematics_ready']=all(report['checks'][k]['status']=='VERIFIED' for k in CHECKS[:3])
        report['risk_ready']=all(report['checks'][k]['status']=='VERIFIED' for k in CHECKS)
        report['manifest_path']=str(file)
        report['calibration_sha256']=digest
    except Exception as exc:
        return blocked_report('EVIDENCE_LOAD_FAILED: '+str(exc))
    return report

"""Generate qualification only from paired references, settings and brake samples.

The input is an independently reviewed measurement export, not runtime detections
labelled as truth. Missing categories produce a blocked report, never a certificate.
"""
import argparse
import hashlib
import json
import math
import time
from pathlib import Path
import numpy as np
from .apf_simple_evidence import load_simple_evidence


def derive(session_path, now=None):
    source=Path(session_path);now=time.time() if now is None else now
    blocked=[];checks={};raw={};artifacts=[];bounds={};stamps=[]
    try:
        session=json.loads(source.read_text())
        if not isinstance(session,dict):raise ValueError('MEASUREMENT_SESSION_OBJECT_REQUIRED')
        if session.get('provenance')!='REAL_RECORDED' or not session.get('reviewer') or not session.get('reference_source'):
            blocked.append('INDEPENDENT_REFERENCE_REVIEW_MISSING')
        inputs={}
        for key in ('settings','registration','distance_velocity','visibility','braking'):
            try:
                path=(source.parent/session['inputs'][key]).resolve();data=json.loads(path.read_text())
                if not isinstance(data,dict):raise ValueError('MEASUREMENT_OBJECT_REQUIRED')
                if data.get('provenance')!='REAL_RECORDED' or not data.get('reference_source'):
                    raise ValueError('REFERENCE_SOURCE_MISSING')
                inputs[key]=data
                artifacts.append(dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
            except (OSError,KeyError,ValueError,TypeError) as exc:blocked.append(key.upper()+': '+str(exc))
        artifacts.append(dict(path=str(source.resolve()),sha256=hashlib.sha256(source.read_bytes()).hexdigest()))
        for name in ('occupancy_tracking.py','pedestrian_logic.py','lane_occupancy.py','lidar_visibility.py','lane_occupancy_node.py','apf_simple_policy.py','apf_simple_evidence.py','apf_measurement_evidence.py'):
            implementation=Path(__file__).resolve().parent/name
            artifacts.append(dict(path=str(implementation),sha256=hashlib.sha256(implementation.read_bytes()).hexdigest()))
        def check(key,value,limit,units,count):
            if not math.isfinite(value) or not math.isfinite(limit) or not 0<=value<=limit or limit<=0 or count<10:
                raise ValueError(key.upper()+'_MEASUREMENTS_OUTSIDE_ACCEPTANCE_OR_TOO_FEW')
            checks[key]=dict(status='VERIFIED',reference=session['reference_source'],sample_count=count,
                metric=dict(value=float(value),acceptance_limit=float(limit),units=units),artifacts=artifacts)
        if 'settings' in inputs:
            try:
                settings=inputs['settings'];vehicle=settings['vehicle'];sensor=settings['lidar_model']
                if vehicle['length_m']>5.8 or vehicle['width_m']>2.8 or min(vehicle['length_m'],vehicle['width_m'])<=0 or abs(vehicle['wheelbase_m']-2.84)>1e-6:
                    raise ValueError('ACTIVE_VEHICLE_OUTSIDE_CONTROL_SAFETY_MODEL')
                extents=[vehicle[k] for k in ('front_extent_m','rear_extent_m','left_extent_m','right_extent_m')]
                if not all(math.isfinite(v) and v>0 for v in extents) or extents[0]>2.9 or extents[1]>2.9 or max(extents[2:])>1.4 or abs(sum(extents[:2])-vehicle['length_m'])>.02 or abs(sum(extents[2:])-vehicle['width_m'])>.02:
                    raise ValueError('VEHICLE_BASE_LINK_FOOTPRINT_OUTSIDE_SAFETY_ENVELOPE')
                if not math.isfinite(vehicle['top_extent_m']) or not math.isfinite(vehicle['bottom_extent_m']) or vehicle['top_extent_m']<=vehicle['bottom_extent_m'] or abs(vehicle['top_extent_m']-vehicle['bottom_extent_m']-vehicle['height_m'])>.02:
                    raise ValueError('VEHICLE_HEIGHT_MODEL_UNVERIFIED')
                if not vehicle.get('vehicle_id') or not settings.get('active_configuration_source'):
                    raise ValueError('ACTIVE_VEHICLE_CONFIGURATION_SOURCE_MISSING')
                originals=settings.get('configuration_artifacts',[])
                if not originals:raise ValueError('ORIGINAL_MORAI_CONFIGURATION_ARTIFACT_MISSING')
                for item in originals:
                    original=(source.parent/item['path']).resolve()
                    if hashlib.sha256(original.read_bytes()).hexdigest()!=item['sha256']:raise ValueError('ORIGINAL_CONFIGURATION_HASH_MISMATCH')
                    artifacts.append(dict(path=str(original),sha256=item['sha256']))
                raw.update(vehicle=dict(half_length_m=2.9,half_width_m=1.4,wheelbase_m=2.84),
                    actual_vehicle=vehicle,
                    lidar_frame=settings['lidar_frame'],base_from_lidar=settings['base_from_lidar'],lidar_model=sensor,
                    prediction_horizon_s=session['acceptance']['controlled_prediction_horizon_s'],
                    valid_for_s=session['acceptance']['valid_for_s'])
                # Reference dimension measurements must independently support settings.
                measures=settings['vehicle_dimension_samples'];errors=[]
                for row in measures:
                    if not np.allclose(row['reference_m'],[vehicle['length_m'],vehicle['width_m'],vehicle['wheelbase_m']],atol=1e-6):raise ValueError('VEHICLE_DIMENSION_REFERENCE_MISMATCH')
                    errors.append(float(np.linalg.norm(np.asarray(row['observed_m'])-np.asarray(row['reference_m']))));stamps.append(row['stamp_s'])
                extent_samples=settings.get('base_link_extent_samples',[])
                if len(extent_samples)<10:raise ValueError('VEHICLE_BASE_LINK_EXTENT_REFERENCES_MISSING')
                for row in extent_samples:
                    if not np.allclose(row['reference_m'],extents,atol=1e-6):raise ValueError('VEHICLE_EXTENT_REFERENCE_MISMATCH')
                    errors.append(float(np.linalg.norm(np.asarray(row['observed_m'])-np.asarray(row['reference_m']))));stamps.append(row['stamp_s'])
                check('vehicle',max(errors),session['acceptance']['vehicle_dimension_error_m'],'m',len(errors))
            except (OSError,ValueError,KeyError,TypeError) as exc:blocked.append('VEHICLE_SETTINGS: '+str(exc))
        if 'registration' in inputs:
            try:
                rows=inputs['registration']['samples'];errors=[];xy=[];yaw=[];trials={}
                for row in rows:
                    errors.append(float(np.linalg.norm(np.asarray(row['observed_base_xyz_m'])-np.asarray(row['reference_base_xyz_m']))))
                    xy.append(float(np.linalg.norm(np.asarray(row['ego_observed_xy_m'])-np.asarray(row['ego_reference_xy_m']))))
                    d=row['ego_observed_yaw_rad']-row['ego_reference_yaw_rad'];yaw.append(abs(math.atan2(math.sin(d),math.cos(d))));stamps.append(row['stamp_s'])
                    trials.setdefault(row['trial_id'],[]).append(row)
                modes=set();speeds=[];rates=[]
                for trial in trials.values():
                    times=np.asarray([r['stamp_s'] for r in trial]);position=np.asarray([r['ego_reference_xy_m'] for r in trial]);headings=np.asarray([r['ego_reference_yaw_rad'] for r in trial])
                    if len(times)<2 or np.any(np.diff(times)<=0):raise ValueError('EGO_REFERENCE_TIMEBASE_INVALID')
                    v=np.linalg.norm(np.diff(position,axis=0),axis=1)/np.diff(times);w=np.abs(np.arctan2(np.sin(np.diff(headings)),np.cos(np.diff(headings))))/np.diff(times)
                    for a,b in zip(v,w):
                        if a<.01 and b<.01:modes.add('stationary')
                        if a>=.1 and b<.01:modes.add('translation')
                        if a>=.1 and b>=.02:modes.add('turning')
                    speeds.extend(v.tolist());rates.extend(w.tolist())
                if modes!={'stationary','translation','turning'}:raise ValueError('EGO_MOTION_REFERENCE_CASES_MISSING')
                raw.update(max_ego_speed_mps=max(speeds),max_ego_yaw_rate_radps=max(rates))
                check('lidar_registration',max(errors),session['acceptance']['registration_error_m'],'m',len(rows))
                bounds.update(range_error_bound_m=max(max(errors)*2,1e-6),localization_xy_error_bound_m=max(max(xy)*2,1e-6),localization_yaw_error_bound_rad=max(max(yaw)*2,1e-6))
            except (ValueError,KeyError,TypeError) as exc:blocked.append('REGISTRATION: '+str(exc))
        if 'distance_velocity' in inputs:
            try:
                rows=inputs['distance_velocity']['samples'];position=[];velocity=[];size=[];false_static=0;classes=set();visibility_cases=set()
                for row in rows:
                    position.append(float(np.linalg.norm(np.asarray(row['observed_map_xy_m'])-np.asarray(row['reference_map_xy_m']))))
                    velocity.append(float(np.linalg.norm(np.asarray(row['observed_velocity_mps'])-np.asarray(row['reference_velocity_mps']))))
                    size.append(float(np.linalg.norm(np.asarray(row['observed_size_m'])-np.asarray(row['reference_size_m']))))
                    truth_speed=float(np.linalg.norm(row['reference_velocity_mps']));label='moving' if truth_speed>.05 else 'static';classes.add(label)
                    false_static+=int(label=='moving' and row['classified_static']);stamps.append(row['stamp_s'])
                    visibility_cases.add(row['visibility_case'])
                if classes!={'static','moving'} or false_static:raise ValueError('STATIC_MOVING_REFERENCE_COVERAGE_OR_FALSE_STATIC')
                if not {'fully_visible','partially_occluded'}<=visibility_cases:raise ValueError('OBSERVED_SIZE_OCCLUSION_REFERENCE_MISSING')
                scaled=max(max(position)/session['acceptance']['position_error_m'],max(velocity)/session['acceptance']['velocity_error_mps'],max(size)/session['acceptance']['size_error_m'])
                check('distance_velocity',scaled,1.,'normalized_error',len(rows))
                bounds.update(velocity_error_bound_mps=max(max(velocity)*2,1e-6),size_error_bound_m=max(max(size)*2,1e-6),
                    uncertainty_growth_mps=max(max(velocity)*2,1e-6))
                trials=inputs['distance_velocity'].get('prediction_trials',[])
                if len(trials)<3:raise ValueError('STATIC_PREDICTION_REFERENCE_TRIALS_MISSING')
                horizons=[];growth=[]
                for trial in trials:
                    samples=trial['samples'];times=np.asarray([r['stamp_s'] for r in samples]);reference=np.asarray([r['reference_map_xy_m'] for r in samples]);observed=np.asarray([r['observed_map_xy_m'] for r in samples])
                    if len(times)<10 or not np.isfinite(np.r_[times,reference.ravel(),observed.ravel()]).all() or np.any(np.diff(times)<=0):raise ValueError('STATIC_PREDICTION_SAMPLES_INVALID')
                    if np.any(np.linalg.norm(np.diff(reference,axis=0),axis=1)/np.diff(times)>.05):raise ValueError('MOVING_REFERENCE_CANNOT_QUALIFY_STATIC_PREDICTION')
                    error=np.linalg.norm(observed-reference,axis=1);horizons.append(float(times[-1]-times[0]));growth.append(float(max(np.maximum(0,error[1:]-error[0])/(times[1:]-times[0]))));stamps+=times.tolist()
                raw['prediction_horizon_s']=min(raw.get('prediction_horizon_s',0),min(horizons))
                bounds['uncertainty_growth_mps']=max(bounds['uncertainty_growth_mps'],2*max(growth))
            except (ValueError,KeyError,TypeError,ZeroDivisionError) as exc:blocked.append('DISTANCE_VELOCITY: '+str(exc))
        if 'visibility' in inputs:
            try:
                rows=inputs['visibility']['samples'];classes={r['case'] for r in rows}
                if not {'visible','occluded','outside_fov','beyond_range'}<=classes:raise ValueError('VISIBILITY_CASES_MISSING')
                false_clear=sum(bool(r['algorithm_observed']) and not bool(r['reference_observed']) for r in rows)
                for row in rows:stamps.append(row['stamp_s'])
                check('visibility',false_clear,.5,'false_clear_count',len(rows))
                supported=[r['sensor_range_m'] for r in rows if r['reference_observed'] and r['algorithm_observed']]
                if not supported:raise ValueError('NO_REFERENCE_OBSERVED_RANGE')
                raw['lidar_model']=dict(raw['lidar_model'],max_effective_range_m=min(raw['lidar_model']['max_effective_range_m'],max(supported)))
            except (ValueError,KeyError,TypeError) as exc:blocked.append('VISIBILITY: '+str(exc))
        if 'braking' in inputs:
            try:
                runs=inputs['braking']['trials'];decel=[];latencies=[];distances=[];onset_speeds=[];count=0
                if len(runs)<3:raise ValueError('THREE_BRAKING_TRIALS_REQUIRED')
                for run in runs:
                    rows=run['samples'];t=np.asarray([r['stamp_s'] for r in rows]);v=np.asarray([r['speed_mps'] for r in rows]);brake=np.asarray([r['brake'] for r in rows]);stamps+=t.tolist()
                    if len(t)<10 or not np.isfinite(np.r_[t,v,brake]).all() or np.any(np.diff(t)<=0) or np.any(v<0):raise ValueError('BRAKING_SAMPLES_INVALID')
                    onset=np.where(brake>=.8)[0]
                    if not len(onset):raise ValueError('EXISTING_BRAKE_POINT_EIGHT_NOT_MEASURED')
                    i=int(onset[0])
                    if not .5<=v[i]<=3/3.6 or v[-1]>.05 or np.any(brake[i:]<.8):raise ValueError('LOW_SPEED_FULL_STOP_NOT_MEASURED')
                    onset_speeds.append(float(v[i]))
                    drop=np.where(v[i:]+.02<v[i])[0]
                    if not len(drop):raise ValueError('BRAKING_RESPONSE_MISSING')
                    latencies.append(float(t[i+drop[0]]-t[i]+max(np.diff(t))))
                    a=-np.diff(v)/np.diff(t);mask=(np.arange(len(a))>=i)&(v[:-1]>.2)&(v[1:]>.1)
                    if not np.any(mask) or min(a[mask])<=0:raise ValueError('POSITIVE_CONSERVATIVE_DECEL_NOT_MEASURED')
                    decel.append(float(min(a[mask])*.8));distances.append(float(np.sum((v[i:-1]+v[i+1:])*.5*np.diff(t[i:]))));count+=len(rows)
                check('braking',max(distances),session['acceptance']['max_stop_distance_m'],'m',count)
                raw.update(decel_mps2=min(decel),latency_s=max(latencies))
                raw['max_ego_speed_mps']=min(raw.get('max_ego_speed_mps',0),min(onset_speeds))
            except (ValueError,KeyError,TypeError) as exc:blocked.append('BRAKING: '+str(exc))
        if len(checks)!=5:blocked.append('MEASUREMENT_CATEGORIES_INCOMPLETE')
        raw.update(bounds)
        if stamps:
            values=np.asarray(stamps,float)
            if not np.isfinite(values).all() or min(values)<=0 or max(values)>now:blocked.append('MEASUREMENT_TIMEBASE_INVALID')
            raw.update(measurement_start_s=float(min(values)),measurement_end_s=float(max(values)),issued_at_s=now,
                valid_until_s=float(min(values))+raw.get('valid_for_s',0))
            if raw['valid_until_s']<=now:blocked.append('MEASUREMENTS_EXPIRED')
        else:blocked.append('MEASUREMENT_TIMESTAMPS_MISSING')
    except (OSError,ValueError,KeyError,TypeError) as exc:blocked.append(str(exc))
    if source.is_file():
        raw['derivation']=dict(session_path=str(source.resolve()),session_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),generator='APF_MEASUREMENTS_V2')
    return dict(status='BLOCKED' if blocked else 'COMPUTED',blockers=blocked,checks=checks,computed=raw,source_artifacts=artifacts)


def certificate(report):
    return dict(report['computed'],schema=2,provenance='REAL_REVIEWED',scope='MORAI_KCITY_CONTROLLED_STATIC',coverage_method='GROUND_SUPPORT_OCCLUSION_GRID_V1',checks=report['checks'])


def build(session_path, output_path, now=None):
    output=Path(output_path);report=derive(session_path,now)
    raw=report['computed'];checks=report['checks'];blocked=report['blockers']
    if any(output.resolve()==Path(a['path']).resolve() for a in report['source_artifacts']):
        report.update(status='BLOCKED',blockers=report['blockers']+['OUTPUT_MUST_NOT_REPLACE_MEASUREMENT_SOURCE']);blocked=report['blockers']
    output.parent.mkdir(parents=True,exist_ok=True)
    report_path=Path(str(output)+'.report.json')
    if not blocked:
        candidate=certificate(report)
        # Validate exact output without replacing a prior approved manifest on failure.
        pending=Path(str(output)+'.pending');pending.write_text(json.dumps(candidate,indent=2,allow_nan=False)+'\n')
        _,errors=load_simple_evidence(str(pending))
        if errors:report.update(status='BLOCKED',blockers=errors);pending.unlink()
        else:pending.replace(output);report['status']='GENERATED'
    report_path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--session',required=True);parser.add_argument('--output',default='/workspace/local_data/apf_simple/reviewed_evidence.json')
    args=parser.parse_args();report=build(args.session,args.output)
    print(json.dumps(dict(status=report['status'],blockers=report['blockers']),ensure_ascii=False))
    return 0 if report['status']=='GENERATED' else 2


if __name__=='__main__':raise SystemExit(main())

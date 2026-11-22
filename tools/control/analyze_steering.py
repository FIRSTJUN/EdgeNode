#!/usr/bin/env python3
"""Offline steering/speed evidence report. No ROS, subprocess, or control writes."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics


def number(value):
    try:
        value = float(value)
        return value if math.isfinite(value) else None
    except (ValueError, TypeError, OverflowError):
        return None


def stats(values):
    values = [v for v in values if v is not None]
    return dict(count=len(values), minimum=min(values) if values else None,
                maximum=max(values) if values else None,
                mean=statistics.mean(values) if values else None)


def steering_metrics(samples, deadband=.01, max_gap=.6):
    """Use native receive times; gaps cannot masquerade as rapid oscillation."""
    valid = [(t,v) for t,v in samples if number(t) is not None and number(v) is not None]
    flips, changes, previous, direction = 0, [], None, None
    for t,v in valid:
        if previous is not None:
            dt = t-previous[0]
            if 0 < dt < max_gap:
                changes.append(abs(v-previous[1])/dt)
            else:
                direction = None
        if abs(v) > deadband:
            sign = 1 if v > 0 else -1
            flips += int(direction is not None and sign != direction)
            direction = sign
        previous = (t,v)
    values = [v for _,v in valid]
    return dict(samples=len(valid), peak_to_peak=max(values)-min(values) if values else None,
                rms=math.sqrt(statistics.mean(v*v for v in values)) if values else None,
                direction_changes=flips, max_rate_per_s=max(changes) if changes else None,
                deadband_normalized=deadband)


def active(row):
    return row.get('drive_status') == 'ACTIVE' and (number(row.get('target_speed_kmh')) or 0) > .05


def corner_reduction(row):
    caps = [number(row.get('corner_' + k)) for k in ('cruise_speed_kmh','max_drive_speed_kmh')]
    limits = [number(row.get('corner_' + k)) for k in ('global_target_speed_kmh','local_target_speed_kmh')]
    # A low cruise cap or startup slew is not evidence of corner braking.
    return all(v is not None for v in caps+limits) and min(limits) < min(caps)-.1


def speed_phase(profile):
    """Diagnostic categories only; never used for vehicle control."""
    if not isinstance(profile, dict) or profile.get('status') != 'VALID':
        return 'unknown'
    caps = [number(profile.get(k)) for k in ('cruise_speed_kmh','max_drive_speed_kmh')]
    limits = [number(profile.get(k)) for k in ('global_target_speed_kmh','local_target_speed_kmh')]
    if any(v is None for v in caps+limits):
        return 'unknown'
    if min(limits) >= min(caps)-.1:
        return 'not_curvature_limited'
    distance = number(profile.get('limiting_path_distance_m'))
    if distance is None: return 'unknown'
    return 'corner_approach' if distance > 5. else 'corner'


def row_phase(row):
    age = number(row.get('corner_profile_age_s'))
    if age is None or not 0 <= age < .6: return 'unknown'
    return speed_phase({k[7:]:v for k,v in row.items() if k.startswith('corner_')})


def summarize(directory):
    directory = Path(directory)
    rows = list(csv.DictReader((directory/'aligned.csv').open()))
    metadata_path = directory/'metadata.json'
    metadata = json.loads(metadata_path.read_text()) if metadata_path.exists() else {}
    command_limit = number(metadata.get('parameters_before',{}).get('/control_node',{}).get('max_front_steer_normalized'))
    if command_limit is not None and not 0 < command_limit <= 1:
        command_limit = None
    driving = [r for r in rows if active(r)]
    native, latest, native_by_phase = [], {}, {}
    latest_profile = None
    messages = directory/'messages.jsonl'
    if messages.exists():
        for line in messages.open():
            event = json.loads(line)
            t,topic,msg = event.get('t_s'),event.get('topic'),event.get('message',{})
            if number(t) is None: continue
            latest[topic] = (t,msg)
            if topic == '/planning/corner_speed_profile':
                try:
                    parsed = json.loads(msg.get('data','{}'))
                    latest_profile = (t,parsed)
                except (TypeError, ValueError):
                    latest_profile = None
            if topic != '/ctrl_cmd': continue
            target = latest.get('/planning/target_speed')
            gate = latest.get('/planning/drive_status')
            if (target and gate and 0 <= t-target[0] < .6 and 0 <= t-gate[0] < .6
                    and (number(target[1].get('data')) or 0) > .05 and gate[1].get('data') == 'ACTIVE'):
                sample = (t,number(msg.get('front_steer')))
                native.append(sample)
                phase = speed_phase(latest_profile[1]) if latest_profile and 0 <= t-latest_profile[0] < .6 else 'unknown'
                native_by_phase.setdefault(phase,[]).append(sample)
    source = 'native_ctrl_cmd' if native else 'aligned_10hz_fallback'
    if not native: native = [(number(r['t_s']),number(r.get('front_steer'))) for r in driving]
    def values(key, selected=driving): return [number(r.get(key)) for r in selected]
    fresh = [r for r in driving if all(number(r.get(k)) is not None and 0 <= float(r[k]) < .6
             for k in ('cmd_age_s','ego_age_s','gps_speed_age_s','imu_age_s'))]
    wheel_ratios, turn_agreements = [], []
    for r in fresh:
        cmd, wheel, yaw, speed = (number(r.get(k)) for k in (
            'front_steer','ego_front_steer_angle_deg','imu_gyro_z_deg_s','gps_speed_kmh'))
        if cmd is not None and wheel is not None and abs(cmd) > .02:
            wheel_ratios.append(wheel/cmd)
        if cmd is not None and yaw is not None and speed is not None and speed > .1 and abs(cmd) > .02 and abs(yaw) > .02:
            turn_agreements.append(int(cmd*yaw < 0))  # existing RIGHT-positive wire
    profiles = [r for r in driving if number(r.get('corner_target_speed_kmh')) is not None
                    and number(r.get('corner_profile_age_s')) is not None
                    and 0 <= float(r['corner_profile_age_s']) < .6]
    cap_rows = [r for r in driving if number(r.get('configured_speed_cap_kmh')) is not None]
    first_braking = next((dict(t_s=number(r.get('t_s')),x_m=number(r.get('x_m')),y_m=number(r.get('y_m')),
                            progress_arc_m=number(r.get('corner_progress_arc_m')),
                            limiting_distance_m=number(r.get('corner_limiting_path_distance_m')))
        for r in profiles if corner_reduction(r)),None)
    phase_reports = {}
    for phase in sorted({row_phase(r) for r in driving} | set(native_by_phase)):
        selected = [r for r in driving if row_phase(r) == phase]
        samples = native_by_phase.get(phase,[])
        phase_reports[phase] = dict(
            interval_s=[number(selected[0]['t_s']),number(selected[-1]['t_s'])] if selected else None,
            note='Intervals may contain gaps; these are diagnostic categories, not turn-direction ground truth.',
            steering=steering_metrics(samples),
            target_kmh=stats(values('target_speed_kmh',selected)),
            recommended_kmh=stats(values('recommended_speed_kmh',selected)),
            gps_kmh=stats(values('gps_speed_kmh',selected)),
            path_error_m=stats(values('path_distance_m',selected)),
            command_limit_normalized=command_limit,
            saturated_command_fraction=(sum(abs(v) >= command_limit-.01 for _,v in samples if v is not None)
                                        /len(samples) if samples and command_limit is not None else None))
    result = dict(phases=phase_reports,directory=str(directory.resolve()),aligned_rows=len(rows),active_rows=len(driving),
        active_interval_s=[number(driving[0]['t_s']),number(driving[-1]['t_s'])] if driving else None,
        steering_source=source, steering=steering_metrics(native),
        target_kmh=stats(values('target_speed_kmh')),gps_kmh=stats(values('gps_speed_kmh')),
        path_error_m=stats(values('path_distance_m')),lookahead_m=stats(values('lookahead_m')),
        accel=stats(values('accel')),brake=stats(values('brake')),
        fresh_wheel_deg_per_command=stats(wheel_ratios),
        right_positive_command_yaw_agreement=statistics.mean(turn_agreements) if turn_agreements else None,
        turn_comparison_samples=len(turn_agreements),corner_profile_rows=len(profiles),
        first_observed_corner_reduction=first_braking,
        limits=['Receive-time association is not an actuator delay measurement.',
                'Direction agreement is observational, not proof of causality.',
                'Separate curve entry, sustained cornering and exit correction before calling sign changes oscillation.'])
    result['low_speed_evidence'] = ('planning_cap_at_or_below_1kmh' if cap_rows and
        all(float(r['configured_speed_cap_kmh']) <= 1.001 for r in cap_rows) else
        'not_determined_from_cap')
    return result,rows


def save_plot(rows,path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes = plt.subplots(4,1,sharex=True,figsize=(12,10))
    t = [number(r.get('t_s')) for r in rows]
    groups = [('km/h',['target_speed_kmh','recommended_speed_kmh','gps_speed_kmh']),
              ('normalized',['front_steer','pp_steering_normalized','accel','brake']),
              ('deg / deg/s',['ego_front_steer_angle_deg','imu_gyro_z_deg_s']),
              ('m',['path_distance_m','lookahead_m','target_left_m','corner_limiting_path_distance_m'])]
    for axis,(unit,keys) in zip(axes,groups):
        for key in keys:
            if any(number(r.get(key)) is not None for r in rows):
                axis.plot(t,[number(r.get(key)) for r in rows],label=key)
        axis.set_ylabel(unit);axis.grid(alpha=.3)
        if axis.lines: axis.legend(fontsize=7)
    axes[-1].set_xlabel('receive time (s)')
    fig.tight_layout();fig.savefig(path);plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--compare',type=Path,help='A separate before-test session; no causal claim')
    parser.add_argument('--output',type=Path,required=True,help='New output directory; existing files are never overwritten')
    args = parser.parse_args()
    result,rows = summarize(args.directory)
    if args.compare: result['before_comparison'],_ = summarize(args.compare)
    args.output.mkdir(parents=True,exist_ok=False)
    (args.output/'steering_summary.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    save_plot(rows,args.output/'steering_speed.png')
    (args.output/'report.md').write_text(
        '# 조향·속도 기록 분석\n\n'
        +f"주행 구간 행: {result['active_rows']}, 조향 방향 전환: {result['steering']['direction_changes']}회\n\n"
        +f"목표 속도: {result['target_kmh']}, GPS 속도: {result['gps_kmh']}\n\n"
        +f"조향 통계: {result['steering']}\n\n"
        +f"속도 상한 근거: {result['low_speed_evidence']}\n\n"
        +'구간별 결과는 steering_summary.json의 phases에 저장한다. 커브 전후 보정과 직선 진동을 구분해야 한다.\n\n'
        +'원본 30Hz 명령으로 진동을 분석하며, 명령과 센서 수신 시각의 일치는 실제 응답 지연 측정이 아니다. '
        +'현재 증상과 같은 조건의 전후 로그가 없으면 개선 효과를 확정할 수 없다.\n')
    print(json.dumps(result,indent=2))


if __name__ == '__main__': main()

#!/usr/bin/env python3
"""Offline postmortem only: read immutable session logs; write a separate analysis directory."""
import argparse
from collections import defaultdict
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import statistics

from drive_diagnostics import aligned_row, apply_parameter_event, finite


def speed_of(event):
    velocity = event['message'].get('velocity', {})
    values = [velocity.get(k) for k in ('x', 'y', 'z')]
    return math.hypot(*values)*3.6 if all(finite(v) for v in values) else None


def stamp_ns(event):
    stamp = event['message'].get('header', {}).get('stamp', {})
    return stamp.get('sec', 0)*1_000_000_000 + stamp.get('nanosec', 0)


def last_before(events, t):
    return next((e for e in reversed(events) if e['t_s'] <= t), None)


def packet_stats(events, at):
    e = last_before(events, at)
    if e is None:
        return {'missing': True}
    gaps = [b['t_s']-a['t_s'] for a, b in zip(events, events[1:])]
    stamp = stamp_ns(e)
    delay = (e['receive_ros_ns']-stamp)/1e9 if stamp else None
    return {'packet_t_s': e['t_s'], 'age_at_abort_s': at-e['t_s'], 'source_stamp_ns': stamp or None,
        'source_to_receive_s': delay, 'source_age_at_abort_s': delay+at-e['t_s'] if delay is not None else None,
        'count': len(events), 'median_receive_gap_s': statistics.median(gaps) if gaps else None,
        'max_receive_gap_s': max(gaps) if gaps else None}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session')
    parser.add_argument('--output', default=None)
    args = parser.parse_args()
    session = Path(args.session).resolve()
    output = Path(args.output).resolve() if args.output else session/'speed_abort_analysis'
    if output == session or session not in output.parents:
        parser.error('Output must be a new subdirectory of the source session')
    originals = [p for p in session.iterdir() if p.is_file()]
    hashes = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in originals}
    output.mkdir(exist_ok=False)
    meta = json.loads((session/'metadata.json').read_text())
    original_summary = json.loads((session/'summary.json').read_text())
    events = [json.loads(line) for line in (session/'messages.jsonl').open()]
    by = defaultdict(list)
    for event in events:
        by[event['topic']].append(event)
    phases = meta['run_test']['events']
    abort = next(e for e in phases if e['phase'] == 'STOPPING' and e.get('reason', '').startswith('safety_abort:'))
    abort_t = abort['t_s']
    enable_t = next(e['t_s'] for e in phases if e['phase'] == 'ENABLING')
    drive_t = next(e['t_s'] for e in phases if e['phase'] == 'DRIVING')
    ego_at = last_before(by['/ego_vehicle_status'], abort_t)
    gps_at = last_before(by['/localization/gps_speed'], abort_t)
    ego_peak = max((e for e in by['/ego_vehicle_status'] if finite(speed_of(e))), key=speed_of)
    target_cap = meta['run_test']['requested_max_speed_kmh']
    cap = meta['run_test'].get('measured_speed_abort_limit_kmh', target_cap)
    first_excess = next(e for e in by['/ego_vehicle_status'] if enable_t <= e['t_s'] and speed_of(e)>cap)
    target_zero = next(e for e in by['/planning/target_speed'] if e['t_s']>=abort_t and e['message']['data']==0)
    brake = next(e for e in by['/ctrl_cmd'] if e['t_s']>=abort_t and e['message']['accel']==0
                 and e['message']['brake']>=.6 and e['message']['front_steer']==0)
    ego_stop = next(e for e in by['/ego_vehicle_status'] if e['t_s']>=abort_t and speed_of(e)<=.1)
    gps_stop = next(e for e in by['/localization/gps_speed'] if e['t_s']>=abort_t and 0<=e['message']['data']*3.6<=.1)
    geometry = {p['path_id']:p for p in map(json.loads, (session/'paths.jsonl').open())}
    parameters = json.loads(json.dumps(meta['parameters_before']))
    latest, rows = {}, []
    # Join on every received Ego packet (~50 Hz), rather than decimating to CSV ticks.
    for event in events:
        message = dict(event['message'])
        if event['topic']=='/parameter_events':
            apply_parameter_event(parameters, message)
        if 'path_id' in message:
            message['points'] = geometry[message['path_id']]['points']
        latest[event['topic']] = (event['t_s'], message)
        if event['topic']=='/ego_vehicle_status':
            rows.append(aligned_row(latest, event['t_s'], parameters, rows[-1] if rows else None))
    keys = sorted({k for row in rows for k in row})
    with (output/'command_response_50hz.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=keys); writer.writeheader(); writer.writerows(rows)
    active_rows = [r for r in rows if drive_t <= r['t_s']<=abort_t and finite(r.get('path_distance_m'))]
    moving_rows = [r for r in active_rows if r.get('ego_speed_kmh', 0)>.2
                   and finite(r.get('imu_gyro_z_deg_s')) and abs(r['imu_gyro_z_deg_s'])>.05
                   and finite(r.get('pp_steering_normalized'))]
    matched_rotation = sum(r['pp_steering_normalized']*r['imu_gyro_z_deg_s']>0 for r in moving_rows)
    pair = None
    from pyproj import Transformer
    transformer = Transformer.from_crs(4326,32652,always_xy=True)
    for a, b in zip(by['/gps'], by['/gps'][1:]):
        if abs(b['t_s']-gps_at['t_s'])<.03:
            ax, ay = transformer.transform(a['message']['longitude'],a['message']['latitude'])
            bx, by_ = transformer.transform(b['message']['longitude'],b['message']['latitude'])
            dt = (stamp_ns(b)-stamp_ns(a))/1e9
            ego_window = [speed_of(e) for e in by['/ego_vehicle_status'] if stamp_ns(a)<=stamp_ns(e)<=stamp_ns(b)]
            pair = {'gps_header_interval_s':dt,'recomputed_gps_speed_kmh':math.hypot(bx-ax,by_-ay)/dt*3.6,
                'ego_samples_in_same_source_interval':len(ego_window),
                'ego_sample_mean_in_interval_kmh':statistics.mean(ego_window),
                'pairing_note':'Float32 has no stamp: associated by unique nearby raw GPS interval and recomputed speed agreement, not a shared ID.'}
    ego_age = packet_stats(by['/ego_vehicle_status'],abort_t)
    facts = {'recording_duration_s':meta['duration_s'], 'abort_t_s':abort_t,
        'abort_utc':datetime.fromtimestamp((ego_at['receive_wall_ns']/1e9+abort_t-ego_at['t_s']),timezone.utc).isoformat(),
        'abort_reason_original':abort['reason'], 'cause_classification':'fresh_ego_speed_exceeded_strict_measured_threshold',
        'enable_to_abort_s':abort_t-enable_t,'driving_phase_to_abort_s':abort_t-drive_t,
        'ego_at_abort_kmh':speed_of(ego_at),'gps_at_abort_kmh':gps_at['message']['data']*3.6,
        'ego_minus_gps_at_abort_kmh':speed_of(ego_at)-gps_at['message']['data']*3.6,
        'target_speed_cap_kmh':target_cap, 'measured_speed_abort_limit_kmh':cap, 'ego_first_excess_t_s':first_excess['t_s'],
        'first_excess_to_abort_s':abort_t-first_excess['t_s'],
        'raw_ego_peak_kmh':speed_of(ego_peak),'raw_ego_peak_t_s':ego_peak['t_s'],
        'original_csv_ego_peak_kmh':original_summary['max_ego_speed_kmh'],
        'gps_window_comparison':pair,
        'timing':{t:packet_stats(by[t],abort_t) for t in ('/ego_vehicle_status','/localization/gps_speed','/gps','/Imu','/localization/odometry')},
        'target_zero_t_s':target_zero['t_s'],'abort_to_target_zero_s':target_zero['t_s']-abort_t,
        'control_stop_t_s':brake['t_s'],'abort_to_control_stop_s':brake['t_s']-abort_t,
        'control_stop_command':brake['message'],
        'ego_below_point_one_t_s':ego_stop['t_s'],'gps_below_point_one_t_s':gps_stop['t_s'],
        'stop_confirmation_events':[e for e in phases if e['phase']=='STOPPED'],
        'active_path_error_first_m':active_rows[0]['path_distance_m'],
        'active_path_error_last_m':active_rows[-1]['path_distance_m'],
        'active_path_error_max_m':max(r['path_distance_m'] for r in active_rows),
        'active_yaw_first_deg':active_rows[0]['yaw_deg'],'active_yaw_last_deg':active_rows[-1]['yaw_deg'],
        'active_path_heading_first_deg':active_rows[0]['path_heading_deg'],
        'active_path_heading_last_deg':active_rows[-1]['path_heading_deg'],
        'active_heading_error_first_deg':active_rows[0]['heading_error_deg'],
        'active_heading_error_last_deg':active_rows[-1]['heading_error_deg'],
        'rotation_sign_matching_samples':matched_rotation,'rotation_sign_comparable_samples':len(moving_rows),
        'matching_states':sorted({e['message']['data'] for e in by['/planning/map_match_status']}),
        'original_file_hashes':hashes}
    (output/'findings.json').write_text(json.dumps(facts,indent=2))
    with (output/'ego_speed_timing.csv').open('w',newline='') as f:
        fields=['t_s','speed_kmh','source_stamp_ns','source_to_receive_s','receive_wall_ns']
        writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader()
        for e in by['/ego_vehicle_status']:
            writer.writerow(dict(t_s=e['t_s'],speed_kmh=speed_of(e),source_stamp_ns=stamp_ns(e),
                source_to_receive_s=(e['receive_ros_ns']-stamp_ns(e))/1e9,receive_wall_ns=e['receive_wall_ns']))
    plot(output, by, rows, phases, abort_t, cap)
    for p in originals:
        assert hashlib.sha256(p.read_bytes()).hexdigest()==hashes[p.name],p
    print(json.dumps(facts,indent=2))
    print('Original session files unchanged. Artifacts:', output)


def plot(output, by, rows, phases, abort, cap):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(5,1,figsize=(14,15),sharex=True)
    axes[0].plot([e['t_s'] for e in by['/ego_vehicle_status']], [speed_of(e) for e in by['/ego_vehicle_status']], '.-',ms=2,label='raw Ego ~50Hz')
    axes[0].step([e['t_s'] for e in by['/localization/gps_speed']], [e['message']['data']*3.6 for e in by['/localization/gps_speed']],where='post',label='GPS interval speed ~5Hz')
    axes[0].step([e['t_s'] for e in by['/planning/target_speed']], [e['message']['data'] for e in by['/planning/target_speed']],where='post',label='target')
    axes[0].axhline(cap,color='red',linestyle='--',label='strict measured abort limit')
    axes[0].set_ylabel('km/h')
    t=[r['t_s'] for r in rows]
    def values(key):return [r[key] if finite(r.get(key)) else math.nan for r in rows]
    for ax, keys, unit in [
        (axes[1],['path_distance_m','control_path_error_m'],'m'),
        (axes[2],['yaw_deg','path_heading_deg'],'degrees'),
        (axes[3],['pp_steering_normalized','front_steer','accel','brake'],'normalized'),
        (axes[4],['imu_gyro_z_deg_s','heading_error_deg'],'deg/s or deg')]:
        for key in keys:ax.plot(t,values(key),label=key)
        ax.set_ylabel(unit)
    for ax in axes:
        ax.axvline(abort,color='red',label='supervisor abort')
        ax.grid(alpha=.3);ax.legend(fontsize=8,loc='best')
    axes[-1].set_xlabel('Monotonic receive time since recorder start (s)')
    fig.tight_layout();fig.savefig(output/'abort_timeline.png',dpi=150);plt.close(fig)
    fig,ax=plt.subplots(figsize=(13,5))
    egos=[e for e in by['/ego_vehicle_status'] if abort-.4<=e['t_s']<=abort+.5]
    ax.plot([e['t_s']-abort for e in egos],[speed_of(e) for e in egos],'.-',label='raw Ego')
    ax.axhline(cap,color='red',linestyle='--',label='1 km/h abort limit');ax.axvline(0,color='black',label='abort request')
    ax.set_xlabel('Seconds relative to abort');ax.set_ylabel('km/h');ax.grid();ax.legend()
    fig.tight_layout();fig.savefig(output/'speed_abort_zoom.png',dpi=150);plt.close(fig)


if __name__=='__main__':
    main()

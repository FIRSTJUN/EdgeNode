import importlib.util,json
from pathlib import Path
spec=importlib.util.spec_from_file_location('analyze_tracking_diagnostics',Path(__file__).with_name('analyze_tracking_diagnostics.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def event(t,steer,yaw,target,reason='EXTENDED'):
    d=dict(stamp_ns=1_000_000_000+round(t*1e9),state='TRACKING',reason_code='TRACKING',
           straight_mode='STRAIGHT',straight_reason=reason,front_steer=steer,pose=[0.,0.,yaw],
           selected=dict(target_point=[target,0.,0.],nearest_distance_m=.1),context={})
    return dict(t_s=t,topic='/control/tracking_diagnostics',message=dict(data=json.dumps(d)))


def test_atomic_command_and_target_steps_use_controller_timestamp():
    rows=m.rows_from_events([event(0.,.2,0.,3.),event(.1,-.2,.01,3.2)])
    assert abs(rows[1]['command_rate_per_s']+4.)<1e-10
    assert abs(rows[1]['target_point_step_m']-.2)<1e-10
    result=m.summarize(rows)
    assert result['groups']['STRAIGHT']['steering']['direction_changes']==1
    assert result['tracking_samples']==2


def test_absent_diagnostic_topic_is_unknown_not_zero_vibration_proof():
    result=m.summarize(m.rows_from_events([]))
    assert result['conclusion']=='NO_TRACKING_EVIDENCE'
    assert result['groups']=={}

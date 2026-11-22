"""No vehicle actuation. Test isolation, saturation ambiguity and safety exits."""
import math
import pytest
from compare_steering_limits import Plant,simulate,interpolate,episodes


def data(offset=.1):
    cfg=dict(wheelbase_m=2.84,max_wheel_angle_rad=.610865,steering_sign=-1.,max_path_error_m=2.,
        max_path_heading_error_deg=80.,localization_timeout_sec=.6,local_path_timeout_sec=.6,
        gps_speed_timeout_sec=.6,command_timeout_sec=.6)
    pcfg=dict(local_path_length_m=20.,local_path_search_back=3,local_path_search_forward=10,local_path_resample_spacing_m=2.)
    frames=[]
    for i in range(61):
        t=i/30
        frames.append(dict(t=t,state='TRACKING',target_speed_kmh=3.6,measured_speed_kmh=3.6,
            sensor_source_t=t,residual_body=[0.,0.,0.],path_source_stamp_ns=i//2,
            context={'selected_lookahead_m':2.5},receive_ages_s=dict(pose=0.,path=0.,gps_speed=0.,target=0.)))
    return dict(params={'/control_node':cfg,'/planning_node':pcfg},route=[[float(i),0.,0.] for i in range(101)],
        frames=frames,ego_times=[0.,2.1],ego=[[0.,offset,0.,1.],[2.1,offset,0.,1.]])


def test_identical_nonbinding_limits_cannot_invent_performance_change():
    d=data();m,a=simulate(d,.7,Plant());n,b=simulate(d,1.,Plant())
    assert m['status']==n['status']=='COMPLETED_RECORDED_WINDOW'
    assert [r['x_m'] for r in a]==[r['x_m'] for r in b]
    assert m['max_error_m']==n['max_error_m']


def test_raising_software_cap_cannot_bypass_hypothetical_hardware_cap():
    d=data(1.);plant=Plant(physical_angle_deg=math.degrees(.7*.610865))
    m,a=simulate(d,.7,plant);n,b=simulate(d,1.,plant)
    assert any(abs(r['command'])>.7 for r in b)
    assert max(abs(x['y_m']-y['y_m']) for x,y in zip(a,b))<1e-10
    assert m['max_error_m']==pytest.approx(n['max_error_m'])


def test_existing_path_error_guard_ends_prescribed_speed_experiment():
    metrics,rows=simulate(data(2.1),1.,Plant())
    assert metrics['status']=='SAFETY_STOP_REQUIRED'
    assert len(rows)==1 and rows[0]['command']==0.


def test_recorded_watchdog_failure_is_not_disabled_for_comparison():
    d=data();d['frames'][0]['receive_ages_s']['gps_speed']=.61
    metrics,rows=simulate(d,.9,Plant())
    assert metrics['status']=='WATCHDOG_STOP_REQUIRED'
    assert len(rows)==1


def test_angle_interpolation_and_episode_duration_use_time_not_sample_count():
    value=interpolate([0.,1.],[[math.radians(179)],[math.radians(-179)]],.5,0)
    assert abs(abs(value[0])-math.pi)<1e-12
    rows=[dict(t_s=0.,dt_s=.1,sat=True),dict(t_s=.1,dt_s=.2,sat=True),dict(t_s=.3,dt_s=.1,sat=False)]
    assert episodes(rows,'sat')==pytest.approx([.3])


def test_controller_model_is_fixed_while_plant_wheelbase_varies():
    d=data();before=dict(d['params']['/control_node'])
    simulate(d,.8,Plant(wheelbase_m=3.1))
    assert d['params']['/control_node']==before

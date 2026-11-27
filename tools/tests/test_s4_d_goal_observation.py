import copy
import math
import pytest
from s4_d_goal_observation import GoalObservation


def arrived():
    return {'/planning/fsm_state': 'WAIT_FOR_LOCAL_PATH',
            '/planning/drive_status': 'NOT_READY',
            '/ctrl_cmd': {'accel': 0., 'brake': .65},
            '/planning/s4_sensor_state': {'ready': True},
            '/planning/goal_state': {'phase': 'GOAL_REACHED', 'reached': True, 'position_error_m': .2,
                                     'heading_error_rad': .01},
            '/ego_vehicle_status': {'speed_kmh': .03},
            '/planning/target_speed': 0.}


def test_requires_overtake_return_and_five_seconds_of_actual_goal_stop():
    observation = GoalObservation()
    assert observation.observe(arrived(), 10., overtake_return_verified=False) is None
    assert observation.observe(arrived(), 30., overtake_return_verified=False) is None
    assert observation.observe(arrived(), 31., overtake_return_verified=True) is None
    assert observation.observe(arrived(), 35.99, overtake_return_verified=True) is None
    assert observation.observe(arrived(), 36., overtake_return_verified=True) == {
        'phase': 'GOAL_REACHED', 'reached': True, 'position_error_m': .2, 'heading_error_rad': .01,
        'verified_hold_s': 5., 'observed_before_supervisor_stop': True}


def test_interrupted_arrival_restarts_hold():
    for key, field, value in [('/planning/fsm_state', None, 'NORMAL_DRIVE'),
                              ('/planning/fsm_state', None, 'EMERGENCY_STOP'),
                              ('/planning/drive_status', None, 'ACTIVE'),
                              ('/planning/goal_state', 'phase', 'SETTLING'),
                              ('/planning/goal_state', 'reached', False),
                              ('/planning/goal_state', 'position_error_m', .81),
                              ('/planning/goal_state', 'heading_error_rad', math.radians(8.1)),
                              ('/ego_vehicle_status', 'speed_kmh', .16),
                              ('/planning/target_speed', None, 1.),
                              ('/ctrl_cmd', 'accel', .01),
                              ('/ctrl_cmd', 'brake', .59),
                              ('/planning/s4_sensor_state', 'ready', False),
                              ('/planning/s4_sensor_state', 'latched_reason', 'SOURCE_STALE')]:
        observation = GoalObservation()
        observation.observe(arrived(), 1., overtake_return_verified=True)
        bad = copy.deepcopy(arrived())
        if field is None:
            bad[key] = value
        else:
            bad[key][field] = value
        assert observation.observe(bad, 5.9, overtake_return_verified=True) is None
        assert observation.observe(arrived(), 6., overtake_return_verified=True) is None
        assert observation.observe(arrived(), 10.99, overtake_return_verified=True) is None
        assert observation.observe(arrived(), 11., overtake_return_verified=True)


def test_nonfinite_missing_or_negative_measurements_cannot_prove_goal():
    for key, field in [('/planning/goal_state', 'position_error_m'),
                       ('/planning/goal_state', 'heading_error_rad'),
                       ('/ego_vehicle_status', 'speed_kmh')]:
        for value in (None, math.nan, math.inf, -.01, True):
            observation = GoalObservation()
            bad = copy.deepcopy(arrived()); bad[key][field] = value
            assert observation.observe(bad, 1., overtake_return_verified=True) is None
            assert observation.observe(bad, 7., overtake_return_verified=True) is None


def test_clock_regression_does_not_preserve_hold():
    observation = GoalObservation()
    observation.observe(arrived(), 10., overtake_return_verified=True)
    assert observation.observe(arrived(), 8., overtake_return_verified=True) is None
    assert observation.observe(arrived(), 10., overtake_return_verified=True) is None
    assert observation.observe(arrived(), 15., overtake_return_verified=True)


def run_observer_completion_branch(samples, require_goal):
    """실제 관측 루프의 완료 분기를 ROS 없이 실행한다."""
    import ast
    from pathlib import Path
    from types import SimpleNamespace
    tree = ast.parse(Path(__file__).parents[1].joinpath('s4_d_morai_overtake_trial.py').read_text())
    loop = next(node for node in ast.walk(tree) if isinstance(node, ast.While)
                and ast.unparse(node.test) == 'time.monotonic() - started < duration')
    first = next(i for i, node in enumerate(loop.body) if isinstance(node, ast.If)
                 and 'normal_speed_floor_kmh' in ast.unparse(node.test))
    branches = loop.body[first:first+2]
    wrapper = ast.parse('for clock, v in samples:\n debug=v["/planning/avoidance_debug"]\n stage=debug["stage"]\n sensor=v["/planning/s4_sensor_state"]\n pass\n').body[0]
    wrapper.body[-1:] = branches
    env = dict(samples=samples, a=SimpleNamespace(autonomous_goal=require_goal,
               normal_speed_floor_kmh=18., normal_resume_seconds=3.),
               summary={}, normal_since=None, goal_observation=GoalObservation())
    env['time'] = SimpleNamespace(monotonic=lambda: env['clock'])
    exec(compile(ast.fix_missing_locations(ast.Module(body=[wrapper], type_ignores=[])),
                 '<실제 D 관측 완료 분기>', 'exec'), env)
    return env['summary']


def returned():
    return {'/planning/fsm_state': 'NORMAL_DRIVE',
            '/planning/avoidance_debug': {'dynamic_completed': 1, 'stage': 'NORMAL'},
            '/planning/s4_sensor_state': {'ready': True},
            '/ego_vehicle_status': {'speed_kmh': 20.},
            '/planning/target_speed': 20.}


def test_actual_observer_goal_mode_continues_after_normal_return():
    goal = arrived() | {'/planning/avoidance_debug': {'dynamic_completed': 1, 'stage': 'NORMAL'},
                        '/planning/s4_sensor_state': {'ready': True}}
    result = run_observer_completion_branch([(1., returned()), (4., returned()),
                                             (5., goal), (9.99, goal), (10., goal)], True)
    assert result['success'] and result['autonomous_goal']['verified_hold_s'] == 5.
    assert result['overtake_return_verified_before_goal']


def test_actual_observer_goal_mode_cannot_succeed_on_return_alone():
    result = run_observer_completion_branch([(1., returned()), (4., returned()),
                                             (20., returned())], True)
    assert result['overtake_return_verified_before_goal'] and not result.get('success')


def test_actual_observer_regular_overtake_mode_keeps_return_completion():
    result = run_observer_completion_branch([(1., returned()), (4., returned())], False)
    assert result['success'] and result['normal_resumed_s'] == 3.


def test_actual_r11_production_goal_stop_completes_before_later_failed_trial():
    import json
    from pathlib import Path
    fixture=json.loads((Path(__file__).parent/'data/d100-r11-real-goal-stop.json').read_text())
    rows=fixture['rows'];goals=[r for r in rows if r['values']['/planning/goal_state'].get('reached')]
    assert goals and all(r['values']['/planning/fsm_state']=='WAIT_FOR_LOCAL_PATH' for r in goals)
    assert all(r['values']['/ctrl_cmd']['accel']==0. and r['values']['/ctrl_cmd']['brake']>=.6 for r in goals)
    result=run_observer_completion_branch([(r['t'],r['values'])for r in rows],True)
    assert result['success'] and result['dynamic_completed']==1
    assert result['overtake_return_verified_before_goal']
    assert 5.<=result['autonomous_goal']['verified_hold_s']<6.
    assert result['autonomous_goal']['position_error_m']<=.8


@pytest.mark.parametrize('fsm,drive,valid',[
    ('WAIT_FOR_LOCAL_PATH','NOT_READY',True),
    ('GOAL_REACHED','NOT_READY',True),
    ('GOAL_REACHED','ACTIVE',True),
    ('WAIT_FOR_LOCAL_PATH','ACTIVE',False),
    ('NORMAL_DRIVE','ACTIVE',False),
    ('EMERGENCY_STOP','NOT_READY',False),
    ('GOAL_REACHED','DISABLED',False)])
def test_only_explicit_production_terminal_pairs_can_prove_stop(fsm,drive,valid):
    v=arrived();v.update({'/planning/fsm_state':fsm,'/planning/drive_status':drive})
    observer=GoalObservation();assert observer.observe(v,10.,overtake_return_verified=True)is None
    assert bool(observer.observe(v,15.,overtake_return_verified=True))is valid


def test_retained_path_goal_still_requires_all_physical_sensor_and_five_second_gates():
    for key,field,value in [('/ctrl_cmd','brake',.59),('/ctrl_cmd','accel',.01),
                            ('/ego_vehicle_status','speed_kmh',.16),
                            ('/planning/goal_state','position_error_m',.81),
                            ('/planning/goal_state','heading_error_rad',math.radians(8.1)),
                            ('/planning/s4_sensor_state','ready',False),
                            ('/planning/s4_sensor_state','latched_reason','SOURCE_STALE')]:
        v=arrived();v.update({'/planning/fsm_state':'GOAL_REACHED','/planning/drive_status':'ACTIVE'})
        observer=GoalObservation();assert observer.observe(v,1.,overtake_return_verified=True)is None
        bad=copy.deepcopy(v);bad[key][field]=value
        assert observer.observe(bad,5.99,overtake_return_verified=True)is None
        assert observer.observe(v,6.,overtake_return_verified=True)is None
        assert observer.observe(v,10.99,overtake_return_verified=True)is None
        assert observer.observe(v,11.,overtake_return_verified=True)


def test_actual_r29_normal_recovery_and_retained_path_goal_false_negative_replays():
    import json
    from pathlib import Path
    fixture=json.loads((Path(__file__).parent/'data/d100-r29-retained-path-real-goal-stop.json').read_text())
    assert fixture['original_trial_error']
    goals=[r for r in fixture['rows']if r['values'].get('/planning/goal_state',{}).get('phase')=='GOAL_REACHED']
    assert goals and all(r['values']['/planning/fsm_state']=='GOAL_REACHED'and r['values']['/planning/drive_status']=='ACTIVE'for r in goals)
    for row in goals:
        actual=row['audit_only_actual_ego'];assert actual['vehicle_state']['brake']>=.6
        assert math.sqrt(sum(x*x for x in actual.get('velocity',{}).values()))<.05
    result=run_observer_completion_branch([(r['t'],r['values'])for r in fixture['rows']],True)
    assert result['success']and result['dynamic_completed']==1 and result['normal_resumed_s']>=3.
    assert 5.<=result['autonomous_goal']['verified_hold_s']<6.

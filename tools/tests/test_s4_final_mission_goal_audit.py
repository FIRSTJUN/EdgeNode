import math

from s4_final_mission_audit import recorded_goal_stop_ready


def values():
    return dict(
        goal={'phase':'GOAL_REACHED','reached':True},
        fsm='WAIT_FOR_LOCAL_PATH',
        drive_status='NOT_READY',
        target_speed=0.,
        control={'accel':0.,'brake':.65,'steer':0.},
        sensor={'ready':True,'latched_reason':''},
        speed_kmh=.01,
        position_error_m=.3,
        heading_error_rad=math.radians(1.),
    )


def test_retained_terminal_path_is_valid_only_with_explicit_goal_and_physical_gates():
    assert recorded_goal_stop_ready(**values())


def test_goal_reached_fsm_terminal_pairs_remain_valid():
    for drive in ('NOT_READY','ACTIVE'):
        row=values()|{'fsm':'GOAL_REACHED','drive_status':drive}
        assert recorded_goal_stop_ready(**row)


def test_path_fsm_alone_cannot_prove_arrival():
    row=values();row['goal']={'phase':'SETTLING','reached':False}
    assert not recorded_goal_stop_ready(**row)
    row=values()|{'fsm':'NORMAL_DRIVE','drive_status':'ACTIVE'}
    assert not recorded_goal_stop_ready(**row)


def test_each_recorded_safety_gate_is_mandatory():
    changes=(
        ('target_speed',.1),
        ('speed_kmh',.151),
        ('position_error_m',.801),
        ('heading_error_rad',math.radians(8.01)),
    )
    for key,value in changes:
        assert not recorded_goal_stop_ready(**(values()|{key:value}))
    for key,value in (('accel',.01),('brake',.59)):
        row=values();row['control']=row['control']|{key:value}
        assert not recorded_goal_stop_ready(**row)
    for key,value in (('ready',False),('latched_reason','SOURCE_STALE')):
        row=values();row['sensor']=row['sensor']|{key:value}
        assert not recorded_goal_stop_ready(**row)

"""Analytic straight route check for the offline trial (no ROS)."""
from evaluate_overtake_tracking import evaluate


def test_straight_trial_keeps_zero_steer_and_reports_sampled_scope():
    candidate=dict(points_xyz=[[float(i),0.,0.] for i in range(10)],
        headings_rad=[0.]*10,
        design_model=dict(vehicle=dict(front_m=2.9,rear_m=2.9,left_m=1.4,right_m=1.4,wheelbase_m=2.84)),
        synthetic_obstacle=dict(center_xy_m=[4.,20.],size_m=[4.,2.],yaw_rad=0.),
        metrics=dict(footprint_inflation_m=.1))
    r=evaluate(candidate,2.)
    assert r['reason']=='NEAR_PATH_END'
    assert r['max_tracking_error_m']<1e-10
    assert r['max_abs_wire_command']==0.
    assert not r['trial_npc_intersection']
    assert r['continuous_swept_volume_status']=='CONSERVATIVE_ENVELOPE_OF_INTERPOLATED_TEST_POSES'
    assert r['minimum_swept_envelope_trial_npc_gap_m']<=r['minimum_trial_npc_gap_m']

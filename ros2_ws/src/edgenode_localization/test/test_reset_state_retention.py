"""Document the existing EKF teleport response; no filter behavior is changed."""
import pytest
from edgenode_localization.ekf import EKF


def test_position_update_after_reset_blends_old_position_and_retains_velocity():
    ekf = EKF()
    ekf.initialize(179.456, 0, 0, v=1.0)
    ekf.update_position(86.493, 0)
    state = ekf.get_state()
    assert 86.493 < state[0] < 179.456
    assert state[3] == pytest.approx(1.0)


def test_stationary_gps_and_imu_can_converge_after_large_jump_without_forced_reset():
    import math
    ekf=EKF();ekf.initialize(600.,1000.,.5,v=5.)
    for _ in range(100):ekf.predict(0.,.02)
    ekf.update_position(13.5,1100.)
    assert math.dist(ekf.get_state()[:2],(13.5,1100.))>.5
    for step in range(2000):
        ekf.predict(0.,.02);ekf.update_yaw(.5)
        if step%10==0:
            ekf.update_position(13.5,1100.);ekf.update_velocity(0.)
    state=ekf.get_state()
    assert math.dist(state[:2],(13.5,1100.))<.5
    assert abs(state[3])*3.6<.1

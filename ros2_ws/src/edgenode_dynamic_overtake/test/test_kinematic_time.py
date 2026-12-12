import pytest
from edgenode_dynamic_overtake.kinematic_time import KinematicTimeHistory


@pytest.mark.parametrize('rate',[.5,.75,1.,1.2])
def test_same_original_interval_converts_constant_reported_motion(rate):
    history=KinematicTimeHistory();origin=1_000_000_000
    for i in range(11):history.add(origin+i*100_000_000,(6.*rate*i*.1,0.,0.),6.)
    value=history.estimate(origin+1_000_000_000)
    assert value is not None and value['rate']==pytest.approx(rate)
    assert value['kinematic_duration_s']==pytest.approx(rate*value['source_duration_s'])
    assert value['last_source_ns']==origin+1_000_000_000
    assert value['source_timestamps_unchanged']


def test_reported_acceleration_is_integrated_over_same_interval():
    history=KinematicTimeHistory();origin=1_000_000_000;rate=.73
    for i in range(11):
        elapsed=i*.1;physical=rate*elapsed
        history.add(origin+i*100_000_000,(2.*physical+.5*1.5*physical**2,0.),2.+1.5*physical)
    value=history.measure(origin+200_000_000,origin+800_000_000)
    assert value['rate']==pytest.approx(rate)


def test_missing_brackets_long_gaps_and_stationary_source_do_not_grant_estimate():
    history=KinematicTimeHistory();origin=1_000_000_000
    history.add(origin,(0.,0.),0.);history.add(origin+100_000_000,(0.,0.),0.)
    assert history.measure(origin,origin+100_000_000)is None
    assert history.sample(origin-1)is None and history.sample(origin+100_000_001)is None
    history=KinematicTimeHistory()
    history.add(origin,(0.,0.),2.);history.add(origin+300_000_000,(.45,0.),2.)
    assert history.measure(origin,origin+300_000_000)is None
    assert history.sample(origin+150_000_000)is None


def test_relocation_clears_old_calibration_without_source_extrapolation():
    history=KinematicTimeHistory();origin=1_000_000_000
    for i in range(8):history.add(origin+i*100_000_000,(i*.4,0.),5.)
    assert history.estimate(origin+700_000_000)is not None
    assert history.add(origin+800_000_000,(100.,0.),5.)
    assert history.estimate(origin+800_000_000)is None and len(history.rows)==1


@pytest.mark.parametrize('source',[None,0,-1,True,1.0,'1000000000'])
def test_missing_reset_source_cannot_raise_or_grant_motion_time(source):
    history=KinematicTimeHistory();history.add(1_000_000_000,(0.,0.),1.)
    assert history.estimate(source)is None

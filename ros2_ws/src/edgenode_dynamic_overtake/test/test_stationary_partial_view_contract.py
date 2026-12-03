import numpy as np

from edgenode_dynamic_tracking.kinematics import Observation,Track
from edgenode_dynamic_tracking.stationary_hypothesis import (
    StationaryHypothesis,StationaryCandidate)
from edgenode_dynamic_overtake.vehicle_observation import PartialVehicleObservation


LENGTH=7.752891540527344
WIDTH=3.47639536857605


def surface(x0,x1,y0,y1):
    piece=((x0,y0),(x1,y0),(x1,y1),(x0,y1))
    return Observation(((x0+x1)/2,(y0+y1)/2),(piece,))


def fitted(raw,point_axes,interval_axes=()):
    return PartialVehicleObservation((0.,0.),raw.footprints,raw.center_xy,
        LENGTH,WIDTH,point_axes,interval_axes)


def hypothesis():
    rear=surface(-LENGTH/2,-LENGTH/2,-WIDTH/2,WIDTH/2)
    observation=fitted(rear,((1.,0.),(0.,1.)))
    track=Track(1,np.array((0.,0.,0.,0.)),np.eye(4),1,1,30,observation)
    return StationaryHypothesis(track,(-10.,0.,0.),0.)


def test_side_only_support_change_does_not_claim_longitudinal_translation():
    side=surface(-2.8,3.0,WIDTH/2,WIDTH/2)
    side_fit=fitted(side,((0.,1.),),(((1.,0.),-2.8,3.0),))
    assert hypothesis().consistent(side,(-6.,-3.,0.),side_fit)


def test_measured_end_translation_and_out_of_template_support_still_reject():
    moved_rear=surface(-LENGTH/2+1.,-LENGTH/2+1.,-WIDTH/2,WIDTH/2)
    moved_fit=fitted(moved_rear,((1.,0.),(0.,1.)))
    assert not hypothesis().consistent(moved_rear,(-10.,0.,0.),moved_fit)
    outside=surface(-2.8,LENGTH/2+.61,WIDTH/2,WIDTH/2)
    outside_fit=fitted(outside,((0.,1.),),(((1.,0.),-2.8,LENGTH/2+.61),))
    assert not hypothesis().consistent(outside,(-6.,-3.,0.),outside_fit)


def candidate():
    rear=surface(-LENGTH/2,-LENGTH/2,-WIDTH/2,WIDTH/2)
    observation=fitted(rear,((1.,0.),(0.,1.)))
    track=Track(1,np.array((0.,0.,0.,0.)),np.eye(4),
        1_000_000_000,1_000_000_000,5,observation)
    return StationaryCandidate(track,(-10.,0.,0.),0.),rear,observation


def test_fixed_partial_body_requires_continuous_longitudinal_proof_before_promotion():
    proof,raw,observation=candidate()
    for index in range(1,17):
        source=1_000_000_000+index*100_000_000
        assert proof.support(source,raw,(-10.,0.,0.),observation)
        assert proof.ready(source) is (index==16)


def test_translating_end_and_freshness_gap_cannot_promote_fixed_body():
    proof,_,_=candidate()
    for index in range(1,17):
        shift=.31*index*.1
        raw=surface(-LENGTH/2+shift,-LENGTH/2+shift,-WIDTH/2,WIDTH/2)
        observation=PartialVehicleObservation((shift,0.),raw.footprints,
            raw.center_xy,LENGTH,WIDTH,((1.,0.),(0.,1.)),())
        accepted=proof.support(1_000_000_000+index*100_000_000,
            raw,(-10.,0.,0.),observation)
        if not accepted:break
    assert not accepted and not proof.ready(2_600_000_000)
    proof,raw,observation=candidate()
    assert not proof.support(1_600_000_001,raw,(-10.,0.,0.),observation)


def interval_candidate():
    raw=surface(-2.,1.,-1.,1.)
    observation=fitted(raw,(),(
        ((1.,0.),1.-LENGTH/2,-2.+LENGTH/2),
        ((0.,1.),1.-WIDTH/2,-1.+WIDTH/2)))
    track=Track(1,np.array((0.,0.,0.,0.)),np.eye(4),
        1_000_000_000,1_000_000_000,5,observation)
    return StationaryCandidate(track,(-10.,0.,0.),0.),raw,observation


def test_fixed_interval_only_body_can_promote_but_translated_support_cannot():
    proof,raw,observation=interval_candidate()
    for index in range(1,17):
        source=1_000_000_000+index*100_000_000
        assert proof.support(source,raw,(-10.,0.,0.),observation)
    assert proof.ready(source)
    proof,_,_=interval_candidate()
    for index in range(1,17):
        shift=.31*index*.1
        raw=surface(-2.+shift,1.+shift,-1.,1.)
        observation=PartialVehicleObservation((shift,0.),raw.footprints,
            raw.center_xy,LENGTH,WIDTH,(),(
                ((1.,0.),1.+shift-LENGTH/2,-2.+shift+LENGTH/2),
                ((0.,1.),1.-WIDTH/2,-1.+WIDTH/2)))
        accepted=proof.support(1_000_000_000+index*100_000_000,
            raw,(-10.,0.,0.),observation)
        if not accepted:break
    assert not accepted

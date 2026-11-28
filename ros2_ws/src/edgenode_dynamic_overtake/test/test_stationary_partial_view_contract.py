import numpy as np

from edgenode_dynamic_tracking.kinematics import Observation,Track
from edgenode_dynamic_tracking.stationary_hypothesis import StationaryHypothesis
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

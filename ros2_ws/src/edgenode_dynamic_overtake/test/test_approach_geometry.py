"""Earlier reference geometry keeps transition/body/return contracts intact."""
import math
import numpy as np
import pytest
from edgenode_dynamic_overtake.trajectory import maneuver
from edgenode_planning.lane_geometry import LanePair,arc
from edgenode_planning.vehicle_geometry import sonata_geometry


def inputs():
    pair=LanePair([(float(i),0.,0.) for i in range(181)],
                  [(float(i),3.8,0.) for i in range(181)],[('a','b')],'left',[180.])
    lead=dict(center_xy=(25.,0.),velocity_xy_mps=(10/3.6,0.),
              vehicle_length_model_m=4.93,vehicle_width_model_m=2.12,
              motion_sigma_mps=.1,covariance=np.diag([.01,.01,.005,.005]).tolist())
    return pair,lead


def test_default_geometry_preserves_eight_metre_approach():
    pair,lead=inputs();args=(pair,(0.,0.,0.),0.,20.,lead,sonata_geometry())
    assert maneuver(*args)==maneuver(*args,approach_m=8.)


def test_nonexecutable_preparation_can_reserve_twelve_metre_approach_only():
    pair,lead=inputs();args=(pair,(0.,0.,0.),0.,20.,lead,sonata_geometry())
    prepared=maneuver(*args,approach_m=12.,geometry_only=True)
    assert prepared['approach_m']==12.
    assert arc(prepared['approach'])[-1]==pytest.approx(12.)
    with pytest.raises(ValueError,match='D_INVALID_APPROACH_GEOMETRY'):
        maneuver(*args,approach_m=12.)
    with pytest.raises(ValueError,match='D_INVALID_APPROACH_GEOMETRY'):
        maneuver(*args,approach_m=12.001,geometry_only=True)
    extended=maneuver(*args,approach_m=45.,geometry_only=True,
        maximum_prepared_approach_m=45.)
    assert extended['approach_m']==45.
    with pytest.raises(ValueError,match='D_INVALID_PREPARED_APPROACH_BOUND'):
        maneuver(*args,approach_m=45.,geometry_only=True,
            maximum_prepared_approach_m=45.001)
    shortened=maneuver(*args,approach_m=45.,geometry_only=True,
        maximum_prepared_approach_m=45.,transition_reduction_m=2.)
    assert shortened['transition_m']==pytest.approx(
        extended['transition_m']-2.)
    with pytest.raises(ValueError,match='D_INVALID_TRANSITION_REDUCTION'):
        maneuver(*args,approach_m=45.,geometry_only=True,
            maximum_prepared_approach_m=45.,transition_reduction_m=3.001)


@pytest.mark.parametrize('approach',[4.,6.])
def test_shorter_native_approach_moves_entry_earlier_without_shortening_lane_transition(approach):
    pair,lead=inputs();args=(pair,(0.,0.,0.),0.,20.,lead,sonata_geometry())
    old=maneuver(*args,entry_speed_kmh=18.)
    new=maneuver(*args,entry_speed_kmh=18.,approach_m=approach)
    assert new['approach_end_s']==pytest.approx(old['approach_end_s']-(8.-approach))
    assert new['entry_end_s']==pytest.approx(old['entry_end_s']-(8.-approach))
    assert new['transition_m']==old['transition_m']
    assert new['required_return_gap_m']==old['required_return_gap_m']==8.
    assert new['native_handoff_tail_m']==old['native_handoff_tail_m']
    assert new['return_end_s']+new['native_handoff_tail_m']<pair.length
    assert new['approach'][0]==old['approach'][0]
    assert math.dist(new['approach'][-1][:2],new['entry'][0][:2])<1e-8
    assert arc(new['approach'])[-1]==pytest.approx(approach)


@pytest.mark.parametrize('distance',[0.,2.5,3.999,8.001,float('nan'),float('inf')])
def test_invalid_or_unbounded_approach_is_rejected(distance):
    pair,lead=inputs()
    with pytest.raises(ValueError,match='D_INVALID_APPROACH_GEOMETRY'):
        maneuver(pair,(0.,0.,0.),0.,20.,lead,sonata_geometry(),approach_m=distance)

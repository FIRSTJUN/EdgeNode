"""Positive same-source evidence must not erase independent/uncertain hazards."""
import copy
from types import SimpleNamespace
import numpy as np
import pytest
from edgenode_dynamic_tracking.kinematics import Observation,Track
from edgenode_dynamic_overtake.source_association import merge_overlapping_views,attach_unmatched_body_part
from edgenode_dynamic_overtake.vehicle_observation import vehicle_observation
from edgenode_dynamic_overtake.road_kinematics import RoadObstacleTracking


def rect(x0,x1,y0,y1):
    return ((x0,y0),((x0+x1)/2,y0),(x1,y0),(x1,(y0+y1)/2),
            (x1,y1),((x0+x1)/2,y1),(x0,y1),(x0,(y0+y1)/2))


def matcher():
    return SimpleNamespace(links=[dict(idx='native',points=[(0.,0.,0.),(100.,0.,0.)],_bbox=(0.,-2.,100.,2.))],bbox_candidate=lambda *a:True)


def fit(part):
    return vehicle_observation(Observation(tuple(np.mean(part,axis=0)),(part,)),(0.,0.,0.),matcher())[0]


def test_overlapping_views_near_old_prior_boundary_are_one_observation_without_growing_gate():
    parts=[rect(20.,20.8,-.7,.7),rect(19.9,21.3,-.9,.9)]
    result,evidence=merge_overlapping_views([fit(p) for p in parts],[1,None],(0.,0.,0.),matcher(),[],4.93,2.12)
    assert len(result)==1 and result[0].footprints==tuple(parts)
    assert evidence[0]['owner']==1


@pytest.mark.parametrize('parts,owners',[
    ([rect(20.,21.3,-.9,.9),rect(26.,27.3,-.9,.9)],[1,None]),
    ([rect(20.,21.3,-.9,.9),rect(20.,21.3,2.9,4.7)],[1,None]),
    ([rect(20.,21.3,-.9,.9),rect(20.1,21.4,-.9,.9)],[1,2]),
])
def test_distinct_or_disjoint_cars_stay_independent(parts,owners):
    observations=[fit(p) for p in parts]
    # Adjacent face can be outside this deliberately single-lane test map.
    observations=[o if o is not None else Observation(tuple(np.mean(p,axis=0)),(p,)) for o,p in zip(observations,parts)]
    result,_=merge_overlapping_views(observations,owners,(0.,0.,0.),matcher(),[],4.93,2.12)
    assert len(result)==2


def parent(identifier=1):
    part=rect(17.6,18.5,-.8,.8)
    track=Track(identifier,np.array([20.,0.,2.,0.]),np.eye(4),1_000_000_000,2_000_000_000,20,
                Observation((20.,0.),(part,),model_length_m=4.93,model_width_m=2.12))
    track.motion_velocity=np.array([2.,0.]);track.motion_sigma=.1
    return track


def test_unmatched_tiny_body_part_changes_only_source_footprint_ownership():
    track=parent();before=copy.deepcopy(track);piece=rect(20.5,21.,.4,.8)
    assert attach_unmatched_body_part(Observation((18.5,.6),(piece,)),[track],2_000_000_000,lambda p:0.,{1:True})==1
    assert track.observation.footprints==before.observation.footprints+(piece,)
    for name in ['state','covariance','motion_velocity']:assert np.array_equal(getattr(track,name),getattr(before,name))
    for name in ['frames','observed_ns','history','motion_sigma']:assert getattr(track,name)==getattr(before,name)


@pytest.mark.parametrize('case',['ambiguous','stale','unknown','unconditioned','outside','large'])
def test_no_birth_suppression_without_unique_fresh_contained_moving_support(case):
    track=parent();tracks=[track];piece=rect(20.5,21.,.4,.8);modes={1:True}
    if case=='ambiguous':tracks.append(parent(2));modes[2]=True
    if case=='stale':track.observed_ns-=1
    if case=='unknown':track.frames=1
    if case=='unconditioned':modes[1]=False
    if case=='outside':piece=rect(20.5,21.,1.1,1.5)
    if case=='large':piece=rect(20.,21.,.4,.8)
    original=[t.observation for t in tracks]
    assert attach_unmatched_body_part(Observation((18.5,.6),(piece,)),tracks,2_000_000_000,lambda p:0.,modes) is None
    assert original==[t.observation for t in tracks]


def test_new_tracking_mode_is_opt_in():
    tracker=RoadObstacleTracking(heading_provider=lambda p:0.)
    assert not getattr(tracker,'source_support_association',False)


@pytest.mark.parametrize('owners,expected', [([1,None],[1]),([None,None],[None]),([1,2],[1,2])])
def test_existing_unique_owners_survive_same_source_merge_without_invention(owners,expected):
    parts=[rect(20.,20.8,-.7,.7),rect(19.9,21.3,-.9,.9)]
    observations=[fit(p)for p in parts]
    legacy,evidence=merge_overlapping_views(observations,owners,(0.,0.,0.),matcher(),[],4.93,2.12)
    result,new_evidence,preserved=merge_overlapping_views(observations,owners,(0.,0.,0.),matcher(),[],4.93,2.12,return_owners=True)
    assert result==legacy and new_evidence==evidence and preserved==expected

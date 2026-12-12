from types import SimpleNamespace
import numpy as np
from edgenode_dynamic_tracking.kinematics import Observation
from edgenode_dynamic_overtake.surface_owner import bounded_surface_owner
from edgenode_dynamic_overtake.view_tracker import ViewConsistentTracker
from edgenode_dynamic_overtake.road_kinematics import RoadObstacleTracking


def rect(x0,x1,y0,y1):
    return ((x0,y0),((x0+x1)/2,y0),(x1,y0),(x1,(y0+y1)/2),
            (x1,y1),((x0+x1)/2,y1),(x0,y1),(x0,(y0+y1)/2))


def prior(identifier,x,y,observed_ns=1_000_000_000):
    return SimpleNamespace(identifier=identifier,state=np.array((x,y,0.,0.)),observed_ns=observed_ns,
        observation=Observation((x,y),(),model_length_m=4.93,model_width_m=2.12))


def test_measured_patch_owner_is_unique_and_ambiguous_or_old_support_is_not_assigned():
    part=Observation((20.1,0.),(rect(20.,20.2,-.1,.1),))
    first=prior(1,20.,0.);second=prior(2,21.,0.)
    assert bounded_surface_owner(part,[first],.1,1_100_000_000,0.,4.93,2.12) is first
    assert bounded_surface_owner(part,[first,second],.1,1_100_000_000,0.,4.93,2.12) is None
    assert bounded_surface_owner(part,[first],.7,1_700_000_000,0.,4.93,2.12) is None


def test_adjacent_and_nose_to_tail_support_cannot_be_attributed_to_the_other_car():
    first=prior(1,20.,0.);adjacent=prior(2,20.,3.8);ahead=prior(3,26.,0.)
    part=Observation((20.,3.8),(rect(19.8,20.2,3.6,4.),))
    assert bounded_surface_owner(part,[first,adjacent,ahead],.1,1_100_000_000,0.,4.93,2.12) is adjacent
    part=Observation((25.,0.),(rect(24.8,25.2,-.2,.2),))
    assert bounded_surface_owner(part,[first,adjacent,ahead],.1,1_100_000_000,0.,4.93,2.12) is ahead
    part=Observation((20.,2.),(rect(19.8,20.2,1.8,2.2),))
    assert bounded_surface_owner(part,[first],.1,1_100_000_000,0.,4.93,2.12) is None


def test_front_quarter_patch_does_not_create_an_opposite_face_ghost_id():
    tracker=ViewConsistentTracker.__new__(ViewConsistentTracker)
    tracker.matcher=SimpleNamespace(links=[dict(idx='native',points=[(0.,0.,0.),(100.,0.,0.)],_bbox=(0.,-2.,100.,2.))],bbox_candidate=lambda *a:True)
    tracker.filter=RoadObstacleTracking(.3,1.5,1.2,heading_provider=lambda p:0.)
    tracker.length_prior=4.93;tracker.width_prior=2.12;tracker.reset()
    main=rect(17.535,18.9,-.9,.9);quarter=rect(20.7,21.1,.5,1.2)
    def frame(stamp,parts):
        return dict(status=dict(source_stamp_ns=stamp),points=[p for part in parts for p in part],
            objects=[dict(center_xy=np.mean(part,axis=0).tolist(),footprint_indices=[i])for i,part in enumerate(parts)])
    tracker.update(frame(1_000_000_000,[main]),(0.,0.,0.))
    tracker.update(frame(1_100_000_000,[main,quarter]),(0.,0.,0.))
    assert list(tracker.filter.tracks)==[1]
    assert tracker.filter.tracks[1].observation.footprints==(main,quarter)
    assert tracker.observation_models[-1]['raw_support_owner']==1

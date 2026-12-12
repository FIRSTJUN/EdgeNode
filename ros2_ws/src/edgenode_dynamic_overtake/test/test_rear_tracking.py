import copy
import math
import pytest
from edgenode_dynamic_tracking.kinematics import Observation
from edgenode_dynamic_overtake.rear_view_pairs import SourceTriples
from edgenode_dynamic_overtake.rear_tracking import complete_rear_surfaces, original_scene
from edgenode_dynamic_overtake.paired_scene import pair_frame, split_frame
from edgenode_dynamic_overtake.provenance import implementation_sha256


def frame(source, points=None):
    return dict(status=dict(source_stamp_ns=source, obstacle_digest=str(source), state='READY_OBSTACLES'),
                points=points or [[[0., 0.], [1., 0.], [1., 1.], [0., 1.]]])


def test_missing_or_different_physical_rear_epoch_cannot_release_a_snapshot():
    pairs=SourceTriples()
    pairs.add('main',frame(1_000_000_000));pairs.add('roof',frame(1_010_000_000))
    assert pairs.take() is None
    pairs.add('rear',frame(1_010_000_001))
    assert pairs.take() is None
    pairs.add('rear',frame(1_010_000_000))
    assert pairs.take()['d_rear_source_frame']['status']['source_stamp_ns']==1_010_000_000
    assert pairs.take() is None


def test_newest_complete_source_is_monotonic_bounded_and_never_renews_original():
    pairs=SourceTriples();original=frame(1_100_000_000);before=copy.deepcopy(original)
    for source in (1_000_000_000,1_100_000_000):
        for kind in ('main','roof','rear'):pairs.add(kind,original if source==1_100_000_000 else frame(source))
    result=pairs.take()
    assert result['status']['source_stamp_ns']==1_100_000_000
    assert original==before and result['d_rear_source_frame'] is original
    for kind in ('main','roof','rear'):pairs.add(kind,frame(1_000_000_000))
    assert pairs.take() is None
    for source in range(2_000_000_000,2_000_000_020):pairs.add('main',frame(source))
    assert len(pairs.pending['main'])==8


@pytest.mark.parametrize('bad',[None,True,1.0,-1,0])
def test_invalid_original_clock_is_rejected(bad):
    with pytest.raises(ValueError):SourceTriples().add('main',frame(bad))


def observation(sensor_max_x, ego):
    yaw=ego[2];c,s=math.cos(yaw),math.sin(yaw)
    vertices=[(x+.431,y) for x,y in ((sensor_max_x-2,-1),(sensor_max_x,-1),(sensor_max_x,1),(sensor_max_x-2,1))]
    world=[(ego[0]+c*x-s*y,ego[1]+s*x+c*y) for x,y in vertices]
    return Observation(tuple(world[0]),[world])


@pytest.mark.parametrize('ego',[(0.,0.,0.),(202.,1400.,math.pi/2),(30.,-15.,-.7)])
def test_roi_crop_rejects_only_vehicle_estimation_with_source_pose_and_fixed_offset(ego):
    cut=observation(-3.01,ego);edge=observation(-3.2,ego);whole=observation(-3.6,ego)
    accepted,clipped=complete_rear_surfaces([cut,whole,edge],ego,.431)
    assert accepted==[whole] and clipped==[cut,edge]


def test_all_raw_clipped_solids_survive_and_atomic_main_is_value_exact():
    main=frame(1_000_000_000);roof=frame(1_010_000_000);rear=frame(1_010_000_000)
    rear['points']=[[[4.,4.],[5.,4.],[5.,5.],[4.,5.]]]
    originals=copy.deepcopy((main,roof,rear))
    scene=original_scene(main,roof,rear)
    assert scene['points']==main['points']+roof['points']+rear['points']
    assert scene['points'][scene['supplemental_start_index']:]==roof['points']+rear['points']
    assert [r['role'] for r in scene['supplemental_frames']]==['roof_front','roof_rear']
    tracks=dict(source_stamp_ns=1_000_000_000,implementation_sha256=implementation_sha256())
    joined=pair_frame(dict(main,d_roof_source_frame=roof,d_rear_source_frame=rear),tracks)
    assert split_frame(joined)==(main,tracks)
    assert (main,roof,rear)==originals
    rear['status']['source_stamp_ns']+=1
    with pytest.raises(ValueError):original_scene(main,roof,rear)


def test_complete_rear_cars_are_distinct_observations_not_proximity_merged(monkeypatch):
    from edgenode_dynamic_overtake.shared_view import join_shared_surfaces
    from types import SimpleNamespace
    # The real join requires mapped native heading; same-body support is
    # bounded in both axes, so neighboring rear cars cannot fuse.
    first=observation(-8.,(0.,0.,0.));second=observation(-8.,(0.,3.8,0.))
    monkeypatch.setattr('edgenode_dynamic_overtake.view_tracker.nearest_native',lambda *args:(0.,0.,'native'))
    matcher=SimpleNamespace()
    assert join_shared_surfaces([first],[second],matcher,4.93,2.12)==[first,second]

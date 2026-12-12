import math
import numpy as np
import pytest
from edgenode_dynamic_tracking.kinematics import (
    ObstacleTracking,
    Observation,
    merge_exact_surface_observations,
    observations_from_frame,
)
from edgenode_dynamic_tracking.ego_history import EgoHistory

def observed(x,y,source_key=None):
    keys=() if source_key is None else (tuple(source_key),)
    return Observation((x,y),(((x-1,y-.5),(x+1,y-.5),(x+1,y+.5),(x-1,y+.5)),),source_object_keys=keys)

def test_moving_ego_transform_does_not_turn_a_static_world_object_into_a_moving_track():
    tracker=ObstacleTracking()
    for i in range(31):
        ego_x=i*.2;relative_x=40.-ego_x
        tracks=tracker.update(1_000_000_000+i*100_000_000,[observed(ego_x+relative_x,0.)])
    assert tracks[0].motion=='STATIC' and tracks[0].speed_mps<.01

def test_two_vehicle_ids_velocity_and_static_background_are_distinct():
    tracker=ObstacleTracking()
    for i in range(31):
        tracks=tracker.update(1_000_000_000+i*100_000_000,[observed(10+i*.2777778,0),observed(25+i*.4,3.5),observed(5,-3)])
    a,b,c=sorted(tracks,key=lambda t:t.identifier)
    assert a.motion==b.motion=='MOVING' and c.motion=='STATIC'
    assert a.speed_mps==pytest.approx(10/3.6,abs=.1) and b.speed_mps==pytest.approx(4.,abs=.1)
    assert all(np.linalg.eigvalsh(t.covariance).min()>=0 for t in tracks)

def test_occlusion_retains_id_but_does_not_renew_observed_time_and_expiration_is_bounded():
    tracker=ObstacleTracking(max_missed_s=1.2)
    for i in range(21):tracks=tracker.update(1_000_000_000+i*100_000_000,[observed(i*.28,0)])
    key=tracks[0].identifier;seen=tracks[0].observed_ns
    for i in range(21,26):tracks=tracker.update(1_000_000_000+i*100_000_000,[])
    assert tracks[0].identifier==key and tracks[0].observed_ns==seen
    tracks=tracker.update(3_600_000_000,[observed(26*.28,0)]);assert tracks[0].identifier==key
    assert tracker.update(4_900_000_000,[])==()

def test_duplicate_or_backward_source_cannot_refresh_a_track():
    tracker=ObstacleTracking();tracker.update(1_000_000_000,[observed(0,0)])
    for ns in (1_000_000_000,900_000_000):
        with pytest.raises(ValueError):tracker.update(ns,[observed(10,0)])
    assert tracker.tracks[1].frames==1 and tracker.tracks[1].observed_ns==1_000_000_000

def test_source_ego_interpolation_rejects_extrapolation_duplicates_and_relocation():
    h=EgoHistory();h.add(1_000_000_000,(0,0,math.radians(179)),2.)
    h.add(1_100_000_000,(.2,0,math.radians(-179)),4.)
    p,v=h.sample(1_050_000_000);assert p[0]==pytest.approx(.1) and abs(abs(p[2])-math.pi)<1e-9 and v==3.
    assert h.sample(900_000_000) is None and h.sample(1_200_000_000) is None
    assert not h.add(1_100_000_000,(20,0,0),20)
    assert h.add(1_200_000_000,(100,0,0),0.) and h.sample(1_050_000_000) is None

def test_source_ego_interpolation_honors_current_point_two_second_contract():
    h=EgoHistory(max_gap_s=.2)
    h.add(1_000_000_000,(0.,0.,0.),1.)
    h.add(1_210_000_000,(.21,0.,0.),1.)
    assert h.sample(1_100_000_000) is None

def test_component_membership_cannot_drop_a_collision_tile_silently():
    piece=[(-1.,-1.),(0.,-1.),(1.,-1.),(1.,0.),(1.,1.),(0.,1.),(-1.,1.),(-1.,0.)]
    frame=dict(points=piece+[(x+2,y) for x,y in piece],objects=[dict(center_xy=(1,0),footprint_indices=[0,1])])
    observations=observations_from_frame(frame)
    assert len(observations)==1
    assert observations[0].source_object_keys==((0,1),)
    frame['objects'][0]['footprint_indices']=[0]
    with pytest.raises(ValueError):observations_from_frame(frame)


def test_same_source_measured_surface_overlap_joins_raw_and_high_body_identity():
    raw_piece=[(-1.,-1.),(0.,-1.),(1.,-1.),(1.,0.),(1.,1.),(0.,1.),(-1.,1.),(-1.,0.)]
    high_piece=[(-.1,-.8),(.0,-.8),(.1,-.8),(.1,0.),(.1,.8),(.0,.8),(-.1,.8),(-.1,0.)]
    raw=observations_from_frame(dict(
        points=raw_piece,
        objects=[dict(center_xy=(0.,0.),footprint_indices=[0])]))
    high=observations_from_frame(dict(
        points=high_piece,
        objects=[dict(center_xy=(0.,0.),footprint_indices=[0])]),
        source='high_body')
    merged=merge_exact_surface_observations(raw,high)
    assert len(merged)==1
    assert merged[0].source_object_keys==((0,),)
    assert merged[0].source_high_body_keys==((0,),)

    separated=observations_from_frame(dict(
        points=[(x+10.,y) for x,y in high_piece],
        objects=[dict(center_xy=(10.,0.),footprint_indices=[0])]),
        source='high_body')
    assert len(merge_exact_surface_observations(raw,separated))==2

def test_lane_relative_velocity_and_future_covariance_use_measured_world_state():
    from edgenode_dynamic_tracking.tracker import TrafficTracker
    from edgenode_planning.lane_geometry import sample
    from edgenode_planning.dijkstra_planner import DijkstraPlanner
    tracker=TrafficTracker('/workspace/local_data/kcity_mgeo');points=DijkstraPlanner('/workspace/local_data/kcity_mgeo').links_by_id['A219BS010301']['points']
    for i in range(31):
        p,_=sample(points,30+i*.27777778);tracker.filter.update(1_000_000_000+i*100_000_000,[observed(*p[:2],source_key=(0,))])
    p,t=sample(points,20);rows=tracker.rows(4_000_000_000,((p[0],p[1],math.atan2(t[1],t[0])),5/3.6))
    assert len(rows)==1 and rows[0]['motion']=='MOVING' and rows[0]['lane']['link_id']=='A219BS010301'
    assert rows[0]['source_object_keys']==[[0]]
    assert rows[0]['relative_forward_mps']==pytest.approx(5/3.6,abs=.15)
    assert len(rows[0]['future'])==3 and rows[0]['observed_ns']==4_000_000_000
    assert rows[0]['future'][-1]['covariance_xy'][0][0]>rows[0]['future'][0]['covariance_xy'][0][0]


@pytest.mark.parametrize('moving_speed_kmh', [2.0, 5.0])
def test_partial_face_anchor_confirms_static_without_misclassifying_slow_vehicle(
    moving_speed_kmh,
):
    from edgenode_dynamic_tracking.tracker import TrafficTracker
    from edgenode_planning.lane_geometry import sample
    from edgenode_planning.dijkstra_planner import DijkstraPlanner

    points=DijkstraPlanner('/workspace/local_data/kcity_mgeo').links_by_id[
        'A219BS010301']['points']
    tracker=TrafficTracker(
        '/workspace/local_data/kcity_mgeo',
        hdmap_dir='/workspace/local_data/kcity_hdmap',
        measurement_std_m=.25,acceleration_std_mps2=1.5,max_missed_s=1.2)

    def surface(station,jitter):
        center,tangent=sample(points,station-2.25+jitter)
        normal=(-tangent[1],tangent[0])
        piece=[]
        for along,lateral in (
            (-.2,-.9),(0.,-.9),(.2,-.9),(.2,0.),
            (.2,.9),(0.,.9),(-.2,.9),(-.2,0.),
        ):
            piece.append((
                center[0]+along*tangent[0]+lateral*normal[0],
                center[1]+along*tangent[1]+lateral*normal[1]))
        return center,piece

    motions={1:[],2:[]}
    first_static=None
    for index in range(35):
        source_ns=1_000_000_000+index*100_000_000
        stationary=surface(70.,(0.,.25,-.12,.18,-.2)[index%5])
        moving=surface(90.+index*(moving_speed_kmh/3.6)*.1,0.)
        raw_points=stationary[1]+moving[1]
        frame={
            'status':{'source_stamp_ns':source_ns},
            'points':raw_points,
            'objects':[
                {'center_xy':stationary[0][:2],'footprint_indices':[0]},
                {'center_xy':moving[0][:2],'footprint_indices':[1]},
            ],
        }
        ego,tangent=sample(points,5.+index*(20./3.6)*.1)
        tracks=tracker.update(
            frame,(ego[0],ego[1],math.atan2(tangent[1],tangent[0])))
        for track in tracks:
            motions[track.identifier].append(track.motion)
            if track.identifier==1 and track.motion=='STATIC' and first_static is None:
                first_static=index

    assert first_static is not None and first_static<=22
    assert motions[1][-1]=='STATIC'
    assert 'STATIC' not in motions[2]
    assert motions[2][-1]=='MOVING'

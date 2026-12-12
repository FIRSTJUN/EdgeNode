"""Moving-body part ownership must preserve current solids and static history."""
from copy import deepcopy
import json
import pytest
from shapely.geometry import Point
from edgenode_dynamic_overtake.ancillary_surfaces import add_source_body_parts,BASIS
from edgenode_dynamic_overtake.scene_memory import SceneMemory
from edgenode_planning.lane_geometry import PolylineIndex


def piece(x,y,h=.08):
    return [(x-h,y-h),(x,y-h),(x+h,y-h),(x+h,y),(x+h,y+h),(x,y+h),(x-h,y+h),(x-h,y)]


def value(stamp=1_000_000_000):
    base=piece(8.,0.,.4);left=piece(10.7,.8);right=piece(10.7,-.8);wall=piece(10.7,3.5)
    track=dict(id=1,usable=True,missed=False,observed_ns=stamp,state_source_ns=stamp,motion='MOVING',road_motion_conditioned=True,source_footprints_raw=[base],center_xy=[10.,0.],heading_rad=0.,vehicle_length_model_m=5.,vehicle_width_model_m=2.,velocity_xy_mps=[2.,0.],covariance=[[.1,0.,0.,0.],[0.,.1,0.,0.],[0.,0.,.1,0.],[0.,0.,0.,.1]])
    return dict(ready=True,source_stamp_ns=stamp,tracker_session_id='source',tracks=[track],observation_scene=dict(source_ns=stamp,points=base+left+right+wall)),base,left,right,wall


def test_strict_unique_source_ownership_preserves_all_raw_points_and_kinematics():
    data,base,left,right,wall=value();original=deepcopy(data);result=add_source_body_parts(data);track=result['tracks'][0]
    assert result['observation_scene']==original['observation_scene']
    assert track['source_footprints_raw']==[base,left,right]
    assert track['base_source_footprints_raw']==[base]
    for key in ('center_xy','velocity_xy_mps','covariance','observed_ns','state_source_ns'):
        assert track[key]==original['tracks'][0][key]
    assert result['source_body_part_ownership']['basis']==BASIS
    assert all(x['strict_prior_containment']and x['prior_expansion_m']==0. for x in track['source_body_part_evidence'])


@pytest.mark.parametrize('collection',[list,tuple])
@pytest.mark.parametrize('polygon',[list,tuple])
def test_internal_tracker_collection_and_json_shapes_have_identical_source_ownership(collection,polygon):
    data,base,left,right,_=value();footprints=collection([polygon(base)])
    data['tracks'][0]['source_footprints_raw']=footprints;original=deepcopy(data)
    result=add_source_body_parts(data);track=result['tracks'][0]
    assert tuple(tuple(p)for p in track['source_footprints_raw'])==(tuple(base),tuple(left),tuple(right))
    assert footprints==collection([polygon(base)])
    assert result['observation_scene']==original['observation_scene']
    for key in ('center_xy','velocity_xy_mps','covariance','observed_ns','state_source_ns'):
        assert track[key]==original['tracks'][0][key]


def test_tagged_publisher_handles_actual_internal_tuple_after_json_payload_is_parsed():
    from types import SimpleNamespace
    from std_msgs.msg import String
    from edgenode_dynamic_overtake.tracking_node import TaggedPublisher
    data,base,left,right,_=value();footprints=(tuple(base),);messages=[]
    internal=SimpleNamespace(observation=SimpleNamespace(footprints=footprints))
    tracker=SimpleNamespace(process_modes={1:True},tracks={1:internal})
    pub=TaggedPublisher(SimpleNamespace(publish=messages.append),lambda:tracker,
                        lambda:data['observation_scene'],body_parts_enabled=True)
    pub.publish(String(data=json.dumps(data)))
    result=json.loads(messages[0].data)
    assert tuple(tuple(tuple(point)for point in p)for p in result['tracks'][0]['source_footprints_raw'])==(tuple(base),tuple(left),tuple(right))
    assert footprints==(tuple(base),)
    assert result['source_stamp_ns']==data['source_stamp_ns']and result['ready']


@pytest.mark.parametrize('change',[dict(usable=False),dict(missed=True),dict(motion='UNKNOWN'),dict(motion='STATIC'),dict(road_motion_conditioned=False),dict(observed_ns=900_000_000),dict(state_source_ns=900_000_000)])
def test_uncertain_stale_or_nonmoving_parent_cannot_own_new_fragments(change):
    data,base,*_=value();data['tracks'][0].update(change);add_source_body_parts(data)
    assert data['tracks'][0]['source_footprints_raw']==[base]


def test_ambiguous_or_straddling_or_large_fragments_stay_unassigned():
    data,base,*_=value();second=deepcopy(data['tracks'][0]);second['id']=2;data['tracks'].append(second);add_source_body_parts(data)
    assert all(t['source_footprints_raw']==[base]for t in data['tracks'])
    data,base,*_=value();outside=piece(10.7,.97);large=piece(10.,0.,.4);data['observation_scene']['points']=base+outside+large;add_source_body_parts(data)
    assert data['tracks'][0]['source_footprints_raw']==[base]


def test_real_physical_roof_epoch_is_recorded_and_bad_pair_is_rejected():
    data,base,left,*_=value();source=data['source_stamp_ns'];data['observation_scene'].update(points=base+left,supplemental_start_index=len(base),supplemental_frames=[dict(role='roof_front',source_ns=source+1_000_000,point_count=8)])
    result=add_source_body_parts(data);evidence=result['tracks'][0]['source_body_part_evidence'][0]
    assert evidence['tracking_source_ns']==source and evidence['physical_source_ns']==source+1_000_000 and evidence['physical_role']=='roof_front'
    data,base,left,*_=value();data['observation_scene'].update(points=base+left,supplemental_start_index=len(base),supplemental_frames=[dict(role='roof_front',source_ns=source+21_000_000,point_count=8)]);add_source_body_parts(data)
    assert data['tracks'][0]['source_footprints_raw']==[base]


def test_existing_confirmed_static_wall_survives_new_body_ownership_and_occlusion():
    provider={};memory=SceneMemory(lambda:provider);index=PolylineIndex([(0.,0.,0.),(80.,0.,0.)]);wall=piece(10.7,.8)
    for i in range(2):
        source=1_000_000_000+i*100_000_000
        provider=dict(ready=True,source_stamp_ns=source,observation_scene=dict(source_ns=source,points=wall),tracks=[])
        memory.update([wall],index,0.,1.,.1,pose=(0.,0.,0.),stamp=source,now=source/1e9)
    data,base,*_=value(1_200_000_000);provider=add_source_body_parts(data)
    memory.update([base,wall],index,0.,1.,.1,pose=(0.,0.,0.),stamp=1_200_000_000,now=1.2)
    provider=dict(ready=True,source_stamp_ns=1_300_000_000,observation_scene=dict(source_ns=1_300_000_000,points=[]),tracks=[])
    geometry=memory.update([],index,0.,1.,.1,pose=(0.,0.,0.),stamp=1_300_000_000,now=1.3)
    assert memory.static.tracks and memory.static.tracks[0]['confirmed']
    assert geometry.intersects(Point(10.7,.8))

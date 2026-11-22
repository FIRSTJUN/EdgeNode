import copy
import pytest
from edgenode_perception.apf_live_reference import observed_route_window


def message(length=70,y=0):return dict(frame_id='map',points=[[float(x),float(y)] for x in range(length+1)])


def test_three_lengths_no_mutation_and_no_extrapolation():
    local=message(20);global_path=message();saved=copy.deepcopy((local,global_path))
    for length in [30,40,50]:
        r=observed_route_window(local,global_path,[0,0,0],length)
        assert r['points'][0]==[0,0] and r['points'][-1]==[length,0]
        assert not r['extrapolated'] and r['road_approval']=='UNKNOWN'
    assert (local,global_path)==saved


def test_short_observed_route_never_extrapolates():
    with pytest.raises(ValueError,match='INSUFFICIENT_OBSERVED_GLOBAL_ROUTE_LENGTH'):observed_route_window(message(20),message(25),[0,0,0],30)


def test_frames_and_opposite_direction_rejected():
    wrong=message();wrong['frame_id']='base_link'
    with pytest.raises(ValueError,match='FRAME'):observed_route_window(message(20),wrong,[0,0,0],30)
    with pytest.raises(ValueError,match='HEADING'):observed_route_window(message(20),message(),[0,0,3.14],30)


def test_different_route_and_start_rejected():
    with pytest.raises(ValueError,match='LOCAL_GLOBAL_START'):observed_route_window(message(20,2),message(),[0,0,0],30)
    local=message(20);local['points'][-1][1]=2
    with pytest.raises(ValueError,match='LOCAL_GLOBAL_ROUTE'):observed_route_window(local,message(),[0,0,0],30)

"""속성 재사용이 원래 도형 바이트·기억·source 이력을 바꾸면 안 된다."""
import copy
import math
import numpy as np
import pytest
from edgenode_dynamic_overtake.static_memory import DStaticObservationMemory
from edgenode_dynamic_overtake.observation_properties import CachedObservationProperties
from edgenode_dynamic_overtake.geometry_bounds import bounds
from shapely.geometry import Polygon,LineString,Point,GeometryCollection,MultiPolygon
from shapely.ops import unary_union
from edgenode_planning.lane_geometry import PolylineIndex


def compare(old,new):
    assert old.stamp==new.stamp and old.sequence==new.sequence and old.debug==new.debug
    assert len(old.tracks)==len(new.tracks)
    for a,b in zip(old.tracks,new.tracks):
        assert {k:v for k,v in a.items()if k!='shape'}=={k:v for k,v in b.items()if k!='shape'}
        assert a['shape'].wkb==b['shape'].wkb
    assert old.geometry.wkb==new.geometry.wkb
    assert len(getattr(new,'_shape_properties',{}))<=len(new.tracks)


@pytest.mark.parametrize('yaw',[0.,.31,-1.57])
def test_noise_union_occlusion_and_behind_retirement_keep_exact_geometry_and_state(yaw):
    rng=np.random.default_rng(2026112299);old=DStaticObservationMemory();new=CachedObservationProperties()
    c,s=math.cos(yaw),math.sin(yaw)
    reference=[(202.+c*x,1490.+s*x,0.)for x in np.arange(0.,100.,1.)];index=PolylineIndex(reference)
    for frame in range(45):
        observed=[]
        for k in range(8):
            if (frame+k)%7==0:continue
            x=10.+k*4.+float(rng.uniform(-.02,.02));y=3.+k%2
            piece=[(x,y),(x+1.,y),(x+1.,y+.5),(x,y+.5)]
            observed.append([(202.+c*a-s*b,1490.+s*a+c*b)for a,b in piece])
        pose=(202.+c*frame,1490.+s*frame,yaw);kwargs=dict(pose=pose,stamp=10**9+frame*100_000_000,now=frame*.1)
        old.update(observed,index,float(frame),1.12,.1,**kwargs)
        new.update(observed,index,float(frame),1.12,.1,**kwargs);compare(old,new)


def test_missing_duplicate_frames_never_confirm_or_retire_and_new_clear_frames_match_original():
    old=DStaticObservationMemory();new=CachedObservationProperties();index=PolylineIndex([(0.,0.,0.),(100.,0.,0.)])
    piece=[(20.,2.),(21.,2.),(21.,3.),(20.,3.)]
    for stamp,observed,now in [(1_000_000_000,[piece],1.),(None,[],2.),(1_000_000_000,[],3.),
                               (1_100_000_000,[],3.1),(1_200_000_000,[],3.2),(1_300_000_000,[],3.3)]:
        for m in [old,new]:m.update(observed,index,0.,1.12,.1,pose=(0.,0.,0.),stamp=stamp,now=now)
        compare(old,new)
    assert not old.tracks and not new.tracks


def test_union_replacement_gets_new_properties_and_cache_does_not_grow_with_old_shapes():
    old=DStaticObservationMemory();new=CachedObservationProperties();index=PolylineIndex([(0.,0.,0.),(100.,0.,0.)])
    for frame in range(60):
        x=20.+.02*math.sin(frame);piece=[(x,2.),(x+1.,2.),(x+1.,3.),(x,3.)]
        for m in [old,new]:m.update([piece],index,0.,1.12,.1,pose=(0.,0.,0.),stamp=10**9+frame*10**8,now=frame*.1)
        compare(old,new)
    assert old.tracks[0]['confirmed'] and new.tracks[0]['confirmed']
    assert len(old.tracks[0]['recent_shapes'])==3
    assert old.tracks[0]['shape'].equals(
        unary_union(old.tracks[0]['recent_shapes']))
    assert new.tracks[0]['shape'].wkb==old.tracks[0]['shape'].wkb


@pytest.mark.parametrize('shape',[
    Polygon([(1.,2.),(4.,2.),(3.,7.)]),LineString([(-2.,3.),(5.,-6.)]),Point(4.,7.),
    GeometryCollection(),MultiPolygon([Polygon([(1.,2.),(4.,2.),(3.,7.)])]),
    GeometryCollection([Point(3.,4.),LineString([(-20.,30.),(50.,-60.)])])])
def test_direct_geos_extrema_keep_original_envelope_bounds_including_empty(shape):
    assert bounds(shape)==shape.bounds


def test_unchanged_confirmed_occluded_shape_reuses_properties_without_erasing_history():
    old=DStaticObservationMemory();new=CachedObservationProperties();index=PolylineIndex([(0.,0.,0.),(100.,0.,0.)])
    piece=[(20.,2.),(21.,2.),(21.,3.),(20.,3.)]
    for frame,observed in enumerate([[piece],[piece],[],[]]):
        for m in [old,new]:m.update(observed,index,0.,1.12,.1,pose=(0.,0.,0.),stamp=10**9+frame*10**8,now=frame*.1)
        compare(old,new)
    assert len(new.tracks)==1 and new.tracks[0]['confirmed']
    shape=new.tracks[0]['shape']
    assert id(shape) in new._shape_properties
    assert new._shape_properties[id(shape)][1]['center_xy']==(
        shape.centroid.x,shape.centroid.y)


def test_dense_prepared_occlusion_keeps_exact_reference_state_and_geometry():
    old=DStaticObservationMemory();new=CachedObservationProperties()
    index=PolylineIndex([(0.,0.,0.),(120.,0.,0.)])
    retained=[];current=[]
    for row in range(10):
        for column in range(20):
            x=4.+4.*column;y=8.+1.8*row
            retained.append([(x,y),(x+.6,y),(x+.6,y+.4),(x,y+.4)])
            current.append([(x,-y),(x+.6,-y),(x+.6,-y+.4),(x,-y+.4)])
    for memory in (old,new):
        memory.update(retained,index,0.,1.12,.1,pose=(0.,0.,0.),
            stamp=1_000_000_000,now=1.)
    compare(old,new)
    for memory in (old,new):
        memory.update(current,index,0.,1.12,.1,pose=(0.,0.,0.),
            stamp=1_100_000_000,now=1.1)
    compare(old,new)
    assert new.timing_ms['prepared_current_union'] is True

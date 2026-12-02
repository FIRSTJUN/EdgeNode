import numpy as np
import pickle
from concurrent.futures import Future,ProcessPoolExecutor
from multiprocessing import get_context
from types import SimpleNamespace
from shapely.geometry import Polygon
from edgenode_normal_experiment.observation_memory import NormalObservationMemory
from edgenode_dynamic_overtake.static_memory import DStaticObservationMemory
from edgenode_dynamic_overtake.scene_memory import (
    DrivableStaticHistoryFilter,SceneMemory,_select_static_history_wkb)
from edgenode_dynamic_overtake.preparation import initialize
from edgenode_planning.lane_geometry import PolylineIndex


def test_same_observation_memory_confirms_and_retains_every_solid_across_occlusion_and_retirement():
    reference=NormalObservationMemory();candidate=DStaticObservationMemory()
    index=PolylineIndex([(float(x),0.,0.)for x in range(100)])
    rng=np.random.default_rng(2026112073)
    for i in range(35):
        x=18.+.05*np.sin(i);observed=[]
        if i%6<4:observed.append([(x,1.),(x+2.,1.),(x+2.,2.),(x,2.)])
        if i<20:
            y=float(rng.uniform(4.,5.));observed.append([(25.,y),(27.,y),(27.,y+1.),(25.,y+1.)])
        kwargs=dict(pose=(float(i),0.,0.),stamp=1_000_000_000+i*100_000_000,now=i*.1)
        expected=reference.update(observed,index,float(i),1.12,.1,**kwargs)
        actual=candidate.update(observed,index,float(i),1.12,.1,**kwargs)
        assert reference.debug==candidate.debug
        assert len(reference.tracks)==len(candidate.tracks)
        assert actual.symmetric_difference(expected).area<1e-12
        for a,b in zip(reference.tracks,candidate.tracks):
            assert {k:v for k,v in a.items()if k!='shape'}=={k:v for k,v in b.items()if k!='shape'}
            assert a['shape'].symmetric_difference(b['shape']).area<1e-12


def test_static_shape_records_cross_the_spawn_worker_pickle_boundary():
    memory=DStaticObservationMemory();index=PolylineIndex([(0.,0.,0.),(100.,0.,0.)])
    memory.update([[(20.,1.),(22.,1.),(22.,2.),(20.,2.)]],index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=1_000_000_000,now=1.)
    restored=pickle.loads(pickle.dumps(tuple(dict(row)for row in memory.tracks)))
    assert len(restored)==len(memory.tracks)
    for actual,original in zip(restored,memory.tracks):
        assert actual['shape'].wkb==original['shape'].wkb


def _octagon(x,y):
    return [(x,y),(x+1.,y),(x+1.5,y+.5),(x+1.5,y+1.),
            (x+1.,y+1.5),(x,y+1.5),(x-.5,y+1.),(x-.5,y+.5)]


class _ImmediateAsyncHistoryFilter:
    BASIS='TEST_ASYNC_STATIC_HISTORY'
    async_enabled=True
    def __init__(self,selected):self.selected=tuple(selected)
    def submit_prepared(self,rows):
        future=Future();future.set_result(tuple(
            index for index in self.selected if index<len(rows)))
        return future


class _ControlledAsyncHistoryFilter:
    BASIS='TEST_CONTROLLED_ASYNC_STATIC_HISTORY'
    async_enabled=True
    def __init__(self):self.futures=[]
    def submit_prepared(self,rows):
        future=Future();self.futures.append(future);return future


def test_drivable_history_filter_shares_integrated_geometry_queue():
    class Shared:
        def __init__(self):self.submissions=[];self.shutdown_calls=[]
        def submit(self,*values):
            self.submissions.append(values);future=Future();future.set_result(())
            return future
        def shutdown(self,**kwargs):self.shutdown_calls.append(kwargs)
    road=Polygon(((0.,-4.),(100.,-4.),(100.,4.),(0.,4.)))
    executor=Shared();history=DrivableStaticHistoryFilter(road,.6)
    history.start_async(executor);history.close()
    assert len(executor.submissions)==1 and executor.shutdown_calls==[]


def test_integrated_geometry_worker_initializes_static_history_predicate():
    road=Polygon(((0.,-4.),(100.,-4.),(100.,4.),(0.,4.)))
    inside=Polygon(((20.,0.),(21.,0.),(21.,1.),(20.,1.)))
    outside=Polygon(((20.,20.),(21.,20.),(21.,21.),(20.,21.)))
    executor=ProcessPoolExecutor(max_workers=1,mp_context=get_context('spawn'),
        initializer=initialize,initargs=(SimpleNamespace(),(),road.wkb))
    try:
        assert executor.submit(_select_static_history_wkb,
            (inside.wkb,outside.wkb)).result(timeout=10.)==(0,)
    finally:executor.shutdown(wait=True,cancel_futures=True)


def test_async_history_keeps_pending_raw_until_worker_result_is_committed():
    source={'value':None};piece=_octagon(20.,1.)
    memory=SceneMemory(lambda:source['value'],
        cached_observation_properties=True,
        static_history_filter=_ImmediateAsyncHistoryFilter((0,)))
    index=PolylineIndex([(0.,0.,0.),(100.,0.,0.)])
    source['value']=dict(source_stamp_ns=1,tracker_session_id='session',
        tracks=[],observation_scene=dict(source_ns=1,points=list(piece)))
    memory.update((piece,),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=1,now=0.)
    assert memory.static.tracks==[]
    assert len(memory._pending_static_rows)==1
    assert memory.tree.query(Polygon(piece))

    source['value']=dict(source_stamp_ns=2,tracker_session_id='session',
        tracks=[],observation_scene=dict(source_ns=2,points=[]))
    memory.update((),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=2,now=.1)
    assert len(memory.static.tracks)==1
    assert memory._static_history_last_completed_source==1
    assert memory._pending_static_rows=={}
    assert memory.tree.query(Polygon(piece))
    assert memory.timing_ms['static_async_result']['applied'] is True


def test_async_history_bounds_pending_to_inflight_and_latest_sources():
    source={'value':None};history=_ControlledAsyncHistoryFilter()
    memory=SceneMemory(lambda:source['value'],
        cached_observation_properties=True,
        static_history_filter=history)
    index=PolylineIndex([(0.,0.,0.),(100.,0.,0.)])
    pieces=(_octagon(20.,1.),_octagon(40.,1.),_octagon(60.,1.))
    for stamp,piece in enumerate(pieces,1):
        source['value']=dict(source_stamp_ns=stamp,
            tracker_session_id='session',tracks=[],
            observation_scene=dict(source_ns=stamp,points=list(piece)))
        memory.update((piece,),index,0.,1.12,.1,
            pose=(0.,0.,0.),stamp=stamp,now=stamp/10.)
    pending_sources={row[0] for row in memory._pending_static_rows.values()}
    assert pending_sources=={1,3}
    assert len(memory._pending_static_rows)==2
    assert len(history.futures)==1

    history.futures[0].set_result((0,))
    source['value']=dict(source_stamp_ns=4,tracker_session_id='session',
        tracks=[],observation_scene=dict(source_ns=4,points=[]))
    memory.update((),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=4,now=.4)
    assert len(memory.static.tracks)==1
    assert memory._static_history_last_completed_source==1
    assert memory._pending_static_rows=={}
    assert len(history.futures)==2


def test_drivable_history_filter_keeps_latest_raw_safety_but_not_offroad_history():
    source={'value':None}
    road=Polygon(((0.,-4.),(100.,-4.),(100.,4.),(0.,4.)))
    memory=SceneMemory(lambda:source['value'],
        cached_observation_properties=True,
        static_history_filter=DrivableStaticHistoryFilter(road,.6))
    index=PolylineIndex([(0.,0.,0.),(100.,0.,0.)])
    piece=_octagon(20.,20.)
    source['value']=dict(source_stamp_ns=1,tracker_session_id='session',
        tracks=[],observation_scene=dict(source_ns=1,points=list(piece)))
    memory.update((piece,),index,0.,1.12,.1,pose=(0.,0.,0.),stamp=1,now=0.)
    assert memory.static.tracks==[]
    assert not memory.geometry.is_empty
    assert memory.tree.query(Polygon(piece))
    assert memory.debug['static_history_filter']==dict(
        basis='D_DRIVABLE_STATIC_HISTORY_V1',current_unowned_raw=1,
        current_drivable_raw=0,
        admitted_to_static_history=0,current_raw_collision_preserved=True,
        c3_physical_hard_gate_preserved=True,
        mapped_physical_face_clear_retired=0,
        tracked_vehicle_history_unchanged=True)

    source['value']=dict(source_stamp_ns=2,tracker_session_id='session',
        tracks=[],observation_scene=dict(source_ns=2,points=[]))
    memory.update((),index,0.,1.12,.1,pose=(0.,0.,0.),stamp=2,now=.1)
    assert memory.geometry.is_empty


def test_drivable_history_filter_retains_onroad_occlusion_and_reuses_exact_parts():
    source={'value':None}
    road=Polygon(((0.,-4.),(100.,-4.),(100.,4.),(0.,4.)))
    memory=SceneMemory(lambda:source['value'],
        cached_observation_properties=True,
        static_history_filter=DrivableStaticHistoryFilter(road,.6))
    index=PolylineIndex([(0.,0.,0.),(100.,0.,0.)])
    piece=_octagon(20.,1.)
    source['value']=dict(source_stamp_ns=1,tracker_session_id='session',
        tracks=[],observation_scene=dict(source_ns=1,points=list(piece)))
    memory.update((piece,),index,0.,1.12,.1,pose=(0.,0.,0.),stamp=1,now=0.)
    shape=memory.static.tracks[0]['shape']
    cached=memory._collision_parts[id(shape)][1]

    source['value']=dict(source_stamp_ns=2,tracker_session_id='session',
        tracks=[],observation_scene=dict(source_ns=2,points=[]))
    memory.update((),index,0.,1.12,.1,pose=(0.,0.,0.),stamp=2,now=.1)
    assert memory.static.tracks[0]['shape'] is shape
    assert memory._collision_parts[id(shape)][1] is cached
    assert tuple(part.wkb for part in cached)==tuple(
        part.wkb for part in memory.geometry.geoms)


def test_same_source_reuses_exact_collision_index_only_for_immutable_geometry():
    source={'value':None}
    memory=SceneMemory(lambda:source['value'],
        cached_observation_properties=True)
    index=PolylineIndex([(0.,0.,0.),(100.,0.,0.)])
    piece=_octagon(20.,1.)
    source['value']=dict(source_stamp_ns=1,tracker_session_id='session',
        tracks=[],observation_scene=dict(source_ns=1,points=list(piece)))
    first=memory.update((piece,),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=1,now=0.)
    first_tree=memory.tree

    duplicate=memory.update(([tuple(point) for point in piece],),index,2.,1.12,.1,
        pose=(2.,0.,0.),stamp=1,now=.05)
    assert duplicate is first and memory.tree is first_tree
    assert memory.timing_ms['same_source_collision_reused'] is True
    assert memory.debug['pose_retirement_deferred_conservatively'] is True

    # A same-stamp auxiliary/raw change is still current collision evidence.
    # It must rebuild rather than inherit the previous source index.
    changed=_octagon(40.,1.)
    rebuilt=memory.update((changed,),index,2.,1.12,.1,
        pose=(2.,0.,0.),stamp=1,now=.06)
    assert memory.tree is not first_tree
    assert not memory.timing_ms.get('same_source_collision_reused',False)
    assert rebuilt.intersects(Polygon(changed).centroid)


def test_same_source_missed_track_recomputes_time_dependent_collision_shape():
    source={'value':None}
    memory=SceneMemory(lambda:source['value'],
        cached_observation_properties=True)
    index=PolylineIndex([(0.,0.,0.),(100.,0.,0.)])
    piece=_octagon(20.,0.)
    track=dict(id=7,observed_ns=1,state_source_ns=0,
        source_footprints_raw=[piece],missed=True,motion='UNKNOWN',
        center_xy=(20.5,.5),velocity_xy_mps=(1.,0.),heading_rad=0.,
        covariance=np.diag((.01,.01,.01,.01)).tolist(),
        vehicle_length_model_m=4.93,vehicle_width_model_m=2.12,
        road_motion_conditioned=False,velocity_valid=False,usable=False)
    source['value']=dict(source_stamp_ns=1,tracker_session_id='session',
        tracks=[track],observation_scene=dict(source_ns=1,points=list(piece)))
    memory.update((piece,),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=1,now=1.)
    first_tree=memory.tree
    memory.update((piece,),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=1,now=1.1)
    assert memory.tree is not first_tree
    assert not memory.timing_ms.get('same_source_collision_reused',False)


def test_never_classified_short_miss_retains_exact_raw_not_passenger_prior():
    source={'value':None}
    memory=SceneMemory(lambda:source['value'],
        cached_observation_properties=True)
    index=PolylineIndex([(0.,0.,0.),(100.,0.,0.)])
    piece=[(20.,2.),(20.4,2.),(20.55,2.15),(20.55,2.4),
        (20.4,2.55),(20.,2.55),(19.85,2.4),(19.85,2.15)]
    first=1_000_000_000
    base=dict(id=7,observed_ns=first,state_source_ns=first,
        source_footprints_raw=[piece],missed=False,motion='UNKNOWN',
        center_xy=(20.2,2.2),velocity_xy_mps=(0.,0.),heading_rad=0.,
        covariance=np.diag((.04,.04,9.,9.)).tolist(),
        vehicle_length_model_m=4.93,vehicle_width_model_m=2.12,
        road_motion_conditioned=False,velocity_valid=False,usable=False,
        age_s=0.,frames=1)
    source['value']=dict(source_stamp_ns=first,tracker_session_id='session',
        tracks=[base],observation_scene=dict(source_ns=first,
            points=list(piece)))
    memory.update((piece,),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=first,now=1.)
    measured=memory.vehicles[('session',7)]['shape']
    assert memory.vehicles[('session',7)][
        'unclassified_raw_collision_only'] is True

    second=first+100_000_000
    missed=dict(base,missed=True,state_source_ns=second,age_s=.1)
    source['value']=dict(source_stamp_ns=second,tracker_session_id='session',
        tracks=[missed],observation_scene=dict(source_ns=second,points=[]))
    memory.update((),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=second,now=1.1)
    retained=memory.vehicles[('session',7)]
    assert retained['unclassified_raw_collision_only'] is True
    assert retained['shape'] is measured
    assert np.allclose(retained['shape'].bounds,(19.75,1.9,20.65,2.65))


def test_first_seen_unclassified_short_miss_uses_carried_exact_raw():
    source={'value':None}
    memory=SceneMemory(lambda:source['value'],
        cached_observation_properties=True)
    index=PolylineIndex([(0.,0.,0.),(100.,0.,0.)])
    piece=[(20.,2.),(20.4,2.),(20.55,2.15),(20.55,2.4),
        (20.4,2.55),(20.,2.55),(19.85,2.4),(19.85,2.15)]
    observed=1_000_000_000
    source_stamp=observed+50_000_000
    missed=dict(id=7,observed_ns=observed,state_source_ns=source_stamp,
        source_footprints_raw=[piece],missed=True,motion='UNKNOWN',
        center_xy=(20.2,2.2),velocity_xy_mps=(0.,0.),heading_rad=0.,
        covariance=np.diag((.04,.04,9.,9.)).tolist(),
        vehicle_length_model_m=4.93,vehicle_width_model_m=2.12,
        road_motion_conditioned=False,velocity_valid=False,usable=False,
        age_s=.05,frames=1)
    source['value']=dict(source_stamp_ns=source_stamp,
        tracker_session_id='session',tracks=[missed],
        observation_scene=dict(source_ns=source_stamp,points=[]))
    memory.update((),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=source_stamp,now=1.05)
    retained=memory.vehicles[('session',7)]
    assert retained['unclassified_raw_collision_only'] is True
    assert np.allclose(retained['shape'].bounds,(19.75,1.9,20.65,2.65))


def test_stale_derived_vehicle_cannot_reenter_collision_memory_but_current_raw_remains():
    source={'value':None}
    memory=SceneMemory(lambda:source['value'],
        cached_observation_properties=True)
    index=PolylineIndex([(0.,0.,0.),(100.,0.,0.)])
    vehicle=_octagon(20.,0.)
    first=1_000_000_000
    track=dict(id=7,observed_ns=first,state_source_ns=first,
        source_footprints_raw=[vehicle],missed=False,motion='UNKNOWN')
    source['value']=dict(source_stamp_ns=first,
        tracker_session_id='session',tracks=[track],
        observation_scene=dict(source_ns=first,points=list(vehicle)))
    memory.update((vehicle,),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=first,now=1.)
    assert ('session',7) in memory.vehicles

    boundary=first+600_000_000
    source['value']=dict(source_stamp_ns=boundary,
        tracker_session_id='session',tracks=[dict(track,
            state_source_ns=boundary)],
        observation_scene=dict(source_ns=boundary,points=[]))
    memory.update((),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=boundary,now=1.6)
    assert ('session',7) in memory.vehicles

    expired=boundary+1
    current_raw=_octagon(40.,0.)
    source['value']=dict(source_stamp_ns=expired,
        tracker_session_id='session',tracks=[dict(track,
            state_source_ns=expired)],
        observation_scene=dict(source_ns=expired,points=[]))
    geometry=memory.update((current_raw,),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=expired,now=1.7)
    assert ('session',7) not in memory.vehicles
    assert memory.debug['stale_vehicle_tracks_retired']==[7]
    assert not geometry.intersects(Polygon(vehicle).centroid)
    assert geometry.intersects(Polygon(current_raw).centroid)


def test_intrinsic_tracker_age_expires_record_when_source_delta_is_smaller():
    source={'value':None}
    memory=SceneMemory(lambda:source['value'],
        cached_observation_properties=True)
    index=PolylineIndex([(0.,0.,0.),(100.,0.,0.)])
    vehicle=_octagon(20.,0.);observed=1_000_000_000
    first_source=observed+300_000_000
    track=dict(id=7,observed_ns=observed,state_source_ns=first_source,
        source_footprints_raw=[vehicle],missed=True,motion='UNKNOWN',
        center_xy=(20.,0.),velocity_xy_mps=(0.,0.),heading_rad=0.,
        covariance=np.diag((.04,.04,9.,9.)).tolist(),
        vehicle_length_model_m=4.93,vehicle_width_model_m=2.12,
        road_motion_conditioned=False,velocity_valid=False,usable=False,
        age_s=.59,frames=1)
    source['value']=dict(source_stamp_ns=first_source,
        tracker_session_id='session',tracks=[track],
        observation_scene=dict(source_ns=first_source,points=[]))
    memory.update((),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=first_source,now=1.)
    assert ('session',7) in memory.vehicles

    expired=first_source+20_000_000
    source['value']=dict(source_stamp_ns=expired,
        tracker_session_id='session',tracks=[dict(track,
            state_source_ns=expired,age_s=.61)],
        observation_scene=dict(source_ns=expired,points=[]))
    geometry=memory.update((),index,0.,1.12,.1,
        pose=(0.,0.,0.),stamp=expired,now=1.02)
    assert ('session',7) not in memory.vehicles
    assert memory.debug['stale_vehicle_tracks_retired']==[7]
    assert not geometry.intersects(Polygon(vehicle).centroid)

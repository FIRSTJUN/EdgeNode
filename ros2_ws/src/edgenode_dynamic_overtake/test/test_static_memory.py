import numpy as np
import pickle
from edgenode_normal_experiment.observation_memory import NormalObservationMemory
from edgenode_dynamic_overtake.static_memory import DStaticObservationMemory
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

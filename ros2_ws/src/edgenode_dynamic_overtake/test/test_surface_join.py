import numpy as np
from edgenode_dynamic_tracking.kinematics import Observation
from edgenode_dynamic_overtake.shared_view import join_shared_surfaces as reference
from edgenode_dynamic_overtake.surface_join import join_shared_surfaces as optimized


def box(x,y,length,width):
    return Observation((x,y),[[(x-length/2,y-width/2),(x+length/2,y-width/2),
        (x+length/2,y+width/2),(x-length/2,y+width/2)]])


def test_optimized_join_matches_reference_for_ambiguous_overlaps_and_neighboring_cars(monkeypatch):
    monkeypatch.setattr('edgenode_dynamic_overtake.view_tracker.nearest_native',lambda *a:(0.,0.,'native'))
    rng=np.random.default_rng(2026112070)
    for _ in range(150):
        main=[box(*rng.uniform((-10,-5,.05,.05),(10,5,5,2.2))) for i in range(6)]
        roof=[box(*rng.uniform((-10,-5,.05,.05),(10,5,5,2.2))) for i in range(6)]
        assert optimized(main,roof,None,4.93,2.12)==reference(main,roof,None,4.93,2.12)
    main=[box(0,0,2,2),box(1.9,0,2,2)]
    for roof in ([box(.95,0,2,2)],[box(0,0,2,2),box(0,3.8,2,2)],[]):
        assert optimized(main,roof,None,4.93,2.12)==reference(main,roof,None,4.93,2.12)


def test_disjoint_solid_does_not_require_a_native_map_lookup(monkeypatch):
    def forbidden(*args):raise AssertionError('Disjoint surfaces cannot be the same measured surface')
    monkeypatch.setattr('edgenode_dynamic_overtake.view_tracker.nearest_native',forbidden)
    first,second=box(0,0,2,2),box(30,0,2,2)
    assert optimized([first],[second],None,4.93,2.12)==[first,second]


def test_indexed_join_matches_reference_for_large_sparse_scene(monkeypatch):
    monkeypatch.setattr('edgenode_dynamic_overtake.view_tracker.nearest_native',
                        lambda *a:(0.,0.,'native'))
    main=[box(float(x),float(y),2.,1.)
          for x in range(-40,41,4) for y in range(-20,21,4)]
    roof=[box(float(x)+.1,float(y)+.1,2.,1.)
          for x in range(-40,41,8) for y in range(-20,21,8)]
    assert optimized(main,roof,None,4.93,2.12)==reference(
        main,roof,None,4.93,2.12)


def test_degenerate_surface_keeps_reference_full_comparison(monkeypatch):
    monkeypatch.setattr('edgenode_dynamic_overtake.view_tracker.nearest_native',
                        lambda *a:(0.,0.,'native'))
    line=Observation((0.,0.),[[(0.,0.),(1.,0.),(2.,0.),(3.,0.)]])
    solid=box(20.,0.,2.,1.)
    assert optimized([line],[solid],None,4.93,2.12)==reference(
        [line],[solid],None,4.93,2.12)

"""Compare complete outputs with preserved corner/tie/projection arithmetic."""
import json
from pathlib import Path
import pytest
from edgenode_dynamic_overtake.fixed_path_work import control_local_path,prepare,polyline_index
from edgenode_planning.lattice_path import control_local_path as original
from edgenode_planning.local_path_planner import LocalPathPlanner
from edgenode_planning.lane_geometry import PolylineIndex


def routes():
    actual=json.loads((Path(__file__).parent/'data/d100-r27-correlated-current-state.json').read_text())['points']
    return [((0.,0.,0.),(0.,0.,5.),(10.,0.,2.),(10.,10.,4.)),
            ((0.,0.,0.),(10.,10.,1.),(0.,10.,2.),(10.,0.,3.),(0.,0.,4.)),
            tuple(tuple(p)for p in actual)]


@pytest.mark.parametrize('route',routes())
@pytest.mark.parametrize('horizon',[.7,20.,1000.])
def test_full_control_window_and_polyline_projection_match_original(route,horizon):
    for p in route[::max(1,len(route)//9)]:
        for dx,dy in [(0.,0.),(.03,.15),(-.15,.03)]:
            pose=(p[0]+dx,p[1]+dy,.4)
            try: expected=original(route,pose,horizon)
            except ValueError:
                with pytest.raises(ValueError):control_local_path(route,pose,horizon)
                with pytest.raises(ValueError):control_local_path(prepare(route),pose,horizon)
            else:
                assert control_local_path(route,pose,horizon)==expected
                assert control_local_path(prepare(route),pose,horizon)==expected
            i=polyline_index(route);old=PolylineIndex(route)
            assert i.project(pose[:2])==old.project(pose[:2]) and i.lengths==old.lengths


def test_mutable_and_nested_mutable_coordinates_are_revalidated_after_changes():
    for route in [[[0.,0.,0.],[20.,0.,1.],[40.,0.,2.]],([0.,0.,0.],[20.,0.,1.],[40.,0.,2.])]:
        assert control_local_path(route,(1.,0.,0.))==original(route,(1.,0.,0.))
        route[1][1]=4.
        assert control_local_path(route,(1.,0.,0.))==original(route,(1.,0.,0.))
        assert polyline_index(route).project((5.,1.))==PolylineIndex(route).project((5.,1.))


def test_eviction_and_route_replacement_cannot_reuse_an_old_geometry():
    for repeat in range(3):
        for offset in range(20):
            route=tuple((float(x),float(offset),float(x)/10)for x in range(50))
            assert control_local_path(route,(10.,offset+.1,0.))==original(route,(10.,offset+.1,0.))


@pytest.mark.parametrize('route',[(),((0.,0.,0.),),((True,0.,0.),(2.,0.,0.)),((0.,0.,0.),(float('nan'),1.,0.))])
def test_invalid_or_short_path_has_original_failure(route):
    with pytest.raises(ValueError):original(route,(0.,0.,0.))
    with pytest.raises(ValueError):control_local_path(route,(0.,0.,0.))

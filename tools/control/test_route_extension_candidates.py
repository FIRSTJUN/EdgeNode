"""Directed map-only route reviews; never initialize ROS or write parameters."""
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

spec=importlib.util.spec_from_file_location('route_extension_candidates',Path(__file__).with_name('route_extension_candidates.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def test_length_is_xy_geometry_not_declared_cost_or_altitude():
    assert m.length([[0,0,0],[3,4,100]]) == 5


@pytest.mark.parametrize('bad', ['direction','gap'])
def test_audit_rejects_disconnected_directed_or_geometric_links(bad):
    links={'AB':dict(from_node_idx='A',to_node_idx='B',points=[[0,0,0],[10,0,0]]),
           'BC':dict(from_node_idx='B',to_node_idx='C',points=[[10,0,0],[20,0,0]])}
    if bad=='direction':links['BC']['from_node_idx']='X'
    else:links['BC']['points'][0][0]=11
    planner=SimpleNamespace(links_by_id=links,nodes_by_id={'C':dict(point=[20,0,0])})
    route=dict(link_ids=['AB','BC'],points=[[0,0,0],[10,0,0],[20,0,0]],
               goal_node_id='C',total_cost_m=99)
    with pytest.raises(ValueError):m.audit(planner,route)


def test_analyze_preserves_existing_prefix_goal_and_only_writes_new_artifacts(tmp_path):
    from edgenode_planning.dijkstra_planner import DijkstraPlanner
    coords={'A':[0,0,0],'B':[100,0,0],'C':[100,100,0],'D':[300,100,0],
            'E':[300,300,0],'F':[500,300,0]}
    nodes=[dict(idx=k,point=v) for k,v in coords.items()]
    # Densely sample edges so the turn and straight classification is meaningful.
    links=[]
    for a,b in zip('ABCDE','BCDEF'):
        p,q=coords[a],coords[b]
        count=int(m.length([p,q])/10)
        pts=[[p[i]+(q[i]-p[i])*t/count for i in range(3)] for t in range(count+1)]
        links.append(dict(idx=a+b,from_node_idx=a,to_node_idx=b,points=pts,link_length=m.length(pts)))
    mapdir=tmp_path/'map';mapdir.mkdir()
    (mapdir/'node_set.json').write_text(json.dumps(nodes));(mapdir/'link_set.json').write_text(json.dumps(links))
    original=DijkstraPlanner(mapdir).plan('AB','B')
    saved=dict(parameters=dict(goal_node_id='B',route_node_ids=[],enable_drive=False),
               points=original['points'],current_link='BC',vehicle_xyz=[100,0,0],frame_id='map')
    snap=tmp_path/'snapshot.json';snap.write_text(json.dumps(saved));before=snap.read_bytes()
    m.analyze(snap,mapdir,tmp_path/'result')
    result=json.loads((tmp_path/'result/candidates.json').read_text())
    assert snap.read_bytes()==before
    assert result['current']['length_m']==100
    assert result['current']['end_node_error_m']==0
    assert result['candidates']
    for candidate in result['candidates']:
        assert candidate['preserves_old_prefix']
        assert candidate['link_ids'][0]=='AB' and candidate['link_ids'][1]=='BC'
        assert candidate['length_m']==pytest.approx(100+candidate['extension_length_m'])
        assert candidate['original_start_waypoints'][0]=='B'
        assert len(candidate['link_ids'])==len(set(candidate['link_ids']))
    with pytest.raises(FileExistsError):m.analyze(snap,mapdir,tmp_path/'result')

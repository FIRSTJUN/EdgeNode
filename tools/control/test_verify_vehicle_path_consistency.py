"""Identification must distinguish informative motion from unidentifiable limits."""
import math
import pytest
from verify_vehicle_path_consistency import fit,joins,point_distance,angle_delta,expiry_stop


def test_known_linear_command_conversion_is_identified_with_offset():
    x=[-.7,-.3,0.,.3,.7];result=fit(x,[35*v+.02 for v in x])
    assert result['degrees_per_command']==pytest.approx(35.)
    assert result['offset_deg']==pytest.approx(.02)
    assert result['rmse_deg']<1e-12


def test_constant_saturated_command_cannot_identify_full_scale_response():
    assert fit([.7]*100,[24.5]*100) is None
    assert fit([0.,1.],[0.,35.]) is None


def test_link_gap_and_tangent_discontinuity_are_separate():
    links={'a':{'points':[[0.,0.],[1.,0.]]},'b':{'points':[[1.,0.],[1.,1.]]}}
    result=joins(links,['a','b'])[0]
    assert result['gap_m']==0.
    assert result['tangent_step_deg']==pytest.approx(90.)
    links['b']['points'][0]=[2.,0.]
    assert joins(links,['a','b'])[0]['gap_m']==1.


def test_vertex_distance_uses_segment_projection_not_nearest_vertex():
    assert point_distance([5.,.1],[[0.,0.],[10.,0.]])==pytest.approx(.1)
    assert math.degrees(angle_delta(math.radians(179),math.radians(-179)))==pytest.approx(2.)


def test_no_recorded_stop_does_not_claim_braking_success():
    assert expiry_stop([]) is None


def test_offline_detour_preserves_map_and_waypoint_and_rejects_unreachable(tmp_path):
    import json
    from verify_vehicle_path_consistency import route_candidates
    nodes=[{'idx':k} for k in ['n0','n1','A119BS010245','A119BS010208']]
    def link(idx,a,b,points,cost):return dict(idx=idx,from_node_idx=a,to_node_idx=b,points=points,link_length=cost)
    links=[link('A219BS010380','n0','n1',[[0.,0.,0.],[10.,0.,0.]],10.),
        link('A219BS010649','n1','A119BS010245',[[10.,0.,0.],[20.,0.,0.]],10.),
        link('A219BS010655','n1','A119BS010245',[[10.,0.,0.],[15.,2.,0.],[20.,0.,0.]],12.),
        link('tail','A119BS010245','A119BS010208',[[20.,0.,0.],[30.,0.,0.]],10.)]
    (tmp_path/'node_set.json').write_text(json.dumps(nodes))
    source=json.dumps(links);(tmp_path/'link_set.json').write_text(source)
    reports=route_candidates(tmp_path,.16)
    assert 'A219BS010649' in reports[0]['link_ids']
    assert 'A219BS010649' not in reports[1]['link_ids']
    assert reports[1]['link_ids'][-1]=='tail'
    assert reports[2]['status']=='UNREACHABLE'
    assert (tmp_path/'link_set.json').read_text()==source

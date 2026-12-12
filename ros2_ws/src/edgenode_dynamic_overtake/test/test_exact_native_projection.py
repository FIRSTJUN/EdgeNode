from types import SimpleNamespace
import math
import numpy as np
import pytest
from edgenode_planning.map_matcher import closest_point_on_link,MapMatcher
from edgenode_dynamic_tracking.vehicle_observation import nearest_native as reference_nearest
from edgenode_dynamic_overtake.exact_native_projection import ExactSegmentProjection,enable,nearest_native


@pytest.mark.parametrize('scale',[1.,1e6])
def test_scalar_oracle_for_curves_degenerate_segments_and_near_ties(scale):
    rng=np.random.default_rng(2026112206);projector=ExactSegmentProjection()
    for _ in range(45):
        points=(rng.normal(size=(60,2)).cumsum(axis=0)+scale).tolist()
        points[8]=points[7].copy()
        link=dict(points=points)
        for point in rng.normal(size=(12,2))*12+scale:
            assert projector.closest(*point,link)==closest_point_on_link(*point,link)
    tied=dict(points=[[0.,0.],[1.,0.],[1.,1.]])
    assert projector.closest(.5,.5,tied)==closest_point_on_link(.5,.5,tied)==(.5,0.)


def test_cache_detects_in_place_map_mutation_and_preserves_unsupported_fallback():
    projector=ExactSegmentProjection();link=dict(points=[[0.,0.],[1.,0.],[2.,0.]])
    assert projector.closest(1.,1.,link)==closest_point_on_link(1.,1.,link)
    link['points'][1][1]=2.
    assert projector.closest(1.,1.,link)==closest_point_on_link(1.,1.,link)
    for points in [[],[[1.,1.]],[[1e8,0.],[1e8+2.,3.]],
                   np.asarray([[0.,0.],[1.,2.]],dtype=np.float32),[[math.inf,0.],[1.,2.]]]:
        link=dict(points=points)
        assert projector.closest(.3,.8,link)==closest_point_on_link(.3,.8,link)


def test_default_and_opt_in_keep_native_link_tie_and_original_matcher_method():
    links=[dict(idx=k,points=[[0.,0.],[10.,0.]],_bbox=(0.,10.,0.,0.))for k in ['z','a']]
    matcher=SimpleNamespace(links=links,bbox_candidate=lambda *args:True)
    assert nearest_native(matcher,(3.,1.))==reference_nearest(matcher,(3.,1.))
    enable(matcher)
    assert nearest_native(matcher,(3.,1.))==reference_nearest(matcher,(3.,1.))==(1.,0.,'a')
    assert not hasattr(MapMatcher,'_d_exact_native_projection')

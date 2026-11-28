from types import SimpleNamespace

from edgenode_dynamic_overtake.dynamic_rollout import CertifiedPathCorridor
from edgenode_dynamic_overtake.geometry_ops import inflate
from edgenode_planning.avoidance_geometry import polygon_bounds, swept_body
from edgenode_planning.vehicle_geometry import sonata_geometry


class Owner:
    def __init__(self):
        self.body = sonata_geometry()
        self.config = SimpleNamespace(tracking_limit_m=.15)
        self._planning_tracking_reserve = 0.
        self.context = object()

    def _geometry_context(self):
        return self.context

    def _inflate(self, points, margin):
        return inflate(points, margin)

    def _fixed_body_geometry(self, first, second):
        shape = swept_body(self.body, first, second)
        bounds = polygon_bounds(shape)
        axle = (min(first[0], second[0]), max(first[0], second[0]),
                min(first[1], second[1]), max(first[1], second[1]))
        return shape, bounds, axle, 0.


def test_certified_corridor_only_accepts_exactly_covered_sweeps_and_context():
    owner = Owner()
    path = [(float(x), 0., 0.) for x in range(21)]
    certificate = CertifiedPathCorridor(owner, path)
    inside = owner._fixed_body_geometry((2., .1, 0.), (3., .1, 0.))
    outside = owner._fixed_body_geometry((2., .3, 0.), (3., .3, 0.))
    assert certificate.covers(owner, inside)
    assert not certificate.covers(owner, outside)
    owner.context = object()
    assert not certificate.covers(owner, inside)
    diagnostics = certificate.diagnostics()
    assert diagnostics['queries'] == 3
    assert diagnostics['hits'] == 1
    assert diagnostics['fallbacks'] == 2
    assert diagnostics['only_immutable_map_queries_skipped']
    assert diagnostics['obstacle_and_tracking_gates_retained']

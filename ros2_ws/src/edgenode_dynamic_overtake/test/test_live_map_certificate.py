from types import SimpleNamespace

from edgenode_dynamic_overtake.dynamic_rollout import CertifiedPathCorridor
from edgenode_dynamic_overtake.geometry_ops import inflate
from edgenode_dynamic_overtake.planner import DynamicPlanner
from edgenode_dynamic_overtake.preparation import (
    _build_live_path_obstacle_certificate,
    _live_path_obstacles_clear,
)
from edgenode_planning.avoidance_geometry import polygon_bounds, swept_body
from edgenode_planning.vehicle_geometry import sonata_geometry


class Owner:
    def __init__(self):
        self.body = sonata_geometry()
        self.config = SimpleNamespace(tracking_limit_m=.15,
            obstacle_margin_m=.25,reference_clearance_m=.4)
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


def test_worker_corridor_wkb_preserves_exact_coverage_and_context_gate():
    owner = Owner()
    path = [(float(x), 0., 0.) for x in range(21)]
    worker = CertifiedPathCorridor(owner, path)
    adopted = CertifiedPathCorridor.from_prepared_wkb(
        owner, path, bytes(worker.geometry.wkb))
    inside = owner._fixed_body_geometry((2., .1, 0.), (3., .1, 0.))
    outside = owner._fixed_body_geometry((2., .3, 0.), (3., .3, 0.))
    assert adopted.covers(owner, inside)
    assert not adopted.covers(owner, outside)
    owner.context = object()
    assert not adopted.covers(owner, inside)


def test_path_sweep_certificate_skips_only_map_and_keeps_live_obstacles():
    planner = DynamicPlanner.__new__(DynamicPlanner)
    calls = []
    planner._check_phase = 'PATH_SWEEP'
    planner._d_path_corridor = SimpleNamespace(
        covers=lambda owner, geometry: calls.append(('covers', geometry)) or True)
    planner._obstacle_safety = lambda first, second, obstacles, prepared=None: (
        calls.append(('obstacles', obstacles, prepared)) or 'BODY_COLLISION')
    geometry = (('sweep',), ('body-bounds',), ('axle-bounds',), 0.)
    obstacles = ((('live',),),)
    assert DynamicPlanner._body_safety(
        planner, (0., 0., 0.), (1., 0., 0.), obstacles,
        prepared=geometry) == 'BODY_COLLISION'
    assert calls == [('covers', geometry),
                     ('obstacles', obstacles, geometry)]


def test_live_path_obstacle_certificate_proves_only_clear_envelopes():
    owner = Owner()
    path = [(float(x), 0., 0.) for x in range(21)]
    certificate = _build_live_path_obstacle_certificate(owner, path)
    far = (((8., 8.), (9., 8.), (9., 9.), (8., 9.)),)
    contact = (((8., -.1), (9., -.1), (9., .1), (8., .1)),)
    assert _live_path_obstacles_clear(certificate, far) is True
    assert _live_path_obstacles_clear(certificate, contact) is False
    assert _live_path_obstacles_clear((b'bad', b'bad'), far) is None

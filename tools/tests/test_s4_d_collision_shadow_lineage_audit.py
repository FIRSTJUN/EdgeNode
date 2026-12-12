from types import SimpleNamespace

import numpy as np
from shapely.geometry import Polygon

from s4_d_collision_shadow_lineage_audit import (
    MAIN, Candidate, SourceRecord, _lineage_samples, trace_role,
    transition_graph,
)


def _piece(x):
    return ((x, 0.), (x+2., 0.), (x+4., 0.), (x+4., 1.),
            (x+4., 2.), (x+2., 2.), (x, 2.), (x, 1.))


def candidate(source_ns, x, object_index, *, heading=0., link='road'):
    piece = _piece(x)
    observation = SimpleNamespace(
        center_xy=(x+2., 1.), footprints=(piece,))
    fitted = SimpleNamespace(
        center_xy=(x+2., 1.), point_axes=((1., 0.), (0., 1.)),
        interval_axes=())
    component = dict(
        sensor_kind=MAIN, frame_source_ns=source_ns,
        frame_session_id='main-session', frame_status_seq=source_ns,
        frame_seq=source_ns, frame_status_state='READY_TEST',
        frame_obstacle_digest='a'*64, object_index=object_index,
        footprint_indices=(0,), piece_sha256=('b'*64,))
    return Candidate(
        MAIN, source_ns, object_index, observation, fitted,
        dict(native_link=link, native_heading_rad=heading),
        dict(prejoined=False, components=(component,)),
        Polygon(piece),
    )


def test_transition_graph_uses_geometry_not_object_index():
    previous = [candidate(1_000_000_000, 0., 41)]
    # The reachable candidate changed object index.  The same-index candidate
    # is far away and must not become an edge merely because its index agrees.
    # A changed native label/heading cannot be used to discard a physically
    # reachable hypothesis from this conservative graph.
    current = [candidate(1_100_000_000, .1, 8,
                         heading=.8, link='changed-road-label'),
               candidate(1_100_000_000, 20., 41)]
    graph = transition_graph(previous, current, (.1, 0.))
    assert len(graph['pair_evaluations']) == 2
    assert [(edge['previous_object_index'], edge['current_object_index'])
            for edge in graph['edges']] == [(41, 8)]
    assert graph['forward'] == [1]
    assert graph['reverse'] == [1, 0]
    assert graph['pair_evaluations'][1]['accepted'] is False


def test_transition_graph_exposes_ambiguous_bidirectional_degrees():
    previous = [candidate(1_000_000_000, 0., 1)]
    current = [candidate(1_100_000_000, .1, 2),
               candidate(1_100_000_000, .1, 3)]
    graph = transition_graph(previous, current, (.1, 0.))
    assert len(graph['pair_evaluations']) == 2
    assert len(graph['edges']) == 2
    assert graph['forward'] == [2]
    assert graph['reverse'] == [1, 1]


def test_trace_role_preserves_every_candidate_pair_and_actual_degree_proof():
    sources = [1_000_000_000, 1_100_000_000, 1_200_000_000]
    rows = []
    for index, source in enumerate(sources):
        before = ({1: dict(filter_source_ns=sources[index-1],
                           state=np.asarray((0., 0., 1., 0.)))}
                  if index else {})
        rows.append(SourceRecord(
            source, source,
            {MAIN: [candidate(source, .1*index, 10+index),
                    candidate(source, 20.+index, 90+index)]},
            before, {},
        ))
    selected, proofs, transitions = trace_role(
        rows, MAIN, 1, 11, 1)
    assert selected == {0: 0, 1: 0, 2: 0}
    assert set(proofs) == {1, 2}
    assert all(proof['forward_degree'] == proof['reverse_degree'] == 1
               for proof in proofs.values())
    assert len(transitions) == 2
    assert all(row['graph']['evaluated_pair_count'] == 4
               for row in transitions)
    assert all(len(row['graph']['pair_evaluations']) == 4
               for row in transitions)


class _SampleCandidate:
    def __init__(self, source_ns):
        self.source_ns = source_ns

    def sample(self, lineage):
        return dict(planning_source_ns=self.source_ns,
                    lineage=dict(lineage))


def test_lineage_window_requires_real_proof_for_each_selected_transition():
    records = []
    selections = {}
    proofs = {}
    for index in range(5):
        source = 1_000_000_000+index*100_000_000
        records.append(SourceRecord(
            source, source, {MAIN: [_SampleCandidate(source)]}, {}, {}))
        selections[index] = 0
        if index:
            proofs[index] = dict(
                forward_degree=1, reverse_degree=1,
                previous_index=0, current_index=0)
    samples = _lineage_samples(records, selections, proofs, MAIN, 4)
    assert len(samples) == 5
    assert samples[0]['lineage'] == dict(
        forward_degree=0, reverse_degree=0)
    assert all(row['lineage'] == dict(
        forward_degree=1, reverse_degree=1) for row in samples[1:])

    proofs.pop(3)
    assert _lineage_samples(records, selections, proofs, MAIN, 4) == []

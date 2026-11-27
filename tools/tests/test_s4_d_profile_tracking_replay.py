from pathlib import Path

import inspect
import math
from types import SimpleNamespace

import numpy as np
import pytest

from s4_d_profile_tracking_replay import (
    TRACKING_MODULES, align_filter_component_provenance, json_safe, replay,
    sha256,
)
from edgenode_dynamic_overtake.component_provenance import (
    BASIS as COMPONENT_PROVENANCE_BASIS,
    piece_sha256,
)


def test_replay_fingerprint_includes_specialized_duplicate_partial_helper():
    assert TRACKING_MODULES.count('duplicate_partial_surface') == 1
    imported = __import__(
        'edgenode_dynamic_overtake.duplicate_partial_surface',
        fromlist=['__file__'])
    path = Path(imported.__file__).resolve()
    assert path.name == 'duplicate_partial_surface.py'
    assert len(sha256(path)) == 64


def test_replay_accepts_explicit_diagnostic_context_for_hypothesis_receipts():
    signature = inspect.signature(replay)
    assert signature.parameters['diagnostic_context'].default is None


def test_component_provenance_is_emitted_as_detached_finite_json_evidence():
    provenance = [dict(
        basis='D_EXACT_SOURCE_COMPONENT_PROVENANCE_V1',
        components=(dict(sensor_kind='main', frame_source_ns=123,
                         piece_sha256=('a' * 64, 'b' * 64),
                         point=np.asarray((1., 2.))),),
        prejoined=False,
    )]
    encoded = json_safe(provenance)
    assert encoded == [dict(
        basis='D_EXACT_SOURCE_COMPONENT_PROVENANCE_V1',
        components=[dict(sensor_kind='main', frame_source_ns=123,
                         piece_sha256=['a' * 64, 'b' * 64],
                         point=[1., 2.])],
        prejoined=False,
    )]
    provenance[0]['components'][0]['point'][0] = 9.
    assert encoded[0]['components'][0]['point'] == [1., 2.]
    with pytest.raises(ValueError):
        json_safe(dict(nonfinite=math.nan))


def test_replay_detail_contract_includes_exact_component_provenance():
    source = inspect.getsource(replay)
    assert 'replay_source_component_provenance=json_safe' in source
    assert "tracker, 'source_component_provenance', None" in source
    assert 'replay_filter_input_component_provenance=' in source


def test_filter_input_component_provenance_is_an_exact_piece_partition():
    first = (((0., 0.), (1., 0.), (1., 1.), (0., 1.)),)
    second = (((2., 0.), (3., 0.), (3., 1.), (2., 1.)),)
    observations = [SimpleNamespace(footprints=first + second)]
    sidecars = [dict(
        basis=COMPONENT_PROVENANCE_BASIS,
        components=(dict(piece_sha256=(piece_sha256(first[0]),)),),
        prejoined=False,
    ), dict(
        basis=COMPONENT_PROVENANCE_BASIS,
        components=(dict(piece_sha256=(piece_sha256(second[0]),)),),
        prejoined=False,
    )]
    rows = align_filter_component_provenance(observations, sidecars)
    assert len(rows) == 1
    assert rows[0]['source_observation_indices'] == [0, 1]
    assert rows[0]['footprint_piece_sha256'] == [
        piece_sha256(first[0]), piece_sha256(second[0])]
    assert rows[0]['exact_piece_partition'] is True
    broken = [dict(sidecars[0], components=(dict(
        piece_sha256=('f' * 64,)),))]
    with pytest.raises(ValueError, match='does not cover'):
        align_filter_component_provenance(observations, broken)

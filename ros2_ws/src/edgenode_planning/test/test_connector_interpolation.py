import pytest

from edgenode_planning.map_signal_coverage import follows_connector


@pytest.mark.parametrize('connector,local,expected', [
    # Sparse map points, valid local path.
    (
        [(0., 0.), (3., 0.), (6., 0.)],
        [(-2., 0.), (0., 0.), (2., 0.), (4., 0.), (4.64, 0.)],
        True
    ),
    # Wrong turning direction.
    (
        [(0., 0.), (3., 0.), (6., 0.)],
        [(-2., 0.), (0., 0.), (0., 2.), (0., 4.)],
        False
    ),
    # Local path does not reach the connector.
    (
        [(0., 0.), (3., 0.), (6., 0.)],
        [(-2., 0.), (0., 0.), (1., 0.)],
        False
    ),
    # Stopline mismatch.
    (
        [(0., 0.), (3., 0.), (6., 0.)],
        [(-2., 3.), (0., 3.), (2., 3.), (4., 3.)],
        False
    ),
    # Connector shorter than required verification distance.
    (
        [(0., 0.), (2., 0.)],
        [(-2., 0.), (0., 0.), (2., 0.)],
        False
    ),
])
def test_connector_interpolation(connector, local, expected):
    entry = {
        'stop_xy': (0., 0.),
        'connector_points': connector,
    }

    assert follows_connector(entry, local) == expected


@pytest.mark.parametrize('local,expected', [
    ([(-2., 0.), (0., 0.), (4.5, 0.)], True),
    ([(-2., 0.), (0., 0.), (2.9, 0.)], False),
    ([(-2., 0.), (0., 0.), (0., -6.)], False),
    ([(-2., 0.), (0., 0.), (-6., 0.)], False),
    ([(-2., 2.), (0., 2.), (6., 2.)], False),
])
def test_connector_interpolation_boundaries(local, expected):
    entry = {
        'stop_xy': (0., 0.),
        'connector_points': [(0., 0.), (3., 0.), (6., 0.)],
    }

    assert follows_connector(entry, local) == expected

import pytest

from edgenode_planning.traffic_light_gate import TrafficLightGate
from edgenode_planning.route_stopline_fallback import MAP_MODE


@pytest.mark.parametrize(
    "enabled,camera_first,path_verified,movement,current,expected",
    [
        (True, True, True, "right", "L1", True),
        (False, True, True, "right", "L1", False),
        (True, False, True, "right", "L1", False),
        (True, True, False, "right", "L1", False),
        (True, True, True, "straight", "L1", False),
        (True, True, True, "left", "L1", False),
        (True, True, True, "unknown", "L1", False),
        (True, True, True, "right", "L3", False),
    ],
)
def test_right_policy(
    enabled, camera_first, path_verified,
    movement, current, expected
):
    gate = TrafficLightGate({"mode": MAP_MODE})
    gate.morai_unprotected_right = enabled
    gate.camera_first_unreviewed = camera_first
    gate.current_link = current

    entry = {
        "geometric_movement": movement,
        "movement": movement,
        "controlled_link_id": "L1",
        "outgoing_link_id": "L2",
    }

    assert gate.unprotected_right_allowed(
        entry, path_verified
    ) == expected


def test_conflicting_direction():
    gate = TrafficLightGate({"mode": MAP_MODE})
    gate.morai_unprotected_right = True
    gate.camera_first_unreviewed = True
    gate.current_link = "L1"

    entry = {
        "geometric_movement": "right",
        "movement": "straight",
        "controlled_link_id": "L1",
        "outgoing_link_id": "L2",
    }

    assert not gate.unprotected_right_allowed(entry, True)


def test_cleared_right_boundary_preserves_next_stopline():
    from edgenode_planning.route_stopline_fallback import entry_key

    gate = TrafficLightGate({"mode": MAP_MODE})

    first = dict(
        blocker='UNREVIEWED_SIGNAL_LINK',
        controlled_link_id='L1',
        outgoing_link_id='L2',
        physical_stopline_id='B1',
        signal_id=None,
        stop_line_id=None,
        stop_arc_m=18.,
        route_link_index=0,
        front_offset_m=3.,
        buffer_m=1.,
    )

    second = dict(
        blocker='UNREVIEWED_SIGNAL_LINK',
        controlled_link_id='L3',
        outgoing_link_id='L4',
        physical_stopline_id='B2',
        signal_id=None,
        stop_line_id=None,
        stop_arc_m=60.,
        route_link_index=2,
        front_offset_m=3.,
        buffer_m=1.,
    )

    gate.fresh_empty_view = lambda now: False
    gate.fresh_visible_view = lambda now: False

    entries = [first, second]

    assert gate.camera_boundaries(
        entries, 10., 10**9, {}
    ) == [first]

    gate.cleared.add(entry_key(first))

    assert gate.camera_boundaries(
        entries, 35., 10**9, {}
    ) == [second]

    assert entry_key(second) not in gate.cleared

from types import SimpleNamespace

from edgenode_planning.route_stopline_fallback import (
    physical_stopline_for_link,
)


def make_coverage():
    return SimpleNamespace(
        stopline_index={
            'B1': dict(
                xy=[[10., -3.], [10., 3.]],
                signal_candidates=[
                    dict(
                        id='S1',
                        owner_line='B1',
                        link_id='L2',
                    )
                ],
                unresolved_heads=[],
            )
        }
    )


def find(coverage):
    return physical_stopline_for_link(
        [[0., 0.], [20., 0.]],
        'L1', 'L2', coverage,
    )


def test_physical_stopline():
    result = find(make_coverage())
    assert result['stop_line_id'] == 'B1'
    assert result['signal_id'] == 'S1'
    assert result['offset_m'] == 10.


def test_wrong_signal_owner():
    coverage = make_coverage()
    coverage.stopline_index['B1']['signal_candidates'][0][
        'owner_line'
    ] = 'B2'
    assert find(coverage) is None


def test_wrong_signal_link():
    coverage = make_coverage()
    coverage.stopline_index['B1']['signal_candidates'][0][
        'link_id'
    ] = 'L3'
    assert find(coverage) is None


def test_unresolved_signal():
    coverage = make_coverage()
    coverage.stopline_index['B1']['unresolved_heads'] = [
        dict(id='S2')
    ]
    assert find(coverage) is None


def test_no_crossing():
    coverage = make_coverage()
    coverage.stopline_index['B1']['xy'] = [
        [10., 5.], [10., 8.]
    ]
    assert find(coverage) is None


def test_multiple_stoplines():
    coverage = make_coverage()
    coverage.stopline_index['B2'] = dict(
        xy=[[15., -3.], [15., 3.]],
        signal_candidates=[],
        unresolved_heads=[],
    )
    assert find(coverage) is None


def test_multiple_signal_candidates():
    coverage = make_coverage()
    coverage.stopline_index['B1']['signal_candidates'].append(
        dict(id='S2', owner_line='B1', link_id='L2')
    )
    assert find(coverage) is None


from edgenode_planning.route_stopline_fallback import map_associations


class ConnectorCoverage(dict):
    pass


def connector_fixture(extra_line=False, unresolved=False, straight=False):
    coverage = ConnectorCoverage()

    coverage.stopline_index = {
        'B1': dict(
            xy=[[10., -3.], [10., 3.]],
            signal_candidates=[
                dict(id='S1', owner_line='B1', link_id='L2')
            ],
            unresolved_heads=[dict(id='SX')] if unresolved else [],
            foreign_heads=[],
            nearby_heads=[],
        ),
    }

    if straight:
        points = [
            [0., 0.], [10., 0.], [20., 0.],
            [30., 0.], [40., 0.], [60., 0.],
        ]
        next_line = [[50., -3.], [50., 3.]]
    else:
        points = [
            [0., 0.], [10., 0.], [20., 0.],
            [20., -10.], [20., -20.], [20., -40.],
        ]
        next_line = [[17., -30.], [23., -30.]]

    coverage.stopline_index['B3'] = dict(
        xy=next_line,
        signal_candidates=[],
        unresolved_heads=[],
        foreign_heads=[],
        nearby_heads=[],
    )

    if extra_line:
        coverage.stopline_index['B2'] = dict(
            xy=[[17., -5.], [23., -5.]],
            signal_candidates=[],
            unresolved_heads=[],
            foreign_heads=[],
            nearby_heads=[],
        )

    route = dict(
        link_ids=['L1', 'L2', 'L3'],
        points=points,
        link_point_ranges=[(0, 2), (2, 4), (4, 5)],
    )

    config = dict(
        schema=5,
        coverage_reviewed=True,
        uncontrolled_link_ids=[],
        controlled_links={},
        ego_roi={},
        stop_policy=dict(
            front_offset_m=3.81,
            reference_stop_margin_m=1.19,
        ),
    )

    return map_associations(
        config, route, coverage, camera_first=True
    )


def test_right_connector_duplicate_removed():
    entries = connector_fixture()
    links = [e['controlled_link_id'] for e in entries]
    assert links == ['L1', 'L3']
    assert entries[0]['physical_stopline_id'] == 'B1'


def test_right_connector_with_additional_line_preserved():
    entries = connector_fixture(extra_line=True)
    links = [e['controlled_link_id'] for e in entries]
    assert 'L2' in links


def test_right_connector_downstream_boundary_preserved():
    entries = connector_fixture()
    assert entries[-1]['controlled_link_id'] == 'L3'
    assert entries[-1]['blocker'] == 'UNREVIEWED_SIGNAL_LINK'


def test_unresolved_right_connector_preserved():
    entries = connector_fixture(unresolved=True)
    links = [e['controlled_link_id'] for e in entries]
    assert 'L2' in links


def test_straight_connector_policy_unchanged():
    entries = connector_fixture(straight=True)
    links = [e['controlled_link_id'] for e in entries]
    assert 'L2' in links

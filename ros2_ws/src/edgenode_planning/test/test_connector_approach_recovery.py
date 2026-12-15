import ast
from pathlib import Path
from types import SimpleNamespace

import math
import pytest


SOURCE = (
    Path(__file__).resolve().parents[1]
    / 'edgenode_planning'
    / 'traffic_light_gate.py'
)


def recovery_condition():
    tree = ast.parse(SOURCE.read_text())

    nodes = [
        node for node in ast.walk(tree)
        if isinstance(node, ast.Assign)
        and any(
            isinstance(t, ast.Name) and t.id == 'recovery'
            for t in node.targets
        )
        and 'INSUFFICIENT_BRAKING_DISTANCE'
        in ast.unparse(node.value)
    ]

    assert len(nodes) == 1

    return compile(
        ast.Expression(nodes[0].value),
        str(SOURCE),
        'eval',
    )


def fixture():
    gate = SimpleNamespace(
        boundary_hold=True,
        boundary_hold_reason='INSUFFICIENT_BRAKING_DISTANCE',
        morai_unprotected_right=True,
        camera_first_unreviewed=True,
        fresh_visible_view=lambda now: True,
    )

    return dict(
        self=gate,
        mapped=True,
        path_verified=True,
        current_link='A219BS010647',
        previous=dict(
            confirmed_green=True,
            movement='straight',
            outgoing_link='A219BS010647',
            following_link='A219BS010392',
            exit_arc_m=54.70522272426875,
        ),
        a=dict(
            controlled_link_id='A219BS010392',
            geometric_movement='right',
            movement='right',
            physical_stopline_id='B219BS010138',
            physical_signal_id='C119BS010047',
            front_offset_m=3.81,
            buffer_m=1.19,
        ),
        context=dict(
            route_next_stopline_id='B219BS010138',
            route_next_signal_ids=['C119BS010047'],
        ),
        matches=[
            dict(
                kind='LOCAL_HEAD',
                signal_id='C119BS010047',
                state='red',
            )
        ],
        progress=51.92335411197822,
        stop_arc=71.44091522195566,
        speed=0.,
        distance=14.517561109977443,
        required=0.,
        now=10**9,
        finite=math.isfinite,
    )


def evaluate(data):
    return bool(eval(recovery_condition(), {}, data))


def test_actual_morai_stopped_position():
    assert evaluate(fixture())


@pytest.mark.parametrize('case', [
    'disabled',
    'camera_first_disabled',
    'path_unverified',
    'map_unverified',
    'previous_green_unverified',
    'previous_wrong_movement',
    'wrong_current_link',
    'wrong_following_link',
    'straight',
    'left',
    'missing_stopline',
    'missing_signal',
    'wrong_stopline',
    'wrong_signal',
    'remote_head',
    'ambiguous_heads',
    'missing_detection',
    'stale_camera',
    'already_exited',
    'insufficient_exit_clearance',
    'moving',
    'short_distance',
    'insufficient_braking',
    'different_hold_reason',
    'marked_approach',
])
def test_recovery_rejected(case):
    d = fixture()

    g = d['self']
    a = d['a']
    previous = d['previous']

    if case == 'disabled':
        g.morai_unprotected_right = False
    elif case == 'camera_first_disabled':
        g.camera_first_unreviewed = False
    elif case == 'path_unverified':
        d['path_verified'] = False
    elif case == 'map_unverified':
        d['mapped'] = False
    elif case == 'previous_green_unverified':
        previous['confirmed_green'] = False
    elif case == 'previous_wrong_movement':
        previous['movement'] = 'left'
    elif case == 'wrong_current_link':
        d['current_link'] = 'OTHER'
    elif case == 'wrong_following_link':
        previous['following_link'] = 'OTHER'
    elif case in ('straight', 'left'):
        a['geometric_movement'] = case
        a['movement'] = case
    elif case == 'missing_stopline':
        a['physical_stopline_id'] = None
    elif case == 'missing_signal':
        a['physical_signal_id'] = None
    elif case == 'wrong_stopline':
        d['context']['route_next_stopline_id'] = 'OTHER'
    elif case == 'wrong_signal':
        d['matches'][0]['signal_id'] = 'OTHER'
    elif case == 'remote_head':
        d['matches'][0]['kind'] = 'OTHER_HEAD'
    elif case == 'ambiguous_heads':
        d['matches'].append(d['matches'][0].copy())
    elif case == 'missing_detection':
        d['matches'] = []
    elif case == 'stale_camera':
        g.fresh_visible_view = lambda now: False
    elif case == 'already_exited':
        d['progress'] = previous['exit_arc_m']
    elif case == 'insufficient_exit_clearance':
        previous['exit_arc_m'] = 66.
    elif case == 'moving':
        d['speed'] = 1.
    elif case == 'short_distance':
        d['distance'] = 4.
    elif case == 'insufficient_braking':
        d['required'] = 15.
    elif case == 'different_hold_reason':
        g.boundary_hold_reason = 'CAMERA_VIEW_UNAVAILABLE'
    elif case == 'marked_approach':
        a['approach_line_id'] = 'B138'

    assert not evaluate(d), case

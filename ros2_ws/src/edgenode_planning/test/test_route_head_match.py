from edgenode_planning.map_signal_coverage import match_route_head


def head(signal_id, owner, x, y):
    return dict(
        id=signal_id,
        owner_line=owner,
        xy=[x, y],
        type='1',
    )


LOCAL = head('S1', 'B1', 41.85, 0)
OTHER = head('S2', 'B2', 41.85, -10)

STOPLINE = dict(
    stop_line_id='B1',
    signal_candidates=[LOCAL],
)

POSE = (0., 0., 0.)


def detection(x):
    return dict(
        box_xyxy=[x-6, 150, x+6, 154]
    )


def test_local_head():
    assert match_route_head(
        STOPLINE, [LOCAL, OTHER],
        POSE, detection(320)
    ) == ('LOCAL_HEAD', 'S1')


def test_other_head():
    assert match_route_head(
        STOPLINE, [LOCAL, OTHER],
        POSE, detection(400)
    ) == ('OTHER_HEAD', 'S2')


def test_ambiguous_heads():
    duplicate = head('S3', 'B3', 41.85, 0)

    assert match_route_head(
        STOPLINE, [LOCAL, duplicate],
        POSE, detection(320)
    ) == ('UNKNOWN', None)


def test_missing_pose():
    assert match_route_head(
        STOPLINE, [LOCAL],
        None, detection(320)
    ) == ('UNKNOWN', None)


def test_unmatched_detection():
    assert match_route_head(
        STOPLINE, [LOCAL, OTHER],
        POSE, detection(200)
    ) == ('UNKNOWN', None)


def test_unknown_owner():
    unknown = head('S4', None, 41.85, 0)

    assert match_route_head(
        STOPLINE, [unknown],
        POSE, detection(320)
    ) == ('UNKNOWN', 'S4')


def test_invalid_box():
    assert match_route_head(
        STOPLINE, [LOCAL],
        POSE, {'box_xyxy': []}
    ) == ('UNKNOWN', None)

import hashlib

import yaml

from edgenode_planning.school_zone_exit import SchoolZoneExit


def test_school_exit_requires_continuous_route_crossing_and_sustained_gray(tmp_path):
    links = tmp_path / 'link_set.json'
    links.write_text('[]')
    config = tmp_path / 'exit.yaml'
    config.write_text(yaml.safe_dump(dict(
        link_set_sha256=hashlib.sha256(links.read_bytes()).hexdigest(),
        predecessor='AB', link='BC', station_m=10.,
    )))
    tracker = SchoolZoneExit(config, tmp_path)
    route = dict(link_ids=['AB', 'BC'], points=[[0, 0], [10, 0], [30, 0]],
                 link_point_ranges=[(0, 1), (1, 2)])

    def update(arc, seconds, color, path=route, **override):
        now = int(seconds * 1e9)
        values = dict(route=path, local=dict(points=[[arc, 0], [arc+1, 0]], progress_arc_m=arc),
                      pose=(arc, 0, 0), stamp=now, now=now, speed=10.8, link='BC',
                      state=color, active=True)
        values.update(override)
        return tracker.update(**values)

    red, gray = 'SCHOOL_ZONE_RED_CONFIRMED', 'EXIT_CANDIDATE'
    assert not update(20.2, 1, gray)
    assert not update(16., 2, red)
    assert not update(20.2, 2.1, gray)
    assert not update(16., 3, red)
    assert not update(17., 3.4, gray)
    assert not update(18., 3.8, red)
    assert not update(19., 4.2, gray)
    assert update(20.2, 4.6, gray)
    assert not update(20.2, 4.6, gray)
    assert not update(20.4, 4.7, gray, active=False)
    assert not update(20.5, 4.8, gray, path=dict(route))
    links.write_text('[1]')
    assert SchoolZoneExit(config, tmp_path).boundary is None

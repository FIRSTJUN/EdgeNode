"""Conservative negative evidence from the hash-checked K-City layers."""
import json


class MapCoverage(dict):
    """Ordinary road limits plus exact approach/connector pairs."""
    def __init__(self):
        super().__init__()
        self.movements = {}


def road_limits(mgeo, hdmap, terminal_lines=None):
    import shapefile
    from math import isfinite
    from shapely.geometry import LineString, Point
    from shapely.ops import nearest_points
    from shapely.strtree import STRtree

    x, y, *_ = json.loads((mgeo / 'global_info.json').read_text())['local_origin_in_global']
    line_ids = []
    records = []
    lines, heads, bound = [], [], set()
    with shapefile.Reader(str(hdmap / 'B2_SURFACELINEMARK'), encoding='cp949') as layer:
        for item in layer.iterShapeRecords():
            if item.record.Kind == '530':
                line_ids.append(getattr(item.record, "ID", None))
                lines.append(LineString([(a-x, b-y) for a, b in item.shape.points]))
    with shapefile.Reader(str(hdmap / 'C1_TRAFFICLIGHT'), encoding='cp949') as layer:
        for item in layer.iterShapeRecords():
            a, b = item.shape.points[0]
            heads.append(Point(a-x, b-y))
            records.append(dict(id=getattr(item.record, 'ID', None), link_id=item.record.LinkID,
                                type=getattr(item.record, 'Type', None), xy=[a-x, b-y]))
            bound.add(item.record.LinkID)
    if not heads or not lines:
        raise ValueError('Missing signal geometry')
    markings, signals = STRtree(lines), STRtree(heads)
    limits = MapCoverage()
    links = json.loads((mgeo / 'link_set.json').read_text())
    starts, owners = {}, {}
    for link in links:
        starts.setdefault(link.get('from_node_idx'), []).append(link)
        if link['ngii']['LinkType'] == '6':
            end = Point(link['points'][-1][:2])
            for i in markings.query(end, predicate='dwithin', distance=.05):
                owners.setdefault(i, set()).add(link['idx'])
    for link in links:
        key = link['idx']
        # Only ordinary roads qualify. Never infer connector permission.
        if link['ngii']['LinkType'] != '6' or key in bound:
            continue
        points = link['points']
        road = LineString([p[:2] for i, p in enumerate(points)
                           if not i or p[:2] != points[i-1][:2]])
        if not road.is_simple or road.length <= 0:
            continue
        stops = []
        endpoint = Point(road.coords[-1])
        at_end = []
        for i in markings.query(road, predicate='dwithin', distance=2.):
            # A neighbouring lane ending on its own line is not a crossing.
            if (owners.get(i) and key not in owners[i] and road.distance(lines[i]) > 1.5
                    and road.project(nearest_points(road, lines[i])[0]) < 2.):
                continue
            if endpoint.distance(lines[i]) < .05:
                at_end.append(line_ids[i])
            stops.append(road.project(nearest_points(road, lines[i])[0]))
        # A nearby head without a known governing line is not evidence of clearance.
        first_marking = min(stops, default=None)
        for i in signals.query(road, predicate='dwithin', distance=12.):
            station = road.project(heads[i])
            if station > 0.:  # Heads behind the link origin belong to the prior approach.
                stops.append(max(0., station - 40.))
        if not all(map(isfinite, stops)):
            continue
        limits[key] = min(stops, default=None)
        if (terminal_lines is not None and len(at_end) == 1 and stops
                and abs(min(stops)-road.length) < .05):
            terminal_lines[key] = at_end[0]
        node = link.get('to_node_idx')
        if (not node or len(at_end) != 1 or not at_end[0] or
                abs(first_marking-road.length) >= .05):
            continue
        line = lines[line_ids.index(at_end[0])]
        branches = starts.get(node, [])
        group = {key} | {b['idx'] for b in branches}
        for branch in branches:
            if branch['ngii']['LinkType'] != '1':
                continue
            turn = LineString([p[:2] for p in branch['points']])
            if (not turn.is_simple or not 3 <= turn.length <= 80
                    or endpoint.distance(Point(turn.coords[0])) > .05):
                continue
            if any(lines[j] != line and turn.distance(lines[j]) < 1.5
                   for j in markings.query(turn, predicate='dwithin', distance=1.5)):
                continue
            nearby = [records[j] for j in signals.query(turn, predicate='dwithin', distance=30.)]
            relevant = [h for h in nearby if h['link_id'] in (key, branch['idx'])]
            if (len(relevant) == 1 and relevant[0]['type'] in ('1', '2') and relevant[0]['id']
                    and all(road.distance(Point(h['xy'])) > 12. or road.project(Point(h['xy'])) == 0.
                            or road.length - road.project(Point(h['xy'])) < 2. for h in records)):
                kind = 'direct_head'
            elif not nearby and not group.intersection(bound) and min(stops) == first_marking:
                kind = 'no_mapped_head'
            else:
                continue
            limits.movements[key, branch['idx']] = dict(
                id=at_end[0], xy=list(line.coords), kind=kind,
                signal_candidates=relevant, nearby_heads=nearby,
                distant_heads=[records[j] for j in signals.query(turn, predicate='dwithin', distance=90.)
                               if records[j]['type'] in ('1', '2') and records[j]['link_id'] not in group
                               and turn.distance(heads[j]) > 30.])
    return limits


def projected_head(entry, pose):
    """Reject non-unique horizontal projections (Camera-1, 90 degree HFOV)."""
    import math
    if pose is None or not all(math.isfinite(v) for v in pose):
        return None
    x, y, yaw = pose
    target, others = None, []
    for head in entry['nearby_heads']:
        dx, dy = head['xy'][0] - x, head['xy'][1] - y
        ahead = dx*math.cos(yaw) + dy*math.sin(yaw)
        if ahead <= 1.:
            continue
        u = .5 - .5*(dy*math.cos(yaw) - dx*math.sin(yaw))/ahead
        if head['id'] == entry['map_signal_candidates'][0]['id']:
            target = u
        else:
            others.append(u)
    if target is None or not .1 < target < .9 or any(abs(u-target) < .09 for u in others):
        return None
    return target


def distant_head(entry, pose, detection):
    """Classify a small distant head only on an independently head-free junction."""
    import math
    if (entry.get('inferred') != 'no_mapped_head' or not pose
            or not all(math.isfinite(v) for v in pose)):
        return None
    box = detection.get('box_xyxy', ())
    if len(box) != 4 or not all(isinstance(v, (float, int)) and math.isfinite(v) for v in box):
        return None
    l, top, r, bottom = box
    if not (0 <= l < r <= 640 and 125 < top < bottom < 194 and 0 < bottom-top <= 4):
        return None
    x, y, yaw = pose
    matches = []
    for h in entry.get('distant_heads', ()):
        dx, dy = h['xy'][0]-x, h['xy'][1]-y
        z = dx*math.cos(yaw)+dy*math.sin(yaw)
        if not 45 < z < 85:
            continue
        col = 320 - 320*(dy*math.cos(yaw)-dx*math.sin(yaw))/z
        if abs(col-(l+r)/2) <= 6 and 1.0 < (r-l)*z/320 < 1.9:
            matches.append(h['id'])
    return matches[0] if len(matches) == 1 else None

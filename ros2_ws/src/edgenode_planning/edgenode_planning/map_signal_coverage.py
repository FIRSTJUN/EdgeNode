"""Conservative negative evidence from the hash-checked K-City layers."""
import json


def _records(stem):
    """Expose CP949 attributes and XY arrays from the two K-City exports."""
    try:
        import shapefile
    except ImportError:
        # The control overlay already reads the surveyed PointZ/PolyLineZ
        # layers. Use the same strict reader without modifying site-packages.
        from .hdmap_audit import read_layer
        for item in read_layer(stem):
            if len(item['parts']) != 1:
                raise ValueError('Ambiguous multipart signal geometry')
            record = item['attributes']
            if record.get('Ref_Lane'):
                record['Ref_Lane'] = int(record['Ref_Lane'])
            yield record, [p[:2] for p in item['parts'][0]]
    else:
        with shapefile.Reader(str(stem), encoding='cp949') as layer:
            for item in layer.iterShapeRecords():
                yield item.record.as_dict(), item.shape.points


class _SignalIndex:
    """Index-returning dwithin query on Shapely 1.8 and 2.x."""
    def __init__(self, shapes):
        from shapely.strtree import STRtree
        self.tree = STRtree(shapes)
        self.indices = {id(shape): i for i, shape in enumerate(shapes)}

    def query(self, geometry, *, predicate, distance):
        try:
            return self.tree.query(geometry, predicate=predicate, distance=distance)
        except TypeError:
            if predicate != 'dwithin':
                raise
            return [self.indices[id(shape)] for shape in
                    self.tree.query(geometry.buffer(distance).envelope)
                    if geometry.distance(shape) <= distance]


class MapCoverage(dict):
    """Ordinary road limits plus exact approach/connector pairs."""
    def __init__(self):
        super().__init__()
        self.shared_heads = {}
        self.route_heads = {}
        self.clear_connector_interiors = set()
        self.connector_origin_lines = {}
        self.movements = {}
        self.approach_lines = {}


def road_limits(mgeo, hdmap, terminal_lines=None):
    from math import isfinite
    from shapely.geometry import LineString, Point
    from shapely.ops import nearest_points

    x, y, *_ = json.loads((mgeo / 'global_info.json').read_text())['local_origin_in_global']
    line_ids = []
    records = []
    lines, heads, bound = [], [], set()
    for record, coords in _records(hdmap / 'B2_SURFACELINEMARK'):
        if record['Kind'] == '530':
            line_ids.append(record.get('ID'))
            lines.append(LineString([(a-x, b-y) for a, b in coords]))
    for record, coords in _records(hdmap / 'C1_TRAFFICLIGHT'):
        a, b = coords[0]
        heads.append(Point(a-x, b-y))
        records.append(dict(id=record.get('ID'), link_id=record['LinkID'],
                            lane=record.get('Ref_Lane'), type=record.get('Type'),
                            xy=[a-x, b-y]))
        bound.add(record['LinkID'])
    if not heads or not lines:
        raise ValueError('Missing signal geometry')
    markings, signals = _SignalIndex(lines), _SignalIndex(heads)
    limits = MapCoverage()
    links = json.loads((mgeo / 'link_set.json').read_text())
    starts, owners, arrivals = {}, {}, {}
    for link in links:
        if 'ngii' not in link:
            link['ngii'] = dict(LinkType=str(link['link_type']),
                                LaneNo=str(link.get('ego_lane') or ''),
                                L_LinkID=link.get('left_lane_change_dst_link_idx'),
                                R_LinkID=link.get('right_lane_change_dst_link_idx'))
        arrivals.setdefault(link.get('to_node_idx'), []).append(link)
        starts.setdefault(link.get('from_node_idx'), []).append(link)
        if link['ngii']['LinkType'] == '6':
            end = Point(link['points'][-1][:2])
            for i in markings.query(end, predicate='dwithin', distance=.05):
                owners.setdefault(i, set()).add(link['idx'])
    # Establish the head's own stop line, independently of the active route.
    by_id = {link['idx']: link for link in links}
    for head in records:
        owner = by_id.get(head['link_id'])
        if not owner or owner['ngii']['LinkType'] != '1':
            continue
        origin = Point(owner['points'][0][:2])
        candidates = markings.query(origin, predicate='dwithin', distance=.05)
        if len(candidates) == 1:
            head['owner_line'] = line_ids[candidates[0]]
    # Build a map-wide stop-line index independently of LinkType.
    limits.stopline_index = {}

    # Projection references only, not additional control candidates.
    limits.vehicle_signal_heads = [
        dict(h) for h in records
        if h['type'] in ('1', '2')
    ]

    for line_id, line in zip(line_ids, lines):
        if not line_id or line.is_empty or line.length <= 0:
            continue

        center = line.interpolate(0.5, normalized=True)

        # Select signal ownership independently of search radius.
        candidates = [
            h for h in records
            if h['type'] in ('1', '2')
        ]

        owned = [
            h for h in candidates
            if h.get('owner_line') == line_id
        ]

        foreign = [
            h for h in candidates
            if h.get('owner_line')
            and h['owner_line'] != line_id
        ]

        unresolved = [
            h for h in candidates
            if not h.get('owner_line')
            and center.distance(Point(h['xy'])) <= 20.0
        ]

        limits.stopline_index[line_id] = dict(
            id=line_id,
            xy=list(line.coords),
            center_xy=list(center.coords[0]),
            radius_m=None,
            signal_candidates=owned,
            foreign_heads=foreign,
            unresolved_heads=unresolved,
            nearby_heads=candidates,
        )

    for link in links:
        key = link['idx']
        # A route can start partway through a connector. Its zero-station
        # search boundary is behind the car only if no further line exists.
        if link['ngii']['LinkType'] == '1':
            shape = LineString([p[:2] for p in link['points']])
            nearby_lines = markings.query(shape, predicate='dwithin', distance=2.)
            if (shape.is_simple and shape.length > 0 and all(
                    shape.project(nearest_points(shape, lines[j])[0]) < .05
                    for j in nearby_lines)):
                if key not in bound:
                    limits.clear_connector_interiors.add(key)
                elif len(nearby_lines) == 1:
                    # A head on a connector may govern its entrance. Keep that
                    # physical line distinct from an anonymous search boundary.
                    origin = line_ids[nearby_lines[0]]
                    linked = [h for h in records if h['link_id'] == key]
                    if (origin and line_ids.count(origin) == 1 and len(linked) == 1
                            and linked[0]['id'] and linked[0].get('owner_line') == origin):
                        limits.connector_origin_lines[key] = origin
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
        # On a connector exit continuing onto an ordinary road, a nearby
        # lamp can face a different approach. Exclude it only with positive
        # ownership and separation evidence, never on an empty image alone.
        incoming = arrivals.get(link.get('from_node_idx'), [])
        onward = starts.get(link.get('to_node_idx'), [])
        exit_road = (first_marking is None and link.get('from_node_idx') and link.get('to_node_idx')
                     and any(r['ngii']['LinkType'] == '1' for r in incoming)
                     and onward and all(r['ngii']['LinkType'] == '6' for r in onward))
        for i in signals.query(road, predicate='dwithin', distance=12.):
            station = road.project(heads[i])
            if station > 0.:  # Heads behind the link origin belong to the prior approach.
                head = records[i]
                if (exit_road and head['id'] and head['type'] in ('1', '2')
                        and head.get('owner_line') and line_ids.count(head['owner_line']) == 1):
                    owner = by_id[head['link_id']]
                    connector = LineString([p[:2] for p in owner['points']])
                    if (connector.is_simple and connector.length > 0.
                            and road.distance(connector) > 2.
                            and road.distance(heads[i]) > 2.):
                        continue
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
        # Only a sole motor head on a single incoming lane may be shared by
        # sibling connectors. A shared node alone is not proof of ownership.
        motors = [h for h in records if h['link_id'] in group and h['type'] in ('1', '2')]
        lane = link['ngii'].get('LaneNo')
        shared = (len(branches) > 1 and len(arrivals[node]) == 1 and len(motors) == 1
                  and motors[0]['id'] and lane == '1' and motors[0]['lane'] == 1
                  and not link['ngii'].get('L_LinkID') and not link['ngii'].get('R_LinkID')
                  and all(b['ngii']['LinkType'] == '1' for b in branches)
                  and owners.get(line_ids.index(at_end[0])) == {key})
        if shared:
            dx, dy = (v-u for u, v in zip(road.interpolate(-3.).coords[0], endpoint.coords[0]))
            hx, hy = (v-u for u, v in zip(endpoint.coords[0], motors[0]['xy']))
            shared = (0 < (dx*hx+dy*hy)/3. < 40. and abs(dx*hy-dy*hx)/3. < 2.)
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
            # A nearby head can move the conservative search boundary up to
            # 40 m upstream. Keep the actual first marking for approach only.
            if min(stops) < first_marking and line.distance(endpoint) < .05:
                limits.approach_lines[key, branch['idx']] = at_end[0]
            nearby = [
                records[j]
                for j in signals.query(
                    turn, predicate='dwithin', distance=30.
                )
                if records[j]['type'] in ('1', '2')
            ]
            stop_center = line.interpolate(0.5, normalized=True)

            # Preserve existing association and unverified-signal policy.
            relevant = [h for h in nearby if h['link_id'] in (key, branch['idx'])]
            if shared and motors[0] in nearby:
                limits.shared_heads[key, branch['idx']] = dict(
                    id=at_end[0], xy=list(line.coords), kind='shared_head',
                    signal_candidates=motors, distant_heads=[],
                    nearby_heads=[h for h in nearby if h['type'] in ('1', '2')])
            # Multiple vehicle heads can govern one directed connector.
            # Never pool siblings merely because they share a stop marking.
            owned = [h for h in motors if h['link_id'] == branch['idx']]
            if (len(owned) > 1 and len({h['id'] for h in owned}) == len(owned)
                    and not limits.stopline_index[at_end[0]]['unresolved_heads']
                    and all(h['id'] and h.get('owner_line') == at_end[0]
                            and h['type'] in ('1', '2') and h in nearby for h in owned)
                    and not any(h['link_id'] == key for h in motors)):
                limits.route_heads[key, branch['idx']] = dict(
                    id=at_end[0], xy=list(line.coords), kind='route_heads',
                    signal_candidates=owned, nearby_heads=nearby, distant_heads=[])
            if (len(relevant) == 1 and relevant[0]['type'] in ('1', '2') and relevant[0]['id']
                    and all(road.distance(Point(h['xy'])) > 12. or road.project(Point(h['xy'])) == 0.
                            or road.length - road.project(Point(h['xy'])) < 2. for h in records)):
                kind = 'direct_head'
            elif (
                not limits.stopline_index[at_end[0]]['signal_candidates']
                and not group.intersection(bound)
                and min(stops) == first_marking
                and all(
                    h['type'] in ('1', '2')
                    and h.get('owner_line')
                    and h['owner_line'] != at_end[0]
                    and h['link_id'] not in group
                    for h in nearby
                )
            ):
                kind = 'no_mapped_head'
            else:
                continue
            limits.movements[key, branch['idx']] = dict(
                id=at_end[0], xy=list(line.coords), kind=kind,
                signal_candidates=relevant, nearby_heads=nearby,
                stopline_center_xy=list(stop_center.coords[0]),
                distant_heads=[records[j] for j in signals.query(turn, predicate='dwithin', distance=90.)
                               if records[j]['type'] in ('1', '2') and records[j]['link_id'] not in group
                               and turn.distance(heads[j]) > 30.])
    return limits


def follows_connector(entry, local_points):
    """Verify the planned connector using an interpolated target."""
    import math

    if not local_points or len(local_points) < 2:
        return False

    stop = entry['stop_xy']
    connector = entry['connector_points']

    if len(connector) < 2:
        return False

    index = min(
        range(len(local_points)),
        key=lambda i: math.dist(stop, local_points[i][:2])
    )

    if math.dist(stop, local_points[index][:2]) > 1.:
        return False

    # Preserve previously accepted connector geometry.
    for point in connector:
        if math.dist(stop, point[:2]) >= 4.:
            if any(
                math.dist(point[:2], q[:2]) <= 1.
                for q in local_points[index+1:]
            ):
                return True
            break

    # Interpolation fallback requires a matching connector origin.
    if math.dist(stop, connector[0][:2]) > 1.:
        return False

    # Preserve the original 4m radial verification distance.
    for a, b in zip(connector, connector[1:]):
        ax, ay = a[:2]
        bx, by = b[:2]

        if math.dist(stop, a[:2]) >= 4.:
            return False

        if math.dist(stop, b[:2]) < 4.:
            continue

        dx, dy = bx - ax, by - ay
        ox, oy = ax - stop[0], ay - stop[1]

        qa = dx*dx + dy*dy
        qb = 2.*(ox*dx + oy*dy)
        qc = ox*ox + oy*oy - 16.

        if qa <= 0.:
            return False

        disc = qb*qb - 4.*qa*qc

        if disc < 0.:
            return False

        t = (-qb + math.sqrt(disc))/(2.*qa)

        if not 0. <= t <= 1.:
            return False

        target = (ax + t*dx, ay + t*dy)

        # Compare against continuous local path segments.
        for u, v in zip(local_points[index:], local_points[index+1:]):
            ux, uy = u[:2]
            vx, vy = v[:2]

            sx, sy = vx - ux, vy - uy
            length_sq = sx*sx + sy*sy

            if length_sq <= 0.:
                continue

            ratio = (
                (target[0]-ux)*sx + (target[1]-uy)*sy
            ) / length_sq

            ratio = max(0., min(1., ratio))

            nearest = (
                ux + ratio*sx,
                uy + ratio*sy
            )

            if math.dist(target, nearest) <= 1.:
                return True

        return False

    return False



def projected_head(entry, pose, box_width=None):
    """Reject non-unique horizontal projections (Camera-1, 90 degree HFOV)."""
    import math
    if pose is None or not all(math.isfinite(v) for v in pose):
        return None
    x, y, yaw = pose

    # Camera-1 extrinsic translation relative to localization reference.
    # Apply consistently to direct_head and shared_head projections.
    camera_forward_offset = 1.85
    x += camera_forward_offset * math.cos(yaw)
    y += camera_forward_offset * math.sin(yaw)
    target, others = None, []
    for head in entry['nearby_heads']:
        dx, dy = head['xy'][0] - x, head['xy'][1] - y
        ahead = dx*math.cos(yaw) + dy*math.sin(yaw)
        # A distant next intersection can share the same bearing. Reject
        # physically incompatible housing widths before checking uniqueness.
        if box_width is not None and not 1. <= box_width*ahead/320 <= 2.3:
            continue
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



def match_route_head(stopline, heads, pose, detection):
    """Match a detection without granting crossing permission."""
    import math

    box = detection.get('box_xyxy', ())

    if len(box) != 4 or not all(
        isinstance(v, (int, float)) and math.isfinite(v)
        for v in box
    ):
        return 'UNKNOWN', None

    left, top, right, bottom = box

    if not (0 <= left < right <= 640
            and 0 <= top < bottom <= 480):
        return 'UNKNOWN', None

    center = (left + right) / 2
    width = right - left

    matches = []

    for head in heads:
        entry = dict(
            inferred='shared_head',
            nearby_heads=[head],
            map_signal_candidates=[head],
        )

        u = projected_head(entry, pose, width)

        if u is not None and abs(center - 640*u) <= 16:
            matches.append(head)

    if len(matches) != 1:
        return 'UNKNOWN', None

    head = matches[0]

    local_ids = {
        h['id'] for h in stopline['signal_candidates']
    }

    if head['id'] in local_ids:
        return 'LOCAL_HEAD', head['id']

    owner = head.get('owner_line')

    if owner and owner != stopline['stop_line_id']:
        return 'OTHER_HEAD', head['id']

    return 'UNKNOWN', head['id']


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

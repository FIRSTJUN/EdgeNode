"""Explicit next-route-crossing fallback, separate from verified signal bindings."""
import math

from .stop_line_geometry import crossings


MODE = 'ROUTE_STOPLINE_FALLBACK'
REVIEWED_MODE = 'REVIEWED_ROUTE_STOPLINES'
MAP_MODE = 'REVIEWED_MAP_STOPLINES'


def reviewed_associations(config, route, waypoints, digest):
    """Resolve surveyed markings for the exact directed path that was reviewed."""
    if list(waypoints or []) != config['route_node_ids']:
        raise ValueError('REVIEWED_WAYPOINT_MISMATCH')
    if route['goal_node_id'] != waypoints[-1] or config.get('schema') != 4:
        raise ValueError('INVALID_REVIEWED_ROUTE')
    review = next((row for row in config['routes'] if row['sha256'] == digest
                   and row['link_ids'] == route['link_ids']), None)
    if review is None:
        raise ValueError('ROUTE_NOT_REVIEWED_FOR_SIGNALS')
    policy = config['stop_policy']
    entries = []
    for occurrence in review['stops']:
        index = occurrence['link_index']
        marking = config['stop_lines'][occurrence['id']]
        pair = route['link_ids'][index:index + 2]
        if index < 0 or pair != marking['directed_link_pair']:
            raise ValueError('STOP_LINE_DIRECTED_LINK_MISMATCH')
        entries.append(dict(config['ego_roi'], stop_line_id=occurrence['id'],
            signal_id=None, association_id=REVIEWED_MODE, controlled_link_id=pair[0],
            movement=marking['movement'], stop_line_xy=marking['xy'],
            lamp_layout=marking.get('lamp_layout'),
            unanimous_signal_group=marking.get('unanimous_signal_group') is True,
            signal_release_pending=marking.get('signal_release_pending') is True,
            signal_visible_until_m=marking.get('signal_visible_until_m'),
            stop_arc_m=occurrence['arc_m'], route_heading_rad=occurrence['heading_rad'],
            map_signal_candidates=marking['signal_candidates'], front_offset_m=0.,
            buffer_m=policy['reference_stop_margin_m'], clearance_m=0.,
            approach_m=policy['approach_m'], max_heading_error_deg=45.))
    return entries


def connector_geometry(incoming_yaw, outgoing_points):
    """Describe the planned movement geometrically without granting right of way."""
    if not math.isfinite(incoming_yaw) or len(outgoing_points) < 2:
        return None, None
    end = outgoing_points[-1][:2]
    for start in reversed(outgoing_points[:-1]):
        if math.dist(start[:2], end) >= 3.:
            yaw = math.atan2(end[1] - start[1], end[0] - start[0])
            angle = math.degrees(math.atan2(math.sin(yaw - incoming_yaw),
                                            math.cos(yaw - incoming_yaw)))
            if abs(angle) <= 25.:
                return 'straight', angle
            if abs(angle) < 150.:
                return ('left' if angle > 0. else 'right'), angle
            return 'u_turn', angle
    return None, None



def route_stopline_candidates(route, road_limits):
    """Find physical stop-line crossings on the active global path."""
    index = getattr(road_limits, 'stopline_index', {})
    points = route['points']
    entries = []

    for line_id, marking in index.items():
        for hit in crossings(points, marking['xy']):
            entries.append(dict(
                stop_line_id=line_id,
                stop_arc_m=hit['arc_m'],
                stop_xy=hit['xy'],
                route_heading_rad=hit['route_heading_rad'],
                signal_candidates=marking['signal_candidates'],
                foreign_heads=marking['foreign_heads'],
                unresolved_heads=marking['unresolved_heads'],
                nearby_heads=marking['nearby_heads'],
            ))

    return sorted(entries, key=lambda row: row['stop_arc_m'])



def physical_stopline_for_link(
        points, incoming, outgoing, road_limits, *, geometry_only=False):
    """Identify a physical line without granting passage."""

    if not outgoing:
        return None

    index = getattr(road_limits, 'stopline_index', {})
    candidates = []

    for line_id, marking in index.items():
        hits = crossings(points, marking['xy'])

        if not hits:
            continue

        if len(hits) != 1:
            return None

        candidates.append((line_id, marking, hits[0]))

    if len(candidates) != 1:
        return None

    line_id, marking, hit = candidates[0]

    heads = marking['signal_candidates']

    verified_head = (
        len(heads) == 1
        and not marking['unresolved_heads']
        and heads[0].get('id')
        and heads[0].get('owner_line') == line_id
        and heads[0].get('link_id') in (incoming, outgoing)
    )

    if not verified_head and not geometry_only:
        return None

    return dict(
        stop_line_id=line_id,
        offset_m=hit['arc_m'],
        signal_id=heads[0]['id'] if verified_head else None,
        route_heading_rad=hit['route_heading_rad'],
    )


def map_associations(config, route, road_limits=None, *, camera_first=False):
    """Bind reviewed directed movements to occurrences on the active path."""
    if config.get('schema') != 5 or config.get('coverage_reviewed') is not True:
        raise ValueError('MAP_SIGNAL_COVERAGE_NOT_REVIEWED')
    uncontrolled = set(config['uncontrolled_link_ids'])
    controlled = config['controlled_links']
    if uncontrolled.intersection(controlled):
        raise ValueError('CONFLICTING_MAP_SIGNAL_COVERAGE')

    links = route['link_ids']
    points = route['points']
    ranges = route['link_point_ranges']
    if len(ranges) != len(links):
        raise ValueError('MISSING_ROUTE_LINK_GEOMETRY')
    stations = [0.0]
    for first, second in zip(points, points[1:]):
        stations.append(stations[-1] + math.dist(first[:2], second[:2]))

    policy = config['stop_policy']
    entries = []
    covered_connector = None
    physical_lines = (
        route_stopline_candidates(route, road_limits)
        if camera_first else []
    )
    for index, incoming in enumerate(links):
        if index == covered_connector:
            continue
        if incoming in uncontrolled:
            continue
        first, last = ranges[index]
        outgoing = links[index + 1] if index + 1 < len(links) else None
        movements = controlled.get(incoming, {})
        marking = movements.get(outgoing)
        inferred = None
        if marking is None and incoming not in controlled and outgoing not in controlled:
            inferred = getattr(road_limits, 'movements', {}).get((incoming, outgoing))
            if camera_first and not inferred:
                inferred = getattr(road_limits, 'shared_heads', {}).get((incoming, outgoing))
            if camera_first and not inferred and outgoing and last > first:
                group = getattr(road_limits, 'route_heads', {}).get((incoming, outgoing))
                if group:
                    start, end = ranges[index+1]
                    dx, dy = (b-a for a, b in zip(points[last-1][:2], points[last][:2]))
                    movement, _ = connector_geometry(math.atan2(dy, dx), points[start:end+1])
                    if movement in ('straight', 'left'):
                        inferred = group
            if inferred:
                marking = dict(inferred, camera_roi=config['ego_roi'])
        if marking is None:
            if incoming in controlled:
                # A known physical line does not authorize a different turn.
                hits = [hit['arc_m'] for row in movements.values()
                        for hit in crossings(points[first:last + 1], row['xy'])]
                offset = min(hits, default=0.)
                reason = 'UNREVIEWED_SIGNAL_MOVEMENT'
            else:
                offset = (road_limits or {}).get(incoming, 0.)
                if offset is None:
                    continue
                reason = 'UNREVIEWED_SIGNAL_LINK'
            turn, angle = None, None
            if outgoing and last > first:
                start, end = ranges[index+1]
                x, y = points[last][:2]
                for point in reversed(points[first:last]):
                    if math.dist(point[:2], (x, y)) >= 3.:
                        turn, angle = connector_geometry(math.atan2(y-point[1], x-point[0]),
                                                         points[start:end+1])
                        break
            entries.append(dict(blocker=reason, route_link_index=index, controlled_link_id=incoming,
                                outgoing_link_id=outgoing,
                                outgoing_end_arc_m=(
                                    stations[ranges[index+1][1]]
                                    if outgoing else None
                                ),
                                following_link_id=(
                                    links[index+2]
                                    if index+2 < len(links) else None
                                ),
                                geometric_movement=turn,
                                geometric_turn_deg=angle, stop_line_id=None, signal_id=None,
                                stop_arc_m=min(stations[last], stations[first]+offset),
                                front_offset_m=policy['front_offset_m'],
                                buffer_m=policy['reference_stop_margin_m']))
            if camera_first and reason in (
                'UNREVIEWED_SIGNAL_LINK',
                'UNREVIEWED_SIGNAL_MOVEMENT',
            ):
                physical = physical_stopline_for_link(
                    points[first:last + 1],
                    incoming,
                    outgoing,
                    road_limits,
                    geometry_only=(turn == 'right'),
                )

                if physical is not None:
                    physical_arc = stations[first] + physical['offset_m']

                    if stations[first] - 1e-6 <= physical_arc <= stations[last] + 1e-6:
                        physical_arc = min(stations[last], max(stations[first], physical_arc))
                        entries[-1].update(
                            physical_stopline_id=physical['stop_line_id'],
                            physical_stop_arc_m=physical_arc,
                            physical_signal_id=physical['signal_id'],
                            legacy_stop_arc_m=entries[-1]['stop_arc_m'],
                            stop_arc_m=physical_arc,
                        )

                # Suppress only the duplicate anonymous boundary of
                # a mapped right-turn connector without another stopline.
                if (
                    entries[-1].get('physical_stopline_id')
                    and entries[-1].get('physical_signal_id')
                    and turn == 'right'
                    and outgoing
                    and outgoing not in controlled
                    and index + 2 < len(links)
                    and getattr(road_limits, 'stopline_index', {})
                ):
                    connector_end = stations[ranges[index + 1][1]]
                    current_arc = entries[-1]['physical_stop_arc_m']
                    current_line = entries[-1]['physical_stopline_id']

                    additional_line = any(
                        current_arc - .05 <= row['stop_arc_m']
                        <= connector_end + .05
                        and not (
                            row['stop_line_id'] == current_line
                            and abs(row['stop_arc_m'] - current_arc) <= .05
                        )
                        for row in physical_lines
                    )

                    if not additional_line:
                        covered_connector = index + 1

                line = getattr(road_limits, 'approach_lines', {}).get((incoming, outgoing))
                if line and turn == 'straight':
                    entries[-1].update(approach_line_id=line, marking_arc_m=stations[last])
                boundary = entries[-1]
                # A missing public stop_line_id alone does not imply a virtual
                # boundary. Preserve even ambiguous physical route crossings.
                if not boundary.get('approach_line_id'):
                    if (index == 0 and first == 0 and boundary.get('physical_stopline_id')
                            and boundary['stop_arc_m'] == 0.):
                        boundary['origin_link_end_arc_m'] = stations[last]
                    elif not boundary.get('physical_stopline_id') and not any(
                            stations[first] <= row['stop_arc_m'] <= stations[last]
                            for row in physical_lines):
                        boundary['search_link_end_arc_m'] = stations[last]
                # Keep downstream reviewed lines available when this candidate is deferred.
                continue
            break
        hits = crossings(points[first:last + 1], marking['xy'])
        if len(hits) != 1:
            raise ValueError('MAP_STOP_LINE_CROSSING_MISSING_OR_AMBIGUOUS')
        hit = hits[0]
        heading = hit['route_heading_rad'] if inferred else marking['approach_heading_rad']
        if not math.isfinite(heading):
            raise ValueError('INVALID_MAP_STOP_LINE_DIRECTION')
        delta = hit['route_heading_rad'] - heading
        if abs(math.atan2(math.sin(delta), math.cos(delta))) > math.pi / 4:
            raise ValueError('MAP_STOP_LINE_DIRECTION_MISMATCH')
        next_first, next_last = ranges[index + 1]
        geometric_movement, geometric_turn_deg = connector_geometry(
            hit['route_heading_rad'], points[next_first:next_last + 1])
        if inferred:
            if geometric_movement not in ('straight', 'left', 'right'):
                raise ValueError('AMBIGUOUS_CONNECTOR_DIRECTION')
            marking.update(movement=geometric_movement)
            covered_connector = index + 1
        entry = dict(config['ego_roi'])
        camera_roi = marking['camera_roi']
        entry['roi_xyxy_norm'] = camera_roi['roi_xyxy_norm']
        if 'min_confidence' in camera_roi:
            entry['min_confidence'] = camera_roi['min_confidence']
        entry.update(stop_line_id=marking['id'], signal_id=None, route_link_index=index,
                     association_id=REVIEWED_MODE, controlled_link_id=incoming,
                     movement=marking['movement'], stop_line_xy=marking['xy'],
                     geometric_movement=geometric_movement, geometric_turn_deg=geometric_turn_deg,
                     outgoing_link_id=outgoing, outgoing_end_arc_m=stations[next_last],
                     following_link_id=links[index+2] if index+2 < len(links) else None,
                     lamp_layout=marking.get('lamp_layout'),
                     stop_arc_m=stations[first] + hit['arc_m'],
                     route_heading_rad=hit['route_heading_rad'],
                     map_signal_candidates=marking['signal_candidates'],
                     unanimous_signal_group=marking.get('unanimous_signal_group') is True,
                     signal_release_pending=marking.get('signal_release_pending') is True,
                     front_offset_m=policy['front_offset_m'], buffer_m=policy['reference_stop_margin_m'],
                     clearance_m=0., approach_m=policy['approach_m'], max_heading_error_deg=45.)
        if inferred:
            if inferred['kind'] in ('shared_head', 'route_heads'):
                entry['connector_points'] = points[next_first:next_last+1]
            entry.update(inferred=inferred['kind'], nearby_heads=inferred['nearby_heads'],
                         distant_heads=inferred['distant_heads'],
                         stop_xy=hit['xy'], lamp_layout='horizontal_rylg')
        elif not marking['signal_candidates'] and entry['movement'] in ('straight', 'left'):
            raise ValueError('MAP_SIGNAL_HEAD_NOT_REVIEWED')
        entries.append(entry)
    return entries


def associations_for_route(config, route, route_node_ids):
    """Recompute arc for the actual route; catalog arcs are never reused.

    The catalog contains real NGII marking IDs and local XY geometry. Signal
    IDs are candidates only: ego ROI is a heuristic, not pixel-to-map proof.
    """
    if config.get('schema') != 3 or config.get('fallback_enabled') is not True:
        raise ValueError('FALLBACK_NOT_EXPLICITLY_ENABLED')
    if list(route_node_ids or []) != config['route_node_ids']:
        raise ValueError('FALLBACK_WAYPOINT_MISMATCH')
    nodes = route['node_ids']
    cursor = 0
    for waypoint in config['route_node_ids']:
        try:cursor = nodes.index(waypoint, cursor) + 1
        except ValueError:raise ValueError('FALLBACK_ROUTE_NODE_MISMATCH') from None
    if route['goal_node_id'] != config['route_node_ids'][-1]:
        raise ValueError('FALLBACK_ROUTE_GOAL_MISMATCH')
    entries = []
    for marking in config['stop_lines']:
        links = set(marking['approach_link_ids']).intersection(route['link_ids'])
        if not links:
            continue
        for hit in crossings(route['points'], marking['stop_line_xy']):
            delta = hit['route_heading_rad'] - marking['reference_route_heading_rad']
            # Directed crossing: an opposite-direction traversal is unrelated.
            if abs(math.atan2(math.sin(delta), math.cos(delta))) > math.pi / 4:
                continue
            entries.append(dict(config['ego_roi'],
                stop_line_id=marking['stop_line_id'], signal_id=None,
                association_id=MODE, controlled_link_id=sorted(links)[0],
                movement='route_color_fallback', stop_line_xy=marking['stop_line_xy'],
                stop_arc_m=hit['arc_m'], route_heading_rad=hit['route_heading_rad'],
                related_nodes=marking['related_nodes'],
                map_signal_candidates=marking['map_signal_candidates'],
                front_offset_m=0., buffer_m=config['stop_policy']['reference_stop_margin_m'],
                clearance_m=0., approach_m=config['stop_policy']['approach_m'],
                max_heading_error_deg=45.))
    if not entries:
        raise ValueError('NO_FORWARD_ROUTE_STOPLINE_CROSSINGS')
    return entries


def entry_key(entry):
    """Keep real bindings strict. Adjacent anonymous boundaries can share a station."""
    if entry.get('blocker') and entry.get('stop_line_id') is None and entry['signal_id'] is None:
        return ('blocker', entry['route_link_index'], entry['controlled_link_id'],
                entry['outgoing_link_id'], entry['blocker'], entry['stop_arc_m'])
    return (entry.get('stop_line_id') or entry['signal_id'], entry['stop_arc_m'])

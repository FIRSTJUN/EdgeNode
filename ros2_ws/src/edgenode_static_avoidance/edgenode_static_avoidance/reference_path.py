"""Adapt the live Phase A reference to an MGeo-approved adjacent lane."""
import math

from edgenode_planning.lane_geometry import PolylineIndex, arc, cross, sample
from edgenode_planning.route_resume import link_index_at_progress


def resolve_route_index(route, planner, current_link, suffix_progress_m):
    """Resolve A's suffix progress against B's preserved full route.

    A legitimately republishes a mission suffix after relocation, so its
    progress origin can differ from B's full-route origin. A unique link ID is
    unambiguous; repeated links still require an exact progress match.
    """
    index = link_index_at_progress(
        route, planner, current_link, suffix_progress_m)
    if index is not None:
        return index
    occurrences = [
        i for i, link_id in enumerate(route.get('link_ids', ()))
        if link_id == current_link]
    return occurrences[0] if len(occurrences) == 1 else None


def reference_slice(points, start_m, end_m, spacing_m=0.5):
    if len(points) < 2 or not all(math.isfinite(value) for value in (
        start_m, end_m, spacing_m,
    )) or spacing_m <= 0.0:
        return ()
    lengths = arc(points)
    start_m = max(0.0, start_m)
    end_m = min(lengths[-1], end_m)
    if end_m <= start_m:
        return ()
    stations = []
    station = start_m
    while station < end_m - 1e-9:
        stations.append(station)
        station += spacing_m
    stations.append(end_m)
    return tuple(tuple(sample(points, station, lengths)[0]) for station in stations)


def live_route_links(network, current_link, reference, *, lateral_limit_m=3.0):
    """Match a live directed global-path suffix to connected MGeo links.

    Phase A may replace its route after a valid relocation.  Follow only exact
    directed MGeo successors and use the live reference solely to select among
    graph branches; no geometric edge or lane-change permission is invented.
    """
    if (
        current_link not in network.valid
        or len(reference) < 2
        or not math.isfinite(lateral_limit_m)
        or lateral_limit_m <= 0.0
    ):
        return ()
    reference_arc = arc(reference)
    if reference_arc[-1] <= 0.0:
        return ()
    reference_index = PolylineIndex(reference)

    def project(point):
        station = max(
            0.0, min(reference_arc[-1], reference_index.project(point)))
        row = sample(reference, station, reference_arc)
        if row is None:
            return None
        return station, math.dist(point[:2], row[0][:2]), row[1]

    by_from = {}
    for identifier in network.valid:
        link = network.links.get(identifier)
        if link is not None:
            by_from.setdefault(link['from_node_idx'], []).append(identifier)

    route = [current_link]
    visited = {current_link}
    last = network.links[current_link]
    last_projection = project(last['points'][-1])
    if last_projection is None:
        return ()
    last_station = last_projection[0]
    while last_station < reference_arc[-1] - 1.0:
        choices = []
        for identifier in by_from.get(last['to_node_idx'], ()):
            if identifier in visited:
                continue
            link = network.links[identifier]
            if math.dist(
                    last['points'][-1][:2], link['points'][0][:2]) > 1e-6:
                continue
            link_arc = arc(link['points'])
            if link_arc[-1] <= 0.0:
                continue
            probes = sorted(set((
                min(link_arc[-1], 2.0),
                min(link_arc[-1], 10.0),
                min(link_arc[-1], 20.0),
            )))
            rows = []
            for distance in probes:
                lane_row = sample(link['points'], distance, link_arc)
                reference_row = project(lane_row[0]) if lane_row is not None else None
                if reference_row is None:
                    rows = []
                    break
                station, error, tangent = reference_row
                alignment = sum(
                    a * b for a, b in zip(lane_row[1], tangent))
                rows.append((station, error, alignment))
            if (
                not rows
                or min(row[0] for row in rows) < last_station - 2.0
                or min(row[2] for row in rows) <= 0.0
                or max(row[1] for row in rows) > lateral_limit_m
            ):
                continue
            choices.append((
                sum(row[1] for row in rows) / len(rows),
                max(row[1] for row in rows),
                -max(row[0] for row in rows),
                identifier,
                max(row[0] for row in rows),
            ))
        if not choices:
            break
        _, _, _, identifier, next_station = min(choices)
        route.append(identifier)
        visited.add(identifier)
        last = network.links[identifier]
        last_station = max(last_station, next_station)
    return tuple(route)


class AdjacentLanePath:
    """Validated multi-hop adjacent centerline used only by Phase B."""

    def __init__(self, points, ids, side, hops):
        if len(points) < 2 or not ids or side not in ('left', 'right'):
            raise ValueError('multi-hop adjacent path required')
        self.adjacent_index = PolylineIndex(points)
        self.ids = tuple(ids)
        self.side = side
        self.hops = int(hops)


def multi_hop_adjacent(
    network, original_id, side, route_link_ids, *,
    route_link_index=None, hops=2,
):
    """Follow mutually validated MGeo neighbors to a farther legal lane."""
    if (
        side not in ('left', 'right')
        or not isinstance(hops, int)
        or hops < 2
    ):
        return None
    if route_link_index is None:
        if route_link_ids.count(original_id) != 1:
            return None
        route_link_index = route_link_ids.index(original_id)
    if (
        not 0 <= route_link_index < len(route_link_ids)
        or route_link_ids[route_link_index] != original_id
    ):
        return None

    adjacent_points = []
    crossing_ids = []
    previous_original = None
    previous_adjacent = None
    for route_id in route_link_ids[route_link_index:]:
        lane_id = route_id
        local_crossings = []
        for _ in range(hops):
            neighbor_id = network.neighbor(lane_id, side)
            if neighbor_id is None:
                lane_id = None
                break
            local_crossings.append((lane_id, neighbor_id))
            lane_id = neighbor_id
        if lane_id is None:
            break
        original = network.links[route_id]
        adjacent = network.links[lane_id]
        if previous_original is not None and (
            previous_original['to_node_idx'] != original['from_node_idx']
            or previous_adjacent['to_node_idx'] != adjacent['from_node_idx']
            or math.dist(
                previous_original['points'][-1][:2],
                original['points'][0][:2]) > 1e-6
            or math.dist(
                adjacent_points[-1][:2],
                adjacent['points'][0][:2]) > 1e-6
        ):
            break
        for point in adjacent['points']:
            if (
                not adjacent_points
                or math.dist(adjacent_points[-1][:2], point[:2]) > 1e-9
            ):
                adjacent_points.append(tuple(point))
        crossing_ids.extend(local_crossings)
        previous_original = original
        previous_adjacent = adjacent
    if not crossing_ids:
        return None
    try:
        return AdjacentLanePath(adjacent_points, crossing_ids, side, hops)
    except ValueError:
        return None


def adjacent_lattice_paths(
    network, original_id, side, route_link_ids, *, route_link_index=None,
):
    """Enumerate every acyclic, mutually validated adjacent lane."""
    immediate = network.pair(
        original_id, side, route_link_ids,
        route_link_index=route_link_index)
    if immediate is None:
        return ()
    immediate.hops = 1
    paths = [immediate]
    seen = {original_id}
    lane_id = original_id
    hops = 0
    while True:
        lane_id = network.neighbor(lane_id, side)
        if lane_id is None or lane_id in seen:
            break
        seen.add(lane_id)
        hops += 1
        if hops < 2:
            continue
        path = multi_hop_adjacent(
            network, original_id, side, route_link_ids,
            route_link_index=route_link_index, hops=hops)
        if path is None:
            break
        paths.append(path)
    return tuple(paths)


class ReferenceLanePair:
    """Use A's exact path as original and MGeo's approved lane as adjacent."""

    def __init__(self, reference, native_pair, validation_spacing_m=0.5):
        if len(reference) < 2 or native_pair is None:
            raise ValueError('reference and native adjacent pair required')
        self.original = tuple(tuple(point) for point in reference)
        self.original_index = PolylineIndex(self.original)
        self._original_arc = arc(self.original)
        self.original_length = self._original_arc[-1]
        self._adjacent_index = native_pair.adjacent_index
        self.side = native_pair.side
        self.ids = tuple(native_pair.ids)
        self.hops = max(1, int(getattr(native_pair, 'hops', 1)))
        if not math.isfinite(validation_spacing_m) or validation_spacing_m <= 0.0:
            raise ValueError('positive validation spacing required')

        station = 0.0
        last_station = -math.inf
        last_adjacent = -math.inf
        while station <= self._original_arc[-1] + 1e-9:
            row = self._at_unbounded(min(station, self._original_arc[-1]))
            if row is None or row['adjacent_s'] <= last_adjacent + 1e-7:
                break
            last_station = min(station, self._original_arc[-1])
            last_adjacent = row['adjacent_s']
            if last_station >= self._original_arc[-1] - 1e-9:
                break
            station += validation_spacing_m
        self.length = max(0.0, last_station)

    def _at_unbounded(self, station_m):
        original = sample(self.original, station_m, self._original_arc)
        if original is None:
            return None
        intersection = self._adjacent_index.normal_intersection(
            original[0], original[1], self.side)
        if intersection is None:
            return None
        adjacent_s, adjacent = intersection
        separation = cross(
            original[1],
            (adjacent[0][0] - original[0][0], adjacent[0][1] - original[0][1]),
        )
        sign = 1.0 if self.side == 'left' else -1.0
        if not math.isfinite(separation) or separation * sign <= 0.0:
            return None
        return {
            'original': original,
            'adjacent': adjacent,
            'adjacent_s': adjacent_s,
            'separation': separation,
        }

    def at(self, station_m):
        if not math.isfinite(station_m) or not 0.0 <= station_m <= self.length:
            return None
        return self._at_unbounded(station_m)

    def original_at(self, station_m):
        if (
            not math.isfinite(station_m)
            or not 0.0 <= station_m <= self.original_length
        ):
            return None
        return sample(self.original, station_m, self._original_arc)

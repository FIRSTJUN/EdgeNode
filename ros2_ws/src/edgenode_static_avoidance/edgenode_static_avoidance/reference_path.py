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

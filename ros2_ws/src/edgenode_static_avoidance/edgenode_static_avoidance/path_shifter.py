"""Continuous entry, pass and return shifting over an MGeo lane pair."""
from dataclasses import dataclass
import math


def quintic_blend(value):
    """C2-continuous 0..1 blend with zero endpoint velocity/acceleration."""
    u = max(0.0, min(1.0, float(value)))
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


@dataclass(frozen=True)
class ShiftProfile:
    entry_start_m: float
    entry_end_m: float
    return_start_m: float
    return_end_m: float

    def __post_init__(self):
        values = (
            self.entry_start_m, self.entry_end_m,
            self.return_start_m, self.return_end_m)
        if not all(math.isfinite(value) for value in values):
            raise ValueError('finite shift stations required')
        if not (
            self.entry_start_m < self.entry_end_m
            <= self.return_start_m < self.return_end_m
        ):
            raise ValueError('entry, pass and return stations must be ordered')

    def fraction(self, station_m):
        if station_m <= self.entry_start_m or station_m >= self.return_end_m:
            return 0.0
        if station_m < self.entry_end_m:
            return quintic_blend(
                (station_m - self.entry_start_m)
                / (self.entry_end_m - self.entry_start_m))
        if station_m <= self.return_start_m:
            return 1.0
        return 1.0 - quintic_blend(
            (station_m - self.return_start_m)
            / (self.return_end_m - self.return_start_m))


@dataclass(frozen=True)
class ShiftedPath:
    points: tuple
    stations_m: tuple
    fractions: tuple


def generate_shifted_path(lane_pair, profile, start_m, end_m, spacing_m=0.5):
    if not all(math.isfinite(value) for value in (start_m, end_m, spacing_m)):
        raise ValueError('finite path range required')
    if spacing_m <= 0.0 or end_m <= start_m:
        raise ValueError('positive path range and spacing required')
    stations = []
    station = start_m
    while station < end_m - 1e-9:
        stations.append(station)
        station += spacing_m
    stations.append(end_m)

    points = []
    fractions = []
    for station in stations:
        fraction = profile.fraction(station)
        row = lane_pair.at(station)
        if row is None:
            if fraction > 1e-9 or not hasattr(lane_pair, 'original_at'):
                raise ValueError('adjacent lane correspondence unavailable')
            original_sample = lane_pair.original_at(station)
            if original_sample is None:
                raise ValueError('original lane correspondence unavailable')
            points.append(tuple(original_sample[0]))
            fractions.append(fraction)
            continue
        original = row['original'][0]
        adjacent = row['adjacent'][0]
        dimensions = min(len(original), len(adjacent))
        point = tuple(
            (1.0 - fraction) * original[index] + fraction * adjacent[index]
            for index in range(dimensions)
        )
        points.append(point)
        fractions.append(fraction)
    return ShiftedPath(tuple(points), tuple(stations), tuple(fractions))

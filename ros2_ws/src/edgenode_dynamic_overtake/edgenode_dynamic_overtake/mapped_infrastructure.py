"""Separate proved mapped C3 structure from transient traffic tracks.

The original LiDAR polygons are never removed.  A track is excluded from
traffic-state reasoning only when the current, coherent raw scene proves a
continuous return, independent paired-view anchors spread over one short
physical C3 line, or support contained by a pinned closed non-driving C3
island.  SceneMemory receives the same raw polygons as collision geometry,
while the original C3 whole-body gate remains installed in HDMapBoundaries.
"""
import math

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union
from shapely.strtree import STRtree


BASIS = 'PINNED_C3_PHYSICAL_INFRASTRUCTURE_V3'


def _piece_key(piece):
    return tuple(sorted(tuple(point) for point in piece))


def _shape(piece):
    if not isinstance(piece, (list, tuple)) or len(piece) != 8:
        return None
    try:
        values = tuple((float(point[0]), float(point[1])) for point in piece)
    except (TypeError, ValueError, IndexError):
        return None
    if not all(math.isfinite(value) for point in values for value in point):
        return None
    result = Polygon(values)
    return result if result.is_valid and not result.is_empty and result.area > 0. else None


def _artifact_digests(values, prefix):
    result = set()
    for value in values:
        text = str(value)
        if not text.startswith(prefix):
            continue
        digest = text[len(prefix):]
        if len(digest) == 64 and all(character in '0123456789abcdef'
                                     for character in digest):
            result.add(digest)
    return result


class MappedPhysicalInfrastructureFilter:
    """Fail-closed C3 classifier for planner-side vehicle hypotheses."""

    def __init__(self, network, body, *, band_m, maximum_gap_m=None,
                 minimum_body_lengths=4.):
        if (not math.isfinite(band_m) or not 0. < band_m <= .5 or
                not math.isfinite(minimum_body_lengths) or
                minimum_body_lengths < 4.):
            raise ValueError('mapped infrastructure classifier bounds')
        gap = .3 * body.length_m if maximum_gap_m is None else maximum_gap_m
        if not math.isfinite(gap) or not 0. < gap <= .5 * body.length_m:
            raise ValueError('mapped infrastructure continuity gap')
        self.network = network
        self.band_m = float(band_m)
        self.track_support_band_m = min(1., 2. * self.band_m)
        self.maximum_gap_m = float(gap)
        self.body_length_m = float(body.length_m)
        self.minimum_run_m = float(minimum_body_lengths * body.length_m)
        self.minimum_sparse_span_m = 3. * self.body_length_m
        # Match the existing obstacle-margin registration floor.  Current raw
        # remains a collision input; this tolerance only binds it to an exact,
        # SHA-pinned non-driving enclosure for history deduplication.
        self.island_support_padding_m = .25
        self._signature = None
        self._records = ()
        self._tree = None
        self._by_geometry = {}
        self._proved_island_source_ids = set()

    def _pinned_records(self):
        road = getattr(self.network, 'road_corridor', None)
        provenance = tuple(getattr(road, 'provenance', ()))
        # The immutable loader records the same pin in two intentionally
        # different fields: the composite corridor source includes the
        # ``sha256`` algorithm label, while provenance stores the bare
        # artifact token. Require the exact digest to agree in both fields.
        source_digests = _artifact_digests(
            str(getattr(road, 'source', '')).split(';'),
            'SURVEYED_C3_ARTIFACT:sha256:')
        provenance_digests = _artifact_digests(
            provenance, 'SURVEYED_C3_ARTIFACT:')
        if not source_digests.intersection(provenance_digests):
            return ()
        boundaries = getattr(self.network, 'boundaries', None)
        records = tuple(getattr(boundaries, '_physical_lines', ()))
        if not records or any(not isinstance(line, LineString)
                              for _, line in records):
            return ()
        signature = (id(boundaries), id(getattr(boundaries, '_physical_lines', None)),
                     len(records))
        if signature != self._signature:
            self._signature = signature
            self._records = records
            geometries = [line for _, line in records]
            self._tree = STRtree(geometries)
            self._by_geometry = {id(line): index
                                 for index, line in enumerate(geometries)}
        return self._records

    def _pinned_islands(self):
        """Return only loader-validated closed, centerline-free C3 islands."""
        physical = self._pinned_records()
        if not physical:
            return ()
        road = getattr(self.network, 'road_corridor', None)
        records = tuple(getattr(road, '_surveyed_negative_islands', ()))
        physical_ids = {identifier for identifier, _ in physical}
        result = []
        for row in records:
            if not isinstance(row, (list, tuple)) or len(row) != 2:
                return ()
            source_ids, shape = row
            source_ids = tuple(source_ids) if isinstance(
                source_ids, (list, tuple)) else ()
            if (not source_ids or any(not isinstance(value, str) or not value
                                      for value in source_ids) or
                    not set(source_ids) <= physical_ids or
                    not isinstance(shape, Polygon) or shape.is_empty or
                    not shape.is_valid or shape.area <= 0.):
                return ()
            result.append((source_ids, shape))
        return tuple(result)

    def _query(self, shape):
        records = self._pinned_records()
        if not records:
            return ()
        result = []
        for candidate in self._tree.query(shape.buffer(self.band_m + 1e-9)):
            if hasattr(candidate, 'geom_type'):
                index = self._by_geometry.get(id(candidate))
                if index is None:
                    continue
            else:
                index = int(candidate)
            identifier, line = records[index]
            if line.buffer(self.band_m + 1e-9).covers(shape):
                result.append((index, identifier, line))
        return tuple(result)

    @staticmethod
    def _interval(line, shape):
        values = [line.project(Point(point))
                  for point in tuple(shape.exterior.coords)[:-1]]
        return min(values), max(values)

    def _runs(self, points):
        rows = {}
        for offset in range(0, len(points), 8):
            piece = points[offset:offset + 8]
            shape = _shape(piece)
            if shape is None:
                continue
            matches = self._query(shape)
            if not matches:
                continue
            # A C3 crossing can put one small return in two bands.  Bind it to
            # the exact line with the smallest maximum vertex residual.
            def residual(row):
                return max(Point(point).distance(row[2]) for point in piece)
            index, identifier, line = min(matches, key=residual)
            low, high = self._interval(line, shape)
            rows.setdefault(index, []).append(
                (low, high, offset // 8, identifier, residual((index, identifier, line))))
        accepted = []
        for index, intervals in rows.items():
            intervals.sort(key=lambda row: (row[0], row[1]))
            merged = []
            current = None
            for low, high, component, identifier, residual in intervals:
                if current is not None and low <= current['high'] + self.maximum_gap_m:
                    current['high'] = max(current['high'], high)
                    current['components'].append(component)
                    current['maximum_residual_m'] = max(
                        current['maximum_residual_m'], residual)
                else:
                    if current is not None:
                        merged.append(current)
                    current = dict(line_index=index, source_id=identifier,
                        low=low, high=high, components=[component],
                        maximum_residual_m=residual)
            if current is not None:
                merged.append(current)
            continuous = [dict(row, evidence_mode='CONTINUOUS_C3_RETURN')
                for row in merged
                if (row['high']-row['low']>=self.minimum_run_m and
                    len(row['components'])>=4)]
            if continuous:
                accepted.extend(continuous)
                continue
            # Short NGII physical features are split at map caps.  A line can
            # still be proved as infrastructure when BOTH fixed views observe
            # three separated stations across at least three Sonata lengths.
            # Sparse single-object support cannot satisfy this map-wide span.
            component_count = sum(len(row['components']) for row in merged)
            records = self._pinned_records()
            line = records[index][1]
            if (len(merged)>=3 and component_count>=6 and
                    line.length>=self.minimum_sparse_span_m and
                    merged[-1]['high']-merged[0]['low']>=
                        self.minimum_sparse_span_m):
                accepted.append(dict(line_index=index,
                    source_id=merged[0]['source_id'], low=merged[0]['low'],
                    high=merged[-1]['high'],
                    components=[component for row in merged
                                for component in row['components']],
                    maximum_residual_m=max(
                        row['maximum_residual_m'] for row in merged),
                    evidence_mode='SPARSE_PINNED_LINE_ANCHORS'))
        return tuple(accepted)

    def _current_track_shapes(self, track, source, current_piece_keys):
        # Never reclassify a proved moving/static actor.  This partition is
        # only for the unproved passenger prior that can be born from a thin
        # roadside surface before velocity exists.
        if (track.get('motion') != 'UNKNOWN' or
                track.get('velocity_valid') is True or
                track.get('missed') is not False or
                track.get('observed_ns') != source or
                track.get('state_source_ns') != source):
            return None
        # The complete source support is authoritative.  A tracker may expose
        # a narrower base subset for fitting; accepting only that subset could
        # hide a lane-interior/actor piece attached to the same hypothesis.
        pieces = track.get('source_footprints_raw') or ()
        shapes = tuple(_shape(piece) for piece in pieces)
        if (not shapes or any(shape is None for shape in shapes) or
                any(_piece_key(piece) not in current_piece_keys
                    for piece in pieces)):
            return None
        return shapes

    def _track_run(self, shapes, runs):
        records = self._pinned_records()
        for run in runs:
            line = records[run['line_index']][1]
            low = run['low'] - self.maximum_gap_m
            high = run['high'] + self.maximum_gap_m
            has_core_support = any(
                line.buffer(self.band_m + 1e-9).covers(shape)
                for shape in shapes)
            all_support_is_mapped = all(
                line.buffer(self.track_support_band_m + 1e-9).covers(shape)
                and (lambda interval:
                     interval[0] >= low and interval[1] <= high)(
                         self._interval(line, shape))
                for shape in shapes)
            if has_core_support and all_support_is_mapped:
                return run
        return None

    def _track_island(self, shapes):
        """Match current raw support to one pinned non-driving enclosure."""
        combined = unary_union(shapes)
        if combined.is_empty or not combined.is_valid:
            return None
        for source_ids, island in self._pinned_islands():
            support = island.buffer(self.island_support_padding_m + 1e-9)
            previously_proved = source_ids in self._proved_island_source_ids
            if ((len(shapes) >= 2 or previously_proved) and
                    support.covers(combined.centroid) and
                    all(support.covers(shape) and
                        shape.distance(island.boundary) <=
                            self.island_support_padding_m + 1e-9
                        for shape in shapes)):
                if len(shapes) >= 2:
                    self._proved_island_source_ids.add(source_ids)
                return dict(source_ids=source_ids, shape=island,
                    maximum_outside_area_m2=max(
                        shape.difference(island).area for shape in shapes),
                    evidence_mode=(
                        'PINNED_NEGATIVE_ISLAND_RAW_SUPPORT'
                        if len(shapes) >= 2 else
                        'PREVIOUSLY_PROVED_ISLAND_CURRENT_RAW_SUPPORT'))
        return None

    def _raw_island(self, shape):
        """Bind one current raw solid to pinned island boundary support.

        This grants no traffic permission and does not remove the current
        solid.  SceneMemory uses it only to avoid unioning repeated returns
        from the same permanent map structure into an ever-growing history.
        """
        for source_ids, island in self._pinned_islands():
            support = island.buffer(self.island_support_padding_m + 1e-9)
            if (support.covers(shape) and
                    shape.distance(island.boundary) <=
                        self.island_support_padding_m + 1e-9):
                return dict(source_ids=source_ids, shape=island,
                    maximum_outside_area_m2=shape.difference(island).area,
                    evidence_mode='PINNED_NEGATIVE_ISLAND_CURRENT_RAW')
        return None

    def filter_snapshot(self, value):
        """Return a shallow snapshot copy with only proved C3 tracks omitted."""
        if not isinstance(value, dict) or value.get('ready') is not True:
            return value
        source = value.get('source_stamp_ns')
        scene = value.get('observation_scene', {})
        points = scene.get('points') if isinstance(scene, dict) else None
        if (type(source) is not int or source <= 0 or
                scene.get('source_ns') != source or
                not isinstance(points, list) or len(points) % 8):
            return value
        runs = self._runs(points)
        islands = self._pinned_islands()
        if not runs and not islands:
            return value
        current_piece_keys = set()
        current_pieces = []
        for offset in range(0, len(points), 8):
            piece = points[offset:offset + 8]
            shape = _shape(piece)
            if shape is not None:
                current_piece_keys.add(_piece_key(piece))
                current_pieces.append((piece, shape))
        excluded = []
        retained = []
        used_islands = {}
        mapped_current_raw = []
        for piece, shape in current_pieces:
            island = self._raw_island(shape)
            if island is None:
                continue
            key = tuple(island['source_ids'])
            previous = used_islands.get(key)
            if previous is not None:
                island['maximum_outside_area_m2'] = max(
                    previous['maximum_outside_area_m2'],
                    island['maximum_outside_area_m2'])
            used_islands[key] = island
            mapped_current_raw.append(piece)
        for track in value.get('tracks', ()):
            shapes = self._current_track_shapes(
                track, source, current_piece_keys)
            if shapes is None:
                retained.append(track)
                continue
            island = self._track_island(shapes)
            if island is not None:
                key = tuple(island['source_ids'])
                used_islands[key] = island
                excluded.append(dict(track_id=track.get('id'),
                    source_ids=list(key),
                    evidence_mode=island['evidence_mode']))
                continue
            run = self._track_run(shapes, runs)
            if run is not None:
                excluded.append(dict(track_id=track.get('id'),
                    source_id=run['source_id'],
                    interval_m=[run['low'], run['high']],
                    evidence_mode=run['evidence_mode'],
                    run_span_m=run['high'] - run['low']))
                continue
            retained.append(track)
        if not excluded and not mapped_current_raw:
            return value
        records = self._pinned_records()
        proof = dict(basis=BASIS, source_ns=source,
            band_m=self.band_m, maximum_gap_m=self.maximum_gap_m,
            track_support_band_m=self.track_support_band_m,
            minimum_run_m=self.minimum_run_m,
            minimum_sparse_span_m=self.minimum_sparse_span_m,
            island_support_padding_m=self.island_support_padding_m,
            accepted_runs=[dict(source_id=row['source_id'],
                span_m=row['high'] - row['low'],
                interval_m=[row['low'], row['high']],
                line_coordinates=[list(point[:2]) for point in
                    records[row['line_index']][1].coords],
                component_count=len(row['components']),
                maximum_residual_m=row['maximum_residual_m'],
                evidence_mode=row['evidence_mode']) for row in runs],
            accepted_islands=[dict(source_ids=list(source_ids),
                ring_coordinates=[list(point[:2]) for point in
                    row['shape'].exterior.coords],
                hole_coordinates=[
                    [list(point[:2]) for point in interior.coords]
                    for interior in row['shape'].interiors],
                maximum_outside_area_m2=row['maximum_outside_area_m2'],
                evidence_mode=row['evidence_mode'])
                for source_ids, row in used_islands.items()],
            excluded_tracks=excluded,
            raw_collision_points_preserved=True,
            raw_collision_point_count=len(points),
            mapped_current_raw_footprints=[
                [list(point[:2]) for point in piece]
                for piece in mapped_current_raw],
            mapped_current_raw_collision_preserved=True,
            mapped_static_history_union_deduplicated=True,
            c3_physical_hard_gate_preserved=True,
            actor_api_used=False)
        return dict(value, tracks=retained,
            mapped_physical_infrastructure_nontraffic=proof)

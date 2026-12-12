"""Separate proved mapped C3 structure from transient traffic tracks.

The original LiDAR polygons are never removed.  A track is excluded from
traffic-state reasoning only when the current, coherent raw scene proves a
continuous return, independent paired-view anchors spread over one short
physical C3 line, or support contained by a pinned closed non-driving C3
island.  SceneMemory receives the same raw polygons as collision geometry,
while the original C3 whole-body gate remains installed in HDMapBoundaries.
"""
import math
import time

import numpy as np
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import unary_union
from shapely.prepared import prep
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


def _lazy_collision_shape(piece):
    """Decode the same convex footprint after NORMAL hull normalization.

    The coherent observation scene deliberately keeps its strict eight-point
    wire format and continues through ``_shape`` above.  NORMAL safety first
    applies ``obstacle_polygons()``, however, so the identical rectangle can
    reach the lazy, collision-only C3 proof as a three-to-eight vertex convex
    hull.  Requiring eight points here made map provenance depend on whether
    collinear edge midpoints survived that normalization.

    Accept only a finite, valid convex representation with no more vertices
    than the original footprint.  Every geometric C3 alignment, compactness,
    registration and whole-body gate below remains unchanged.
    """
    if (not isinstance(piece, (list, tuple)) or
            not 3 <= len(piece) <= 8):
        return None
    try:
        values = tuple((float(point[0]), float(point[1])) for point in piece)
    except (TypeError, ValueError, IndexError):
        return None
    if not all(math.isfinite(value) for point in values for value in point):
        return None
    result = Polygon(values)
    if result.is_empty or not result.is_valid or result.area <= 0.:
        return None
    return result if result.equals(result.convex_hull) else None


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
        self.body_width_m = float(body.width_m)
        self.compact_face_limit_m = .5 * self.body_length_m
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
        self._line_support = ()
        self._line_support_bounds = ()
        self._line_support_prepared = ()
        self._paired_anchor_support_prepared = ()
        self._paired_full_support_prepared = ()
        self._track_line_support = ()
        self._track_line_support_prepared = ()
        self._line_numeric = ()
        self._island_signature = None
        self._island_raw_records_ref = None
        self._island_records = ()
        self._island_support = ()
        self._island_support_bounds = ()
        self._island_support_prepared = ()
        self._island_tree = None
        self._island_by_geometry = {}
        self._proved_island_source_ids = set()
        self._closed_island_source_sets = ()
        self._closed_island_source_ids = frozenset()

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
            # The pinned map and both margins are immutable for this filter.
            # Rebuilding these exact GEOS buffers for every raw return made a
            # STATIC-only frame scale as returns x physical islands.
            self._line_support = tuple(
                line.buffer(self.band_m + 1e-9) for line in geometries)
            self._line_support_bounds = tuple(
                shape.bounds for shape in self._line_support)
            self._line_support_prepared = tuple(
                prep(shape) for shape in self._line_support)
            # These immutable prepared buffers are broad-phase supersets only;
            # the original exact ``line.distance`` threshold remains the
            # authority.  A small allowance covers GEOS' polygonal round-cap
            # approximation, so the broad phase cannot reject an admissible
            # exact-distance candidate near a line end.
            broad_slack=max(1e-3,.002*self.band_m)
            self._paired_anchor_support_prepared=tuple(prep(line.buffer(
                .5*self.band_m+broad_slack)) for line in geometries)
            self._paired_full_support_prepared=tuple(prep(line.buffer(
                self.band_m+broad_slack)) for line in geometries)
            self._track_line_support = tuple(
                line.buffer(self.track_support_band_m + 1e-9)
                for line in geometries)
            self._track_line_support_prepared = tuple(
                prep(shape) for shape in self._track_line_support)
            # Shapely 1.8 crosses the Python/GEOS boundary once for every
            # vertex projection and distance.  Cache immutable segment arrays
            # so the broad phase can find the same candidate line in one
            # vector operation; GEOS still supplies the authoritative extrema
            # used in every run/merge decision below.
            numeric=[]
            for line in geometries:
                coordinates=np.asarray(line.coords,dtype=float)
                deltas=coordinates[1:]-coordinates[:-1]
                lengths=np.hypot(deltas[:,0],deltas[:,1])
                if (len(coordinates)<2 or not np.isfinite(coordinates).all()
                        or not np.isfinite(lengths).all()
                        or np.any(lengths<=0.)):
                    numeric.append(None);continue
                cumulative=np.concatenate((np.zeros(1,dtype=float),
                    np.cumsum(lengths)))
                numeric.append((coordinates[:-1],deltas,lengths,
                    lengths*lengths,cumulative))
            self._line_numeric=tuple(numeric)
            self._island_signature = None
            self._island_raw_records_ref = None
            self._closed_island_source_sets=()
            self._closed_island_source_ids=frozenset()
        return self._records

    def _pinned_islands(self):
        """Return only loader-validated closed, centerline-free C3 islands."""
        physical = self._pinned_records()
        if not physical:
            return ()
        road = getattr(self.network, 'road_corridor', None)
        raw_records = getattr(road, '_surveyed_negative_islands', ())
        records = tuple(raw_records)
        signature = (id(road), len(records), self._signature)
        if (raw_records is self._island_raw_records_ref and
                signature == self._island_signature):
            return self._island_records
        # Fail closed on a malformed replacement instead of retaining source
        # membership cached from the previous immutable artifact.
        self._closed_island_source_sets=()
        self._closed_island_source_ids=frozenset()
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
        self._island_signature = signature
        self._island_raw_records_ref = raw_records
        self._island_records = tuple(result)
        self._island_support = tuple(
            shape.buffer(self.island_support_padding_m + 1e-9)
            for _, shape in self._island_records)
        self._island_support_bounds = tuple(
            shape.bounds for shape in self._island_support)
        self._island_support_prepared = tuple(
            prep(shape) for shape in self._island_support)
        self._island_tree = (STRtree(list(self._island_support))
            if self._island_support else None)
        self._island_by_geometry = {
            id(shape): index for index, shape in enumerate(self._island_support)}
        self._closed_island_source_sets=tuple(
            frozenset(source_ids) for source_ids,_ in self._island_records)
        self._closed_island_source_ids=frozenset(
            identifier for source_ids in self._closed_island_source_sets
            for identifier in source_ids)
        return self._island_records

    def _island_candidates(self, shape):
        """Return only bbox-overlapping pinned supports in artifact order."""
        islands = self._pinned_islands()
        if not islands or self._island_tree is None:
            return ()
        indices = set()
        for candidate in self._island_tree.query(shape):
            if hasattr(candidate, 'geom_type'):
                index = self._island_by_geometry.get(id(candidate))
                if index is None:
                    continue
            else:
                index = int(candidate)
            indices.add(index)
        return tuple((islands[index], self._island_support[index])
                     for index in sorted(indices))

    def _query(self, shape):
        records = self._pinned_records()
        if not records:
            return ()
        result = []
        # An expanded envelope is an exact broad-phase superset for a line
        # whose buffered support can cover ``shape``.  Keep the existing
        # cached support ``covers`` predicate as the final decision while
        # avoiding one GEOS buffer construction for every raw LiDAR piece.
        margin=self.band_m+1e-9;x0,y0,x1,y1=shape.bounds
        query=box(x0-margin,y0-margin,x1+margin,y1+margin)
        for candidate in self._tree.query(query):
            if hasattr(candidate, 'geom_type'):
                index = self._by_geometry.get(id(candidate))
                if index is None:
                    continue
            else:
                index = int(candidate)
            identifier, line = records[index]
            if self._line_support_prepared[index].covers(shape):
                result.append((index, identifier, line))
        return tuple(result)

    @staticmethod
    def _local_line_tangent(line, station):
        radius=min(.25,.25*line.length)
        first=line.interpolate(max(0.,station-radius))
        second=line.interpolate(min(line.length,station+radius))
        dx=second.x-first.x;dy=second.y-first.y
        length=math.hypot(dx,dy)
        return None if length<=1e-9 else (dx/length,dy/length)

    def _paired_physical_faces(self, shape, line_indices=None,
            line_residuals=None, line_exact=None):
        """Bind one compact return to two separated pinned C3 faces.

        A short curb/guardrail return need not form the four-body continuous
        run used to retire a synthetic traffic track.  It can nevertheless
        carry stronger map evidence: the exact polygon reaches the narrow
        anchor band of one independently pinned physical face and the full
        registration band of a second, locally parallel face.  A second
        admissible case is bounded by a loader-validated, centerline-free
        closed island: both opposing faces must then be reached within the
        existing pinned-line registration band.  Their closest
        stations must be farther apart than both line registration bands.
        This covers normal LiDAR/map registration offset without accepting a
        corner, one line, a vehicle-length side, or generic two-line
        proximity outside a proved physical enclosure.

        This proof never removes the raw polygon.  It only labels the duplicate
        physical-boundary representation so NORMAL can use the unchanged
        tracking margin while the original C3 whole-body gate remains active.
        """
        records=self._pinned_records()
        if not records or self._tree is None:return None
        if line_indices is None:
            indices=[]
            a,b,c,d=shape.bounds;margin=self.band_m+1e-9
            for candidate in self._tree.query(
                    box(a-margin,b-margin,c+margin,d+margin)):
                if hasattr(candidate,'geom_type'):
                    index=self._by_geometry.get(id(candidate))
                    if index is None:continue
                else:index=int(candidate)
                indices.append(index)
        else:
            indices=line_indices
        supplied_residuals=(dict(line_residuals)
            if line_residuals is not None else {})
        supplied_exact=(dict(line_exact) if line_exact is not None else {})
        nearby=[]
        for index in indices:
            if not 0<=index<len(records):continue
            identifier,line=records[index]
            residual=(supplied_residuals[index]
                if index in supplied_residuals else line.distance(shape))
            if residual<=self.band_m+1e-9:nearby.append(
                (index,identifier,line,float(residual),
                 supplied_exact[index] if index in supplied_exact else
                 line.intersects(shape)))
        anchor_band=.5*self.band_m
        self._pinned_islands()
        closed_island_sources=self._closed_island_source_sets
        closed_island_anchor=any(len({identifier for _,identifier,_,_,_
            in nearby if identifier in source_ids})>=2
            for source_ids in closed_island_sources)
        if (len({identifier for _,identifier,_,_,_ in nearby})<2 or
                (min((residual for *_,residual,_ in nearby),
                    default=math.inf)>anchor_band+1e-9 and
                 not closed_island_anchor)):
            return None
        # Minimum rotated rectangles are materially more expensive than the
        # STRtree/intersects broad phase.  Build one only after two distinct
        # physical faces have survived the exact join.
        rectangle=shape.minimum_rotated_rectangle
        if rectangle.geom_type!='Polygon':return None
        coordinates=list(rectangle.exterior.coords)[:4]
        edges=[math.dist(first,second) for first,second in
            zip(coordinates,coordinates[1:]+coordinates[:1])]
        if (len(edges)!=4 or max(edges,default=math.inf)>
                self.compact_face_limit_m+1e-9):
            return None
        candidates=[];centroid=shape.centroid
        for index,identifier,line,residual,exact in nearby:
            station=line.project(centroid)
            point=line.interpolate(station)
            tangent=self._local_line_tangent(line,station)
            if tangent is None:continue
            candidates.append((index,identifier,point,tangent,residual,exact))
        separation=2.*self.band_m
        alignment=math.cos(math.radians(20.))
        for position,first in enumerate(candidates):
            for second in candidates[position+1:]:
                if first[1]==second[1]:continue
                distance=first[2].distance(second[2])
                dot=abs(first[3][0]*second[3][0]+first[3][1]*second[3][1])
                exact_count=int(first[5])+int(second[5])
                minimum_residual=min(first[4],second[4])
                maximum_residual=max(first[4],second[4])
                same_closed_island=any(
                    {first[1],second[1]}<=source_ids
                    for source_ids in closed_island_sources)
                narrow_anchor=minimum_residual<=anchor_band+1e-9
                closed_island_band=(same_closed_island and
                    maximum_residual<self.band_m)
                if ((narrow_anchor or closed_island_band) and
                        distance>separation+1e-9 and dot>=alignment):
                    used_anchor=(self.band_m
                        if closed_island_band and not narrow_anchor
                        else anchor_band)
                    return dict(source_ids=tuple(sorted((first[1],second[1]))),
                        face_separation_m=float(distance),
                        minimum_face_separation_m=float(separation),
                        minimum_face_residual_m=minimum_residual,
                        maximum_face_residual_m=maximum_residual,
                        anchor_band_m=float(used_anchor),
                        exact_face_count=exact_count,
                        closed_island_pair_proof=bool(
                            closed_island_band and not narrow_anchor),
                        evidence_mode=(
                            'PINNED_C3_PAIRED_PHYSICAL_FACES_CURRENT_RAW'
                            if exact_count==2 else
                            'PINNED_C3_CLOSED_ISLAND_PAIRED_BAND_CURRENT_RAW'
                            if closed_island_band and not narrow_anchor else
                            'PINNED_C3_PAIRED_PHYSICAL_BAND_CURRENT_RAW'))
        return None

    def _paired_physical_faces_for_scene(self,current_pieces,current_bounds):
        """Bounded scene/C3 spatial join with one C3-tree query per source.

        Repeating ``self._tree.query`` for every raw polygon dominated dense
        normal-driving frames.  The relation is symmetric: first select the
        pinned lines whose registration bands touch the complete current
        scene, then reuse the already-decoded NumPy bounds to select current
        candidates for each local line.  Exact GEOS distance/intersection and
        the paired-face predicates remain authoritative.
        """
        records=self._pinned_records()
        if (not current_pieces or not records or self._tree is None or
                current_bounds.size==0):
            return {}
        shapes=[row[2] for row in current_pieces]
        margin=self.band_m+1e-9
        scene_box=box(float(np.min(current_bounds[:,0]))-margin,
            float(np.min(current_bounds[:,1]))-margin,
            float(np.max(current_bounds[:,2]))+margin,
            float(np.max(current_bounds[:,3]))+margin)
        local_indices=set()
        for candidate in self._tree.query(scene_box):
            if hasattr(candidate,'geom_type'):
                index=self._by_geometry.get(id(candidate))
                if index is None:continue
            else:index=int(candidate)
            if 0<=index<len(records):local_indices.add(index)
        # Each current-piece entry stores the exact residual already computed
        # by this scene join.  The paired-face proof consumes it directly
        # instead of crossing the Python/GEOS boundary for the same pair a
        # second time later in this source transaction.
        joined=[{} for _ in shapes]
        # First find only the narrow anchor-band join.  This admits the small
        # registration offset seen in MORAI without running the full C3 band
        # against every dense raw return.
        narrow_anchor_margin=.5*self.band_m+1e-9
        self._pinned_islands()
        closed_island_source_ids=self._closed_island_source_ids
        for index in sorted(local_indices):
            identifier,line=records[index]
            full_anchor=identifier in closed_island_source_ids
            anchor_margin=(self.band_m+1e-9 if full_anchor
                else narrow_anchor_margin)
            broad=(self._paired_full_support_prepared[index] if full_anchor
                else self._paired_anchor_support_prepared[index])
            a,b,c,d=line.bounds
            positions=np.flatnonzero(
                (current_bounds[:,2]>=a-anchor_margin)&
                (current_bounds[:,0]<=c+anchor_margin)&
                (current_bounds[:,3]>=b-anchor_margin)&
                (current_bounds[:,1]<=d+anchor_margin))
            for position in positions:
                position=int(position)
                shape=shapes[position]
                if not broad.intersects(shape):continue
                residual=line.distance(shape)
                if (residual<self.band_m if full_anchor else
                        residual<=anchor_margin):
                    joined[position][index]=float(residual)
        anchor_contact=np.fromiter((bool(indices) for indices in joined),
            dtype=bool,count=len(joined))
        if np.any(anchor_contact):
            # A far face may be under-sampled by less than the immutable map
            # registration band.  Run full-band distance only for pieces
            # already proved to reach one narrow anchor, never for the dense
            # complete scene.
            for index in sorted(local_indices):
                line=records[index][1]
                a,b,c,d=line.bounds
                positions=np.flatnonzero(anchor_contact&
                    (current_bounds[:,2]>=a-margin)&
                    (current_bounds[:,0]<=c+margin)&
                    (current_bounds[:,3]>=b-margin)&
                    (current_bounds[:,1]<=d+margin))
                for position in positions:
                    position=int(position)
                    if index in joined[position]:continue
                    shape=shapes[position]
                    if not self._paired_full_support_prepared[index].intersects(
                            shape):continue
                    residual=line.distance(shape)
                    if residual<self.band_m:
                        joined[position][index]=float(residual)
        result={}
        for shape,indices in zip(shapes,joined):
            if len(indices)<2:continue
            ordered=tuple(sorted(indices))
            paired=self._paired_physical_faces(shape,ordered,
                tuple((index,indices[index]) for index in ordered))
            if paired is not None:result[id(shape)]=paired
        # A 3 m world tile or the instantaneous LiDAR view can split the two
        # observed faces of one short curb/guardrail return into separate raw
        # polygons.  Requiring either fragment to reach both C3 faces makes
        # the classification flicker even though the combined current frame
        # contains the same map evidence.  Join only complementary narrow-
        # anchor fragments whose *combined* footprint remains shorter than
        # half a vehicle.  The aggregate is used for proof only: every raw
        # polygon remains an independent collision solid.
        anchor_positions=np.flatnonzero(anchor_contact)
        compact=self.compact_face_limit_m+1e-9
        for position_value in anchor_positions:
            position=int(position_value);shape=shapes[position]
            if id(shape) in result:continue
            own_ids={records[index][0] for index in joined[position]}
            if not own_ids:continue
            a,b,c,d=current_bounds[position]
            candidates=anchor_positions[
                (anchor_positions>position)&
                (current_bounds[anchor_positions,2]>=a-compact)&
                (current_bounds[anchor_positions,0]<=c+compact)&
                (current_bounds[anchor_positions,3]>=b-compact)&
                (current_bounds[anchor_positions,1]<=d+compact)]
            for other_value in candidates:
                other=int(other_value)
                other_ids={records[index][0] for index in joined[other]}
                # Each fragment must contribute a different mapped face.
                # This prevents a chain of same-face tiles from manufacturing
                # a paired-face result.
                if not (own_ids-other_ids and other_ids-own_ids):continue
                own_unique=tuple(index for index in joined[position]
                    if records[index][0] not in other_ids)
                other_unique=tuple(index for index in joined[other]
                    if records[index][0] not in own_ids)
                if (not any(self._line_support_prepared[index].covers(shape)
                            for index in own_unique) or
                        not any(self._line_support_prepared[index].covers(
                            shapes[other]) for index in other_unique)):
                    continue
                bounds=current_bounds[[position,other]]
                if (float(np.max(bounds[:,2])-np.min(bounds[:,0]))>compact or
                        float(np.max(bounds[:,3])-np.min(bounds[:,1]))>compact):
                    continue
                combined=unary_union((shape,shapes[other])).convex_hull
                if (combined.is_empty or combined.geom_type!='Polygon'):
                    continue
                indices=tuple(sorted(set(joined[position])|
                    set(joined[other])))
                residuals=tuple((index,min(
                    joined[position].get(index,math.inf),
                    joined[other].get(index,math.inf))) for index in indices)
                exact=tuple((index,
                    (index in joined[position] and
                     records[index][1].intersects(shape)) or
                    (index in joined[other] and
                     records[index][1].intersects(shapes[other])))
                    for index in indices)
                paired=self._paired_physical_faces(combined,indices,
                    residuals,exact)
                # Fragment aggregation is intentionally stricter than a
                # single coherent return: at least one observed fragment must
                # actually cross its pinned face.  Two merely nearby pieces
                # at an island cap or an adjacent obstacle cannot cross-bind.
                if paired is None or paired['exact_face_count']<1:continue
                paired=dict(paired,fragment_aggregate_proof=True,
                    fragment_count=2)
                result[id(shape)]=paired
                result.setdefault(id(shapes[other]),paired)
                break
        return result

    def single_physical_face_margin_proof(self,piece,
            observation_padding_m=0.):
        """Prove one compact collision candidate is one pinned C3 face.

        This is deliberately not part of the frame-wide classifier.  NORMAL
        invokes it lazily only for a raw solid already returned by its exact
        collision STRtree.  The raw solid and the C3 whole-body gate remain;
        the proof only avoids applying the generic obstacle reserve on top of
        the physical-boundary reserve for the same surveyed face.
        """
        if (not isinstance(observation_padding_m,(int,float)) or
                isinstance(observation_padding_m,bool) or
                not math.isfinite(observation_padding_m) or
                not 0.<=observation_padding_m<=.25):
            return None
        measurement_tolerance=float(observation_padding_m)
        shape=_lazy_collision_shape(piece)
        records=self._pinned_records()
        if shape is None or not records:return None
        # NORMAL's direct obstacle groups can contain a current main-LiDAR
        # footprint that is absent from the tracker's paired observation
        # scene.  Reuse the existing stronger two-face proof lazily for that
        # exact collision solid before considering the single-face fallback.
        # This preserves the same separation, parallelism, compactness and
        # registration-band gates used by the full scene classifier.
        paired=self._paired_physical_faces(shape)
        if paired is not None:
            return dict(paired,source_ids=list(paired['source_ids']),
                paired_evidence_mode=paired['evidence_mode'],
                observation_registration_tolerance_m=
                    float(observation_padding_m),
                raw_margin_only=True,lazy_conflict_only=True,
                evidence_mode='PINNED_C3_PAIRED_PHYSICAL_LAZY_RAW')
        rectangle=shape.minimum_rotated_rectangle
        if rectangle.geom_type!='Polygon':return None
        coordinates=list(rectangle.exterior.coords)[:4]
        vectors=[(second[0]-first[0],second[1]-first[1])
            for first,second in zip(
                coordinates,coordinates[1:]+coordinates[:1])]
        edges=[math.hypot(dx,dy) for dx,dy in vectors]
        if (len(edges)!=4 or max(edges,default=math.inf)>
                self.compact_face_limit_m+1e-9):return None
        major=max(range(4),key=edges.__getitem__)
        if edges[major]<=1e-9:return None
        direction=(vectors[major][0]/edges[major],
            vectors[major][1]/edges[major])
        alignment_limit=math.cos(math.radians(20.))
        width_limit=.5*self.body_width_m
        centroid=shape.centroid;vertices=tuple(shape.exterior.coords)[:-1]
        candidates=[]
        x0,y0,x1,y1=shape.bounds
        query=box(x0-measurement_tolerance,y0-measurement_tolerance,
            x1+measurement_tolerance,y1+measurement_tolerance)
        for candidate in self._tree.query(query):
            if hasattr(candidate,'geom_type'):
                index=self._by_geometry.get(id(candidate))
                if index is None:continue
            else:index=int(candidate)
            identifier,line=records[index]
            residual=line.distance(shape)
            if residual>measurement_tolerance+1e-9:continue
            tangent=self._local_line_tangent(line,line.project(centroid))
            if tangent is None:continue
            alignment=abs(direction[0]*tangent[0]+
                direction[1]*tangent[1])
            if alignment<alignment_limit:continue
            maximum=max(Point(point).distance(line) for point in vertices)
            # The source footprint is deliberately uninflated.  Permit only
            # the same bounded sensor/map registration allowance that NORMAL
            # will add to the collision solid.  The exact raw solid, tracking
            # reserve and whole-body C3 gate remain unchanged.
            if maximum>width_limit+measurement_tolerance+1e-9:continue
            candidates.append((maximum,residual,-alignment,identifier,
                alignment,line.intersects(shape)))
        if not candidates:return None
        maximum,residual,negative_alignment,identifier,alignment,exact=min(
            candidates)
        return dict(source_ids=[identifier],
            physical_face_maximum_residual_m=float(maximum),
            physical_face_width_limit_m=float(width_limit),
            observation_registration_tolerance_m=measurement_tolerance,
            physical_face_nearest_residual_m=float(residual),
            exact_face_intersection=bool(exact),
            physical_face_alignment_cos=float(alignment),
            physical_face_alignment_minimum_cos=float(alignment_limit),
            compact_face_limit_m=float(self.compact_face_limit_m),
            raw_margin_only=True,
            evidence_mode='PINNED_C3_SINGLE_PHYSICAL_FACE_MARGIN_LAZY_RAW')

    def unconditioned_moving_paired_raw_proof(self,track,source,
            current_piece_keys):
        """Prove a false moving prior is only two pinned C3 faces.

        Tracking remains authoritative for every road-conditioned actor.  A
        mature but never road-conditioned hypothesis may instead be generated
        by view-to-view motion of a fixed guardrail/curb return.  Reduce only
        that projection, and only when two or more exact same-source raw
        pieces jointly reach two separated, locally parallel C3 faces.  The
        current raw solids and whole-body C3 collision gate are retained.
        """
        if (not isinstance(track,dict) or
                track.get('motion')!='MOVING' or
                track.get('velocity_valid') is not True or
                track.get('usable') is not True or
                track.get('missed') is not False or
                track.get('road_motion_conditioned') is not False or
                track.get('observed_ns')!=source or
                track.get('state_source_ns')!=source or
                not isinstance(track.get('frames'),int) or
                track['frames']<5 or not isinstance(current_piece_keys,set)):
            return None
        pieces=track.get('source_footprints_raw')
        if not isinstance(pieces,(list,tuple)) or len(pieces)<2:return None
        shapes=[]
        for piece in pieces:
            if _piece_key(piece) not in current_piece_keys:return None
            shape=_shape(piece)
            if shape is None:return None
            shapes.append(shape)
        combined=unary_union(shapes).convex_hull
        if combined.is_empty or combined.geom_type!='Polygon':return None
        paired=self._paired_physical_faces(combined)
        if paired is None:return None
        records=self._pinned_records()
        source_ids=set(paired['source_ids'])
        lines=[line for identifier,line in records
            if identifier in source_ids]
        if len(lines)!=2:return None
        # Do not let a detached piece borrow the convex hull's map contact.
        # Each measured component must itself reach one of the same two
        # immutable registration bands.  Do not require every footprint
        # vertex to lie in one band: an eight-point convex return spanning the
        # two faces legitimately contains midpoint vertices in their gap.
        if any(min(line.distance(shape) for line in lines)>
                self.band_m+1e-9 for shape in shapes):
            return None
        return dict(paired,source_ids=tuple(sorted(source_ids)),
            source_ns=source,track_id=track.get('id'),
            raw_piece_count=len(pieces),raw_collision_preserved=True,
            c3_physical_hard_gate_preserved=True,
            road_motion_conditioned=False,
            evidence_mode='PINNED_C3_PAIRED_UNCONDITIONED_MOVING_RAW')

    @staticmethod
    def _interval(line, shape):
        values = [line.project(Point(point))
                  for point in tuple(shape.exterior.coords)[:-1]]
        return min(values), max(values)

    def _line_vertex_metrics(self,index,piece):
        """Return numeric point-to-line projections for GEOS call pruning.

        These values never decide whether support is mapped and are not
        emitted in a proof.  They identify only the vertices that can contain
        the exact extrema; the selected extrema are recomputed with the
        original GEOS ``distance``/``project`` operations in ``_runs``.
        """
        if not 0<=index<len(self._line_numeric):return None
        data=self._line_numeric[index]
        if data is None:return None
        starts,deltas,lengths,lengths_squared,cumulative=data
        try:points=np.asarray(piece,dtype=float)
        except (TypeError,ValueError):return None
        if points.shape!=(8,2) or not np.isfinite(points).all():return None
        relative=points[:,None,:]-starts[None,:,:]
        fractions=np.einsum('pse,se->ps',relative,deltas)/lengths_squared
        fractions=np.clip(fractions,0.,1.)
        nearest=starts[None,:,:]+fractions[:,:,None]*deltas[None,:,:]
        residual=points[:,None,:]-nearest
        distances_squared=np.einsum('pse,pse->ps',residual,residual)
        segments=np.argmin(distances_squared,axis=1)
        rows=np.arange(len(points))
        projections=(cumulative[segments]+
            fractions[rows,segments]*lengths[segments])
        distances=np.sqrt(np.maximum(0.,distances_squared[rows,segments]))
        return projections,distances

    def _line_vertex_metrics_batch(self,index,pieces):
        """Vectorize identical single-line metrics across current pieces."""
        if not 0<=index<len(self._line_numeric):return None
        data=self._line_numeric[index]
        if data is None:return None
        starts,deltas,lengths,lengths_squared,cumulative=data
        try:points=np.asarray(pieces,dtype=float)
        except (TypeError,ValueError):return None
        if (points.ndim!=3 or points.shape[1:]!=(8,2) or
                not np.isfinite(points).all()):return None
        output=[]
        # Bound the largest temporary while still amortizing NumPy setup.
        chunk=max(1,min(64,250_000//max(1,8*len(starts))))
        for offset in range(0,len(points),chunk):
            batch=points[offset:offset+chunk]
            flat=batch.reshape(-1,2)
            relative=flat[:,None,:]-starts[None,:,:]
            fractions=np.einsum(
                'pse,se->ps',relative,deltas)/lengths_squared
            fractions=np.clip(fractions,0.,1.)
            nearest=starts[None,:,:]+fractions[:,:,None]*deltas[None,:,:]
            residual=flat[:,None,:]-nearest
            distances_squared=np.einsum(
                'pse,pse->ps',residual,residual)
            segments=np.argmin(distances_squared,axis=1)
            rows=np.arange(len(flat))
            projections=(cumulative[segments]+
                fractions[rows,segments]*lengths[segments])
            distances=np.sqrt(np.maximum(
                0.,distances_squared[rows,segments]))
            projections=projections.reshape(-1,8)
            distances=distances.reshape(-1,8)
            output.extend(zip(projections,distances))
        return output

    @staticmethod
    def _near_extreme_indices(values,*,maximum):
        """Superset of numeric extreme vertices before exact GEOS replay."""
        extreme=(float(np.max(values)) if maximum else float(np.min(values)))
        # K-City coordinates are O(1e3 m); this bound is several orders above
        # double roundoff yet far below every physical/run tolerance.
        return np.flatnonzero(
            values>=extreme-1e-7 if maximum else values<=extreme+1e-7)

    def _runs(self, points, current_pieces=None, current_bounds=None):
        started=time.perf_counter();mark=started
        rows = {}
        if current_pieces is None:
            current_pieces=[]
            for offset in range(0,len(points),8):
                piece=points[offset:offset+8];shape=_shape(piece)
                if shape is not None:
                    current_pieces.append((offset//8,piece,shape,
                                           _piece_key(piece)))
        if not current_pieces:
            self._runs_timing_ms=dict(total=(time.perf_counter()-started)*1000.)
            return ()
        records = self._pinned_records()
        if not records:
            self._runs_timing_ms=dict(total=(time.perf_counter()-started)*1000.)
            return ()
        # Reverse only the spatial broad phase.  A buffered C3 line that can
        # cover a current piece must intersect that piece's envelope, so one
        # query per nearby line is an exact superset of the previous one query
        # per raw return.  The unchanged cached-support ``covers`` predicate
        # below remains the authority.
        shapes = [row[2] for row in current_pieces]
        if (not isinstance(current_bounds,np.ndarray) or
                current_bounds.shape!=(len(shapes),4)):
            current_bounds=np.asarray(
                [shape.bounds for shape in shapes],dtype=float)
        x0,y0=np.min(current_bounds[:,:2],axis=0)
        x1,y1=np.max(current_bounds[:,2:],axis=0)
        margin = self.band_m + 1e-9
        nearby_indices = set()
        for candidate in self._tree.query(box(
                x0-margin, y0-margin, x1+margin, y1+margin)):
            if hasattr(candidate, 'geom_type'):
                index = self._by_geometry.get(id(candidate))
                if index is None:
                    continue
            else:
                index = int(candidate)
            nearby_indices.add(index)
        candidate_query_ms=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        candidate_indices = [[] for _ in current_pieces]
        for index in sorted(nearby_indices):
            a,b,c,d=self._line_support_bounds[index]
            positions=np.flatnonzero(
                (current_bounds[:,2]>=a)&(current_bounds[:,0]<=c)&
                (current_bounds[:,3]>=b)&(current_bounds[:,1]<=d))
            prepared=self._line_support_prepared[index]
            for position in positions:
                position=int(position)
                if prepared.covers(shapes[position]):
                    candidate_indices[position].append(index)
        support_ms=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        single_metrics={}
        single_positions={}
        for position,indices in enumerate(candidate_indices):
            if (len(indices)==1 and
                    self._line_numeric[indices[0]] is not None):
                single_positions.setdefault(indices[0],[]).append(position)
        for index,positions in single_positions.items():
            metrics=self._line_vertex_metrics_batch(
                index,[current_pieces[position][1]
                       for position in positions])
            if metrics is not None:
                single_metrics.update(zip(positions,metrics))
        batch_ms=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        for position,(component,piece,shape,_) in enumerate(current_pieces):
            indices = candidate_indices[position]
            if not indices:
                continue
            # The overwhelming normal-road case has one exact support line.
            # No line-selection predicate exists to change in that case, so
            # consume the vector projection directly instead of crossing the
            # Python/GEOS boundary for the same eight vertices again.  The
            # authoritative cached-support ``covers`` check already passed.
            # Multi-line crossings retain the original exact GEOS tie path.
            metric=single_metrics.get(position)
            if len(indices)==1 and metric is not None:
                index=indices[0];identifier,_=records[index]
                projections,distances=metric
                rows.setdefault(index,[]).append((
                    float(np.min(projections)),float(np.max(projections)),
                    component,identifier,float(np.max(distances))))
                continue
            metrics=[self._line_vertex_metrics(index,piece)
                     for index in indices]
            # A C3 crossing can put one small return in two bands.  Bind it to
            # the exact line with the smallest maximum vertex residual.
            residuals=[]
            for index,metric in zip(indices,metrics):
                line=records[index][1]
                if metric is None:
                    residuals.append(max(Point(point).distance(line)
                        for point in piece));continue
                candidates=self._near_extreme_indices(
                    metric[1],maximum=True)
                residuals.append(max(Point(piece[int(vertex)]).distance(line)
                    for vertex in candidates))
            selected = min(range(len(indices)), key=residuals.__getitem__)
            minimum = residuals[selected]
            if residuals.count(minimum) > 1:
                # Preserve the old STRtree tie order at a physical-line
                # crossing.  The extra per-piece query is limited to the rare
                # exact-residual tie and keeps output/proof ordering stable.
                tied = {index for index, residual in zip(indices, residuals)
                        if residual == minimum}
                original = self._query(shape)
                index = next(row[0] for row in original
                             if row[0] in tied)
                selected = indices.index(index)
            else:
                index = indices[selected]
            identifier, line = records[index]
            metric=metrics[indices.index(index)]
            if metric is None:
                projected=[line.project(Point(point)) for point in piece]
                low,high=min(projected),max(projected)
            else:
                low=min(line.project(Point(piece[int(vertex)]))
                    for vertex in self._near_extreme_indices(
                        metric[0],maximum=False))
                high=max(line.project(Point(piece[int(vertex)]))
                    for vertex in self._near_extreme_indices(
                        metric[0],maximum=True))
            rows.setdefault(index, []).append(
                (low, high, component, identifier,
                 residuals[selected]))
        classify_ms=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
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
        self._runs_timing_ms=dict(candidate_query=candidate_query_ms,
            support=support_ms,batch_projection=batch_ms,
            classify=classify_ms,merge=(time.perf_counter()-mark)*1000.,
            nearby_lines=len(nearby_indices),
            supported_pieces=sum(bool(indices) for indices in candidate_indices),
            single_line_pieces=len(single_metrics),
            multi_line_pieces=sum(len(indices)>1
                for indices in candidate_indices),
            total=(time.perf_counter()-started)*1000.)
        return tuple(accepted)

    def _raw_islands(self, current_pieces, current_bounds=None):
        """Return each piece's first exact island match in artifact order."""
        started=time.perf_counter();mark=started
        islands = self._pinned_islands()
        if not islands or not current_pieces:
            self._raw_islands_timing_ms=dict(
                total=(time.perf_counter()-started)*1000.)
            return (None,) * len(current_pieces)
        shapes = [row[2] for row in current_pieces]
        if (not isinstance(current_bounds,np.ndarray) or
                current_bounds.shape!=(len(shapes),4)):
            current_bounds=np.asarray(
                [shape.bounds for shape in shapes],dtype=float)
        matches = [None] * len(shapes)
        x0,y0=np.min(current_bounds[:,:2],axis=0)
        x1,y1=np.max(current_bounds[:,2:],axis=0)
        nearby_indices=set()
        for candidate in self._island_tree.query(box(x0,y0,x1,y1)):
            if hasattr(candidate,'geom_type'):
                index=self._island_by_geometry.get(id(candidate))
                if index is None:continue
            else:
                index=int(candidate)
            if 0<=index<len(islands):nearby_indices.add(index)
        broad_ms=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        # This is the exact inverse of ``_island_candidates(shape)``: iterate
        # islands in the same artifact order, use the tree only for bbox
        # candidates, and retain the original covers/distance proof.  Query
        # the immutable island index with the complete current-scene envelope
        # first; an island support that can cover any piece must occur in this
        # exact broad-phase superset.
        for index in sorted(nearby_indices):
            source_ids,island=islands[index]
            support = self._island_support[index]
            a,b,c,d=self._island_support_bounds[index]
            positions=np.flatnonzero(
                (current_bounds[:,2]>=a)&(current_bounds[:,0]<=c)&
                (current_bounds[:,3]>=b)&(current_bounds[:,1]<=d))
            prepared=self._island_support_prepared[index]
            for position in positions:
                position=int(position)
                if matches[position] is not None:
                    continue
                shape = shapes[position]
                if (prepared.covers(shape) and
                        shape.distance(island.boundary) <=
                            self.island_support_padding_m + 1e-9):
                    matches[position] = dict(source_ids=source_ids,
                        shape=island,
                        maximum_outside_area_m2=
                            shape.difference(island).area,
                        evidence_mode=
                            'PINNED_NEGATIVE_ISLAND_CURRENT_RAW')
        self._raw_islands_timing_ms=dict(broad_phase=broad_ms,
            exact=(time.perf_counter()-mark)*1000.,
            nearby_islands=len(nearby_indices),
            matched_pieces=sum(match is not None for match in matches),
            total=(time.perf_counter()-started)*1000.)
        return tuple(matches)

    def _current_track_shapes(self, track, source, current_piece_keys,
                              current_shapes_by_key=None):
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
        if current_shapes_by_key is None:
            shapes = tuple(_shape(piece) for piece in pieces)
        else:
            shapes = tuple(current_shapes_by_key.get(_piece_key(piece))
                           for piece in pieces)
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
                self._line_support_prepared[run['line_index']].covers(shape)
                for shape in shapes)
            all_support_is_mapped = all(
                self._track_line_support_prepared[
                    run['line_index']].covers(shape)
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
        for (source_ids, island), support in self._island_candidates(combined):
            previously_proved = source_ids in self._proved_island_source_ids
            opposing_boundaries = (len(shapes) == 1 and
                self._opposing_island_boundaries(shapes[0], source_ids))
            if ((len(shapes) >= 2 or previously_proved or
                    opposing_boundaries) and
                    support.covers(combined.centroid) and
                    all(support.covers(shape) and
                        shape.distance(island.boundary) <=
                            self.island_support_padding_m + 1e-9
                        for shape in shapes)):
                if len(shapes) >= 2 or opposing_boundaries:
                    self._proved_island_source_ids.add(source_ids)
                return dict(source_ids=source_ids, shape=island,
                    maximum_outside_area_m2=max(
                        shape.difference(island).area for shape in shapes),
                    evidence_mode=(
                        'PINNED_NEGATIVE_ISLAND_RAW_SUPPORT'
                        if len(shapes) >= 2 else
                        'PINNED_NEGATIVE_ISLAND_OPPOSING_BOUNDARIES'
                        if opposing_boundaries else
                        'PREVIOUSLY_PROVED_ISLAND_CURRENT_RAW_SUPPORT'))
        return None

    def _opposing_island_boundaries(self, shape, source_ids):
        """Prove one return bridges two separated sides of one C3 island.

        A single lane-side face is deliberately insufficient.  The return
        must lie within the unchanged quarter-metre registration margin of
        two pinned source lines whose closest stations at this return are
        themselves more than two margins apart.  Shared cap/side corners
        therefore cannot establish the proof, while a return across both
        sides of a narrow closed physical island can.  Current raw collision
        geometry and the C3 whole-body gate remain unchanged.
        """
        records = self._pinned_records()
        identifiers = set(source_ids)
        centroid = shape.centroid
        stations = []
        tolerance = self.island_support_padding_m + 1e-9
        for identifier, line in records:
            if identifier not in identifiers or shape.distance(line) > tolerance:
                continue
            stations.append(line.interpolate(line.project(centroid)))
        separation = 2. * self.island_support_padding_m
        return any(first.distance(second) > separation + 1e-9
                   for position, first in enumerate(stations)
                   for second in stations[position + 1:])

    def _raw_island(self, shape):
        """Bind one current raw solid to pinned island boundary support.

        This grants no traffic permission and does not remove the current
        solid.  SceneMemory uses it only to avoid unioning repeated returns
        from the same permanent map structure into an ever-growing history.
        """
        for (source_ids, island), support in self._island_candidates(shape):
            if (support.covers(shape) and
                    shape.distance(island.boundary) <=
                        self.island_support_padding_m + 1e-9):
                return dict(source_ids=source_ids, shape=island,
                    maximum_outside_area_m2=shape.difference(island).area,
                    evidence_mode='PINNED_NEGATIVE_ISLAND_CURRENT_RAW')
        return None

    def filter_snapshot(self, value, *, require_historical_runs=False):
        """Return a shallow snapshot copy with only proved C3 tracks omitted."""
        started=time.perf_counter();mark=started;timing={}
        if not isinstance(value, dict) or value.get('ready') is not True:
            self.timing_ms=dict(early='NOT_READY',
                total=(time.perf_counter()-started)*1000.)
            return value
        source = value.get('source_stamp_ns')
        scene = value.get('observation_scene', {})
        points = scene.get('points') if isinstance(scene, dict) else None
        if (type(source) is not int or source <= 0 or
                scene.get('source_ns') != source or
                not isinstance(points, list) or len(points) % 8):
            self.timing_ms=dict(early='INVALID_SOURCE',
                total=(time.perf_counter()-started)*1000.)
            return value
        # Decode and validate each current piece once.  Runs, island binding
        # and track ownership consume these same immutable GEOS objects.
        current_piece_keys=set();current_pieces=[]
        for offset in range(0,len(points),8):
            piece=points[offset:offset+8];shape=_shape(piece)
            if shape is None:continue
            key=_piece_key(piece);current_piece_keys.add(key)
            current_pieces.append((offset//8,piece,shape,key))
        timing['decode_current']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        current_shapes_by_key={row[3]:row[2] for row in current_pieces}
        current_bounds=np.asarray(
            [row[2].bounds for row in current_pieces],dtype=float)
        track_rows=[]
        for track in value.get('tracks', ()):
            shapes=self._current_track_shapes(track,source,
                current_piece_keys,current_shapes_by_key)
            track_rows.append((track,shapes))
        islands = self._pinned_islands()
        excluded = []
        retained = []
        used_islands = {}
        mapped_current_raw = []
        mapped_current_keys = set()
        raw_islands = self._raw_islands(current_pieces,current_bounds)
        for (_,piece,shape,_), island in zip(current_pieces, raw_islands):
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
            mapped_current_keys.add(_piece_key(piece))
        timing['raw_islands']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        timing['raw_islands_detail']=dict(
            getattr(self,'_raw_islands_timing_ms',{}))
        track_islands=[
            self._track_island(shapes) if shapes is not None else None
            for _,shapes in track_rows]
        paired_by_shape_identity=self._paired_physical_faces_for_scene(
            current_pieces,current_bounds)
        paired_faces=[]
        for _,piece,shape,piece_key in current_pieces:
            paired=paired_by_shape_identity.get(id(shape))
            if paired is None:continue
            paired_faces.append(dict(paired,
                source_ids=list(paired['source_ids']),footprint=[
                    list(point[:2]) for point in piece]))
            if (paired.get('raw_margin_only') is not True and
                    piece_key not in mapped_current_keys):
                mapped_current_raw.append(piece)
                mapped_current_keys.add(piece_key)
        timing['paired_physical_faces']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        # Island ownership is the first authoritative classifier in the
        # original decision order.  Resolve it before scanning every current
        # return against all pinned C3 lines.  If every eligible UNKNOWN is
        # already bound to one immutable non-driving island, line runs cannot
        # change the excluded-track result and are not decoded by SceneMemory
        # (there is no active line source id).  Current raw collision geometry
        # and the exact island covers/distance predicates remain unchanged.
        track_paired_faces=[];unresolved_current_unknown=False
        for (_,shapes),island in zip(track_rows,track_islands):
            paired=None
            if shapes is not None and island is None:
                # ``_current_track_shapes`` returns the exact objects decoded
                # above. Reuse their paired-face result instead of repeating
                # the same two-line GEOS queries for every track owner.
                matches=[paired_by_shape_identity.get(id(shape))
                    for shape in shapes]
                if (matches and all(match is not None and
                        match.get('raw_margin_only') is not True
                        for match in matches) and
                        len({match['source_ids'] for match in matches})==1):
                    paired=matches[0]
            track_paired_faces.append(paired)
            if shapes is not None and island is None and paired is None:
                unresolved_current_unknown=True
        runs_required=bool(unresolved_current_unknown or require_historical_runs)
        runs=(self._runs(points,current_pieces,current_bounds)
            if runs_required else ())
        timing['runs']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        timing['runs_detail']=(dict(getattr(self,'_runs_timing_ms',{}))
            if runs_required else {})
        timing['runs_required']=runs_required
        if not runs and not islands and not paired_faces:
            timing['total']=(time.perf_counter()-started)*1000.;self.timing_ms=timing
            return value
        for (track,shapes),island,paired in zip(
                track_rows,track_islands,track_paired_faces):
            if shapes is None:
                retained.append(track)
                continue
            if island is not None:
                key = tuple(island['source_ids'])
                used_islands[key] = island
                excluded.append(dict(track_id=track.get('id'),
                    source_ids=list(key),
                    evidence_mode=island['evidence_mode']))
                continue
            if paired is not None:
                excluded.append(dict(track_id=track.get('id'),
                    source_ids=list(paired['source_ids']),
                    face_separation_m=paired['face_separation_m'],
                    evidence_mode=paired['evidence_mode']))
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
        timing['tracks']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        # A retained historical UNKNOWN may become missed while no current
        # tracker row is eligible for exclusion.  The caller explicitly asks
        # for runs in that case so SceneMemory can bind the missed record's
        # last measured raw support to this fresh complete-scene proof instead
        # of expanding an unbounded synthetic covariance projection.
        if (not excluded and not mapped_current_raw and not paired_faces and
                not (require_historical_runs and runs)):
            timing['total']=(time.perf_counter()-started)*1000.;self.timing_ms=timing
            return value
        records = self._pinned_records()
        proof = dict(basis=BASIS, source_ns=source,
            band_m=self.band_m, maximum_gap_m=self.maximum_gap_m,
            track_support_band_m=self.track_support_band_m,
            compact_face_limit_m=self.compact_face_limit_m,
            physical_face_width_limit_m=.5*self.body_width_m,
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
            accepted_paired_physical_faces=paired_faces,
            excluded_tracks=excluded,
            historical_unknown_runs_requested=bool(
                require_historical_runs and runs),
            raw_collision_points_preserved=True,
            raw_collision_point_count=len(points),
            mapped_current_raw_footprints=[
                [list(point[:2]) for point in piece]
                for piece in mapped_current_raw],
            mapped_current_raw_collision_preserved=True,
            mapped_static_history_union_deduplicated=True,
            c3_physical_hard_gate_preserved=True,
            actor_api_used=False)
        timing['proof']=(time.perf_counter()-mark)*1000.
        timing['total']=(time.perf_counter()-started)*1000.;self.timing_ms=timing
        return dict(value, tracks=retained,
            mapped_physical_infrastructure_nontraffic=proof)

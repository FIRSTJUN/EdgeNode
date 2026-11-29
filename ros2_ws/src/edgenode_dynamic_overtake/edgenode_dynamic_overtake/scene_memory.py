"""Separate source-owned vehicle observations from persistent static memory.

Every latest raw return remains an immediate collision solid. Static history
uses the complete paired LiDAR frame, excluding only pieces positively owned
by a sensor track in that exact source frame. Missing vehicle tracks remain
uncertain solids until behind Ego; expiration is never a free-space claim.
"""
import math
from shapely.geometry import Polygon,Point,GeometryCollection,LineString
from shapely.strtree import STRtree
from shapely.ops import unary_union
from .static_memory import DStaticObservationMemory
from .geometry_ops import inflate
from .traffic import projected_piece
from .mapped_infrastructure import BASIS as MAPPED_INFRASTRUCTURE_BASIS


def _moving_owner(track):
    missed=track.get('missed') is True
    if (track.get('motion') != 'MOVING' or
            (not missed and not track.get('usable')) or
            not track.get('road_motion_conditioned', False) or
            track.get('velocity_valid') is not True or
            not isinstance(track.get('frames'), int) or
            track['frames'] < 10 or
            not isinstance(track.get('motion_sigma_mps'), (int, float)) or
            not math.isfinite(track['motion_sigma_mps']) or
            track['motion_sigma_mps'] > .3):
        return False
    if missed:
        age=track.get('age_s')
        if (isinstance(age,bool) or type(age) not in (int,float) or
                not math.isfinite(age) or not 0.<=age<=1.2):
            return False
    return True


def _mature_moving(track):
    return not track.get('missed') and _moving_owner(track)


def _mature_measured_moving(track):
    """Mature measured motion for identity only, without lane authority."""
    velocity=track.get('velocity_xy_mps')
    sigma=track.get('motion_sigma_mps')
    return bool(track.get('motion')=='MOVING' and track.get('usable') and
        track.get('missed') is False and track.get('velocity_valid') is True and
        isinstance(track.get('frames'),int) and track['frames']>=25 and
        isinstance(sigma,(int,float)) and not isinstance(sigma,bool) and
        math.isfinite(sigma) and sigma<=.15 and
        isinstance(velocity,(list,tuple)) and len(velocity)==2 and
        all(isinstance(value,(int,float)) and not isinstance(value,bool) and
            math.isfinite(value) for value in velocity) and
        math.hypot(*velocity)>.3)


def _coincident_body(first_track, second_track, maximum_delay_ns,*,symmetric=False):
    if (not first_track.get('source_footprints_raw') or
            not second_track.get('source_footprints_raw')):
        return False
    current_ns=first_track.get('observed_ns');previous_ns=second_track.get('observed_ns')
    delay=current_ns-previous_ns if (type(current_ns) is int and
        type(previous_ns) is int) else None
    if (delay is None or (abs(delay)>maximum_delay_ns if symmetric else
            not 0<=delay<=maximum_delay_ns)):
        return False
    values=[]
    for track in (first_track, second_track):
        center=track.get('center_xy')
        length=track.get('vehicle_length_model_m');width=track.get('vehicle_width_model_m')
        heading=track.get('heading_rad')
        if (not isinstance(center, (list, tuple)) or len(center) != 2 or
                any(isinstance(v, bool) or not isinstance(v, (int, float)) or
                    not math.isfinite(v) for v in (*center, length, width, heading)) or
                length <= 0. or width <= 0.):
            return False
        values.append((center, length, width, heading))
    first,second=values
    if (abs(first[1]-second[1]) > .3 or abs(first[2]-second[2]) > .3 or
            math.hypot(first[0][0]-second[0][0], first[0][1]-second[0][1]) >
            min(first[1], second[1])/2.+.5):
        return False
    heading_delta=abs(math.atan2(math.sin(first[3]-second[3]),
                                 math.cos(first[3]-second[3])))
    return heading_delta <= math.radians(15.)


def _coincident_motion(first_track, second_track, maximum_delay_ns):
    if not _coincident_body(first_track,second_track,maximum_delay_ns):
        return False
    velocities=[]
    for track in (first_track,second_track):
        velocity=track.get('velocity_xy_mps')
        if (not isinstance(velocity,(list,tuple)) or len(velocity)!=2 or
                any(isinstance(v,bool) or not isinstance(v,(int,float)) or
                    not math.isfinite(v) for v in velocity)):
            return False
        velocities.append(velocity)
    first,second=velocities
    first_speed=math.hypot(*first);second_speed=math.hypot(*second)
    if first_speed <= .3 or second_speed <= .3:
        return False
    alignment=((first[0]*second[0]+first[1]*second[1])/
               (first_speed*second_speed))
    return alignment >= math.cos(math.radians(20.))


def _same_vehicle_split(mature, partial):
    """Prove a short missed UNKNOWN birth duplicates a mature moving body.

    The raw collision pieces are never removed.  This predicate only prevents
    a second long-lived vehicle-memory envelope when two tracker IDs occupy a
    physically impossible same-body pose in the same source session.
    """
    if not _moving_owner(mature):return False
    if (partial.get('motion') != 'UNKNOWN' or
            partial.get('usable') or partial.get('velocity_valid') is not False or
            not isinstance(partial.get('frames'), int) or
            not 1 <= partial['frames'] <= 20):
        return False
    if partial.get('missed'):
        age=partial.get('age_s')
        if (isinstance(age,bool) or type(age) not in (int,float) or
                not math.isfinite(age) or not 0.<=age<=1.2):
            return False
    # A new unusable UNKNOWN track has no valid velocity by definition.  The
    # mature owner supplies motion; impossible same-body pose, model, heading
    # and source time prove the split.  Current raw collision pieces remain.
    return _coincident_body(mature,partial,1_200_000_000,symmetric=True)


def moving_same_body_split_owners(tracks):
    """Map each proven short UNKNOWN duplicate to its moving owner ID."""
    mature=[track for track in tracks if _moving_owner(track)]
    result={}
    for track in tracks:
        for owner in mature:
            if (owner.get('id')!=track.get('id') and
                    _same_vehicle_split(owner,track)):
                result[track.get('id')]=owner.get('id');break
    return result


def moving_same_body_split_ids(tracks):
    """Return only short UNKNOWN births proven to duplicate a moving body."""
    return set(moving_same_body_split_owners(tracks))


def _same_split_alias(record,track,owners):
    """Retain a proven split through one alternating fresh face.

    The current UNKNOWN face must stay coincident with its previously proven
    face, keep the same tracker identity and remain bound to the same mature
    moving owner.  Current raw geometry is still checked independently.
    """
    if (not isinstance(record,dict) or
            record.get('kind')!='same_body_split' or
            track.get('motion')!='UNKNOWN' or track.get('usable') or
            track.get('velocity_valid') is not False or track.get('missed') or
            not isinstance(track.get('frames'),int) or
            not 1<=track['frames']<=20):
        return False
    owner=owners.get(record.get('owner_id'))
    return bool(owner is not None and _moving_owner(owner) and
        _coincident_body(track,record.get('last_track',{}),
                         1_200_000_000,symmetric=True))


def _same_vehicle_handoff(mature, previous):
    if not isinstance(previous,dict):return False
    if not _mature_moving(mature):return False
    if (previous.get('motion') != 'MOVING' or previous.get('missed') or
            not previous.get('usable') or
            previous.get('velocity_valid') is not True or
            not isinstance(previous.get('frames'), int) or previous['frames'] < 10 or
            not isinstance(previous.get('motion_sigma_mps'), (int, float)) or
            not math.isfinite(previous['motion_sigma_mps']) or
            previous['motion_sigma_mps'] > .3):
        return False
    return _coincident_motion(mature,previous,2_500_000_000)


def _unknown_alias_observation(track):
    """An exact measured UNKNOWN face that may establish an identity edge."""
    return bool(track.get('motion')=='UNKNOWN' and
        track.get('missed') is False and not track.get('usable') and
        track.get('velocity_valid') is False and
        isinstance(track.get('frames'),int) and 1<=track['frames']<=20 and
        track.get('source_footprints_raw'))


def _same_source_unknown_alias(first,second):
    """Prove that a newly born ID is an overlapping face of another ID."""
    first_id=first.get('id');second_id=second.get('id')
    return bool(type(first_id) is int and type(second_id) is int and
        first_id!=second_id and _unknown_alias_observation(first) and
        _unknown_alias_observation(second) and
        (first.get('frames')==1 or second.get('frames')==1) and
        _coincident_body(first,second,0,symmetric=True))


def _mature_matches_birth(mature,record):
    """Keep a mature identity tied to its original model and tracker ID."""
    if not _mature_measured_moving(mature) or not isinstance(record,dict):
        return False
    birth=record.get('first_observed_track')
    if (not isinstance(birth,dict) or birth.get('id')!=mature.get('id') or
            not _unknown_alias_observation(birth) or
            not 1<=birth.get('frames',0)<=3):
        return False
    values=[]
    for track in (mature,birth):
        length=track.get('vehicle_length_model_m')
        width=track.get('vehicle_width_model_m');heading=track.get('heading_rad')
        if any(isinstance(value,bool) or not isinstance(value,(int,float)) or
                not math.isfinite(value) for value in (length,width,heading)):
            return False
        values.append((length,width,heading))
    current,initial=values
    heading_delta=abs(math.atan2(math.sin(current[2]-initial[2]),
        math.cos(current[2]-initial[2])))
    return (abs(current[0]-initial[0])<=.3 and
        abs(current[1]-initial[1])<=.3 and
        heading_delta<=math.radians(15.))


def _short_uncertain_moving_alias(track):
    """A split face that vanished before it established moving identity."""
    sigma=track.get('motion_sigma_mps');velocity=track.get('velocity_xy_mps')
    return bool(track.get('motion')=='MOVING' and
        track.get('missed') is False and
        track.get('velocity_valid') is True and
        not track.get('road_motion_conditioned',False) and
        isinstance(track.get('frames'),int) and 1<=track['frames']<10 and
        isinstance(sigma,(int,float)) and not isinstance(sigma,bool) and
        math.isfinite(sigma) and sigma>.3 and
        isinstance(velocity,(list,tuple)) and len(velocity)==2 and
        all(isinstance(value,(int,float)) and not isinstance(value,bool) and
            math.isfinite(value) for value in velocity) and
        math.hypot(*velocity)>.3 and track.get('source_footprints_raw'))


def _stale_unknown_alias_record(record):
    if not isinstance(record,dict) or record.get('motion') not in (
            'UNKNOWN','MOVING'):
        return False
    first=record.get('first_observed_track')
    last=record.get('last_observed_track')
    return bool(_unknown_alias_observation(first) and
        (_unknown_alias_observation(last) or
         _short_uncertain_moving_alias(last)))


def _connected_alias_ids(session,owner_id,edges):
    connected={owner_id};changed=True
    while changed:
        changed=False
        for edge in edges:
            if edge[0]!=session:continue
            first,second=edge[1:]
            if first in connected and second not in connected:
                connected.add(second);changed=True
            elif second in connected and first not in connected:
                connected.add(first);changed=True
    return connected


def _same_unknown_birth_alias(mature,owner_record,alias_record):
    """Prove a vanished one-frame UNKNOWN was the mature ID's duplicate.

    Both IDs must have been born at the exact same source in an impossible
    overlapping same-body pose.  One of those exact IDs must then mature into
    stable measured motion.  Road/lane conditioning is deliberately not used
    as identity evidence; current raw solids remain collision inputs and this
    predicate grants no lane or motion permission.
    """
    if not _mature_matches_birth(mature,owner_record):return False
    if not isinstance(owner_record,dict) or not isinstance(alias_record,dict):
        return False
    owner=owner_record.get('first_observed_track')
    alias=alias_record.get('first_observed_track')
    if not isinstance(owner,dict) or not isinstance(alias,dict):return False
    if (owner.get('id')!=mature.get('id') or
            alias.get('id')==mature.get('id') or
            owner.get('observed_ns')!=alias.get('observed_ns') or
            type(owner.get('observed_ns')) is not int):
        return False
    for track in (owner,alias):
        if (track.get('motion')!='UNKNOWN' or track.get('missed') is not False or
                track.get('usable') or track.get('velocity_valid') is not False or
                not isinstance(track.get('frames'),int) or
                not 1<=track['frames']<=3):
            return False
    return _coincident_body(owner,alias,0,symmetric=True)


def _same_unknown_motion_handoff(mature,owner_record,alias_record,source_ns):
    """Join a vanished UNKNOWN face to a later stable moving identity.

    The moving state is projected back to the alias's last measured source
    time.  A handoff is accepted only when that center, vehicle model and
    heading coincide tightly with the old measured body.  This removes only
    duplicate retained memory; every current raw collision solid remains.
    """
    if (type(source_ns) is not int or mature.get('observed_ns')!=source_ns or
            not _mature_matches_birth(mature,owner_record) or
            not isinstance(alias_record,dict)):
        return False
    first=alias_record.get('first_observed_track')
    previous=alias_record.get('last_observed_track')
    if (not isinstance(first,dict) or not isinstance(previous,dict) or
            not _unknown_alias_observation(first) or
            not _unknown_alias_observation(previous)):
        return False
    previous_ns=previous.get('observed_ns')
    delay_ns=(source_ns-previous_ns if type(previous_ns) is int else None)
    if delay_ns is None or not 0<delay_ns<=4_000_000_000:
        return False
    center=mature.get('center_xy');velocity=mature.get('velocity_xy_mps')
    if (not isinstance(center,(list,tuple)) or len(center)!=2 or
            not isinstance(velocity,(list,tuple)) or len(velocity)!=2 or
            any(isinstance(value,bool) or not isinstance(value,(int,float)) or
                not math.isfinite(value) for value in (*center,*velocity))):
        return False
    delay_s=delay_ns/1e9
    projected_center=[center[0]-velocity[0]*delay_s,
                      center[1]-velocity[1]*delay_s]
    prior_center=previous.get('center_xy')
    if (not isinstance(prior_center,(list,tuple)) or len(prior_center)!=2 or
            any(isinstance(value,bool) or not isinstance(value,(int,float)) or
                not math.isfinite(value) for value in prior_center) or
            math.hypot(projected_center[0]-prior_center[0],
                       projected_center[1]-prior_center[1])>.75):
        return False
    projected=dict(mature,center_xy=projected_center,
                   observed_ns=previous_ns)
    return _coincident_body(projected,previous,0,symmetric=True)

def collision_parts(shape):
    """Exact union of overlapping collection pieces before GEOS predicates."""
    if shape.is_empty:return []
    if shape.geom_type=='GeometryCollection':
        normalized=unary_union(list(shape.geoms))
        if normalized.geom_type=='GeometryCollection':
            return [piece for child in normalized.geoms for piece in collision_parts(child)]
        return collision_parts(normalized)
    if shape.geom_type.startswith('Multi'):
        return [piece for child in shape.geoms for piece in collision_parts(child)]
    return [shape]


def _mapped_infrastructure_runs(proof, source):
    """Decode only coherent current-source runs used by an excluded track."""
    if (not isinstance(proof, dict) or
            proof.get('basis') != MAPPED_INFRASTRUCTURE_BASIS or
            proof.get('source_ns') != source or
            proof.get('raw_collision_points_preserved') is not True or
            proof.get('c3_physical_hard_gate_preserved') is not True):
        return ()
    band = proof.get('band_m')
    support_band = proof.get('track_support_band_m')
    gap = proof.get('maximum_gap_m')
    if (any(isinstance(value, bool) or
            not isinstance(value, (int, float)) or
            not math.isfinite(value)
            for value in (band, support_band, gap)) or
            not 0. < band <= .5 or not band <= support_band <= 1. or
            not 0. < gap <= 3.):
        return ()
    active_source_ids = {
        row.get('source_id') for row in proof.get('excluded_tracks', ())
        if isinstance(row, dict) and row.get('source_id') is not None}
    result = []
    for row in proof.get('accepted_runs', ()):
        if (not isinstance(row, dict) or
                row.get('source_id') not in active_source_ids):
            continue
        coordinates = row.get('line_coordinates')
        interval = row.get('interval_m')
        try:
            line = LineString(coordinates)
            low, high = (float(interval[0]), float(interval[1]))
        except (TypeError, ValueError, IndexError):
            continue
        if (line.is_empty or not line.is_valid or line.length <= 0. or
                not all(math.isfinite(value) for value in (low, high)) or
                low < 0. or high < low or high > line.length + 1e-6):
            continue
        result.append(dict(source_id=row['source_id'], line=line,
            low=low, high=high, band=float(band),
            support_band=float(support_band), gap=float(gap)))
    return tuple(result)


def _mapped_infrastructure_islands(proof, source, *, require_excluded=True):
    """Decode pinned islands referenced by a current excluded track."""
    if (not isinstance(proof, dict) or
            proof.get('basis') != MAPPED_INFRASTRUCTURE_BASIS or
            proof.get('source_ns') != source or
            proof.get('raw_collision_points_preserved') is not True or
            proof.get('c3_physical_hard_gate_preserved') is not True):
        return ()
    support_padding = proof.get('island_support_padding_m')
    if (isinstance(support_padding, bool) or
            not isinstance(support_padding, (int, float)) or
            not math.isfinite(support_padding) or
            not 0. < support_padding <= .25):
        return ()
    active = {
        tuple(row.get('source_ids', ()))
        for row in proof.get('excluded_tracks', ())
        if isinstance(row, dict) and row.get('source_ids')}
    result = []
    for row in proof.get('accepted_islands', ()):
        if not isinstance(row, dict):
            continue
        source_ids = tuple(row.get('source_ids', ()))
        if ((require_excluded and source_ids not in active) or
                not source_ids or
                any(not isinstance(value, str) or not value
                    for value in source_ids)):
            continue
        try:
            shape = Polygon(row.get('ring_coordinates'),
                            row.get('hole_coordinates', ()))
        except (TypeError, ValueError):
            continue
        if shape.is_empty or not shape.is_valid or shape.area <= 0.:
            continue
        result.append(dict(source_ids=source_ids, shape=shape,
            support_padding=float(support_padding)))
    return tuple(result)


def _mapped_current_raw(proof, source, scene_points):
    """Return exact current mapped pieces; never infer or replay old raw."""
    if (not isinstance(proof, dict) or
            proof.get('basis') != MAPPED_INFRASTRUCTURE_BASIS or
            proof.get('source_ns') != source or
            proof.get('raw_collision_points_preserved') is not True or
            proof.get('mapped_current_raw_collision_preserved') is not True or
            proof.get('mapped_static_history_union_deduplicated') is not True or
            proof.get('c3_physical_hard_gate_preserved') is not True or
            not isinstance(scene_points, list) or len(scene_points) % 8):
        return ()
    def key(piece):
        try:return tuple(sorted((float(point[0]), float(point[1]))
                                for point in piece))
        except (TypeError, ValueError, IndexError):return None
    scene_keys = {
        key(scene_points[offset:offset + 8])
        for offset in range(0, len(scene_points), 8)}
    result = []
    for piece in proof.get('mapped_current_raw_footprints', ()):
        if (not isinstance(piece, (list, tuple)) or len(piece) != 8 or
                key(piece) not in scene_keys):
            return ()
        try:
            shape = Polygon([(float(point[0]), float(point[1]))
                             for point in piece])
        except (TypeError, ValueError, IndexError):
            return ()
        if shape.is_empty or not shape.is_valid or shape.area <= 0.:
            return ()
        result.append(piece)
    return tuple(result)


def _mapped_static_history_shape(shape, islands):
    if shape is None or shape.is_empty or not shape.is_valid:
        return False
    return any(
        region['shape'].buffer(region['support_padding'] + 1e-9).covers(shape)
        and shape.distance(region['shape'].boundary) <=
            region['support_padding'] + 1e-9
        for region in islands)


def _mapped_unknown_raw_shape(record, runs, islands, padding):
    """Replace only an unproved C3 projection with its stored raw returns."""
    if (not isinstance(record, dict) or record.get('motion') != 'UNKNOWN' or
            record.get('ever_velocity_valid') is not False or
            record.get('ever_classified_actor') is not False):
        return None
    first = record.get('first_observed_track')
    last = record.get('last_observed_track')
    if not isinstance(first, dict) or not isinstance(last, dict):
        return None
    for track in (first, last):
        if (track.get('motion') != 'UNKNOWN' or
                track.get('velocity_valid') is True):
            return None
    # Never substitute a tracker's narrower fitting/base subset.  Every raw
    # source footprint must belong to the same mapped support.
    pieces = last.get('source_footprints_raw') or ()
    shapes = []
    for piece in pieces:
        if not isinstance(piece, (list, tuple)) or len(piece) != 8:
            return None
        try:
            values = [(float(point[0]), float(point[1])) for point in piece]
        except (TypeError, ValueError, IndexError):
            return None
        if not all(math.isfinite(value) for point in values for value in point):
            return None
        shape = Polygon(values)
        if shape.is_empty or not shape.is_valid or shape.area <= 0.:
            return None
        shapes.append(shape)
    if not shapes:
        return None
    combined = unary_union(shapes)
    for region in islands:
        island = region['shape']
        tolerance = region['support_padding']
        support = island.buffer(tolerance + 1e-9)
        if (support.covers(combined.centroid) and
                all(support.covers(shape) and
                    shape.distance(island.boundary) <= tolerance + 1e-9
                    for shape in shapes)):
            return unary_union([
                Polygon(inflate(piece, padding)) for piece in pieces])
    for run in runs:
        line = run['line']
        low = run['low'] - run['gap']
        high = run['high'] + run['gap']
        core = line.buffer(run['band'] + 1e-9)
        support = line.buffer(run['support_band'] + 1e-9)
        intervals = [
            (min(line.project(Point(point))
                 for point in shape.exterior.coords[:-1]),
             max(line.project(Point(point))
                 for point in shape.exterior.coords[:-1]))
            for shape in shapes]
        if (any(core.covers(shape) for shape in shapes) and
                all(support.covers(shape) and start >= low and end <= high
                    for shape, (start, end) in zip(shapes, intervals))):
            return unary_union([
                Polygon(inflate(piece, padding)) for piece in pieces])
    return None

class SceneMemory:
    def __init__(self,provider,*,cached_observation_properties=False):
        self.provider=provider;self.static=DStaticObservationMemory();self.vehicles={};self.geometry=GeometryCollection();self.tree=STRtree([]);self.debug={};self._coalesced_missed_aliases={};self._unknown_alias_edges={}
        if cached_observation_properties:
            from .observation_properties import CachedObservationProperties
            self.static=CachedObservationProperties()
    @property
    def tracks(self):return self.static.tracks
    @property
    def cells(self):return self.static.cells+list(self.vehicles.values())
    def update(self,observed,index,ego,rear,padding,*,pose,stamp,now):
        value=self.provider();scene=value.get('observation_scene',{});source=scene.get('source_ns')
        infrastructure=value.get('mapped_physical_infrastructure_nontraffic',{})
        scene_points=scene.get('points',[]) if isinstance(scene,dict) else []
        infrastructure_runs=_mapped_infrastructure_runs(
            infrastructure,source)
        infrastructure_islands=_mapped_infrastructure_islands(
            infrastructure,source)
        static_islands=_mapped_infrastructure_islands(
            infrastructure,source,require_excluded=False)
        mapped_current=_mapped_current_raw(
            infrastructure,source,scene_points)
        def key(piece):
            return tuple(sorted((float(p[0]),float(p[1])) for p in piece))
        mapped_keys={key(piece) for piece in mapped_current}
        retired_static_history=0
        if mapped_keys and static_islands:
            retained=[]
            for record in self.static.tracks:
                if _mapped_static_history_shape(
                        record.get('shape'),static_islands):
                    retired_static_history+=1
                else:retained.append(record)
            self.static.tracks=retained
        if source is not None and source==value.get('source_stamp_ns'):
            owned={key(piece) for t in value.get('tracks',[]) if t['observed_ns']==source for piece in t.get('source_footprints_raw',[])}
            points=scene_points;unowned=[]
            for i in range(0,len(points),8):
                piece=points[i:i+8]
                if (len(piece)==8 and key(piece) not in owned and
                        key(piece) not in mapped_keys):unowned.append(piece)
            self.static.update(unowned,index,ego,rear,padding,pose=pose,stamp=source,now=now)
        session=value.get('tracker_session_id');tracks=value.get('tracks',[])
        # A planner-side classifier may prove that transient UNKNOWN IDs are
        # parts of one pinned C3 physical structure.  Current polygons remain
        # above as unowned static collision input.  For ID churn, replace only
        # a matching synthetic passenger projection with its own last exact
        # raw footprints; never delete the collision record itself.
        retired_infrastructure=[]
        for name,record in self.vehicles.items():
            if name[0]!=session:continue
            raw_shape=_mapped_unknown_raw_shape(
                record,infrastructure_runs,infrastructure_islands,padding)
            if raw_shape is None:continue
            record['shape']=raw_shape
            record['mapped_physical_infrastructure_raw_only']=True
            retired_infrastructure.append(name[1])
        if type(source) is int:
            self._coalesced_missed_aliases={name:record for name,record in
                self._coalesced_missed_aliases.items()
                if (name[0]==session and isinstance(record,dict) and
                    type(record.get('until_ns')) is int and
                    source<=record['until_ns'])}
            self._unknown_alias_edges={edge:observed_ns for edge,observed_ns in
                self._unknown_alias_edges.items() if (edge[0]==session and
                    type(observed_ns) is int and
                    observed_ns<=source<=observed_ns+8_000_000_000)}
            for position,first in enumerate(tracks):
                for second in tracks[position+1:]:
                    if _same_source_unknown_alias(first,second):
                        first_id,second_id=sorted((first['id'],second['id']))
                        self._unknown_alias_edges[(session,first_id,second_id)]=source
        else:
            self._coalesced_missed_aliases={};self._unknown_alias_edges={}
        mature=[track for track in tracks if _mature_moving(track)]
        measured_mature=[track for track in tracks
            if _mature_measured_moving(track)]
        moving_owners={track.get('id'):track for track in tracks
            if _moving_owner(track)}
        split_owners=moving_same_body_split_owners(tracks)
        split_ids=set(split_owners)
        handoff_owners={}
        birth_alias_owners={}
        for previous,record in self.vehicles.items():
            if previous[0]!=session:continue
            for owner in mature:
                if (owner.get('id')!=previous[1] and _same_vehicle_handoff(
                        owner,record.get('last_observed_track',{}))):
                    handoff_owners[previous]=owner.get('id');break
            if previous not in handoff_owners:
                for owner in measured_mature:
                    if (owner.get('id')!=previous[1] and
                            _same_unknown_motion_handoff(owner,
                                self.vehicles.get(
                                    (session,owner.get('id')),{}),record,source)):
                        handoff_owners[previous]=owner.get('id');break
            for owner in measured_mature:
                if (owner.get('id')!=previous[1] and
                        _same_unknown_birth_alias(owner,
                            self.vehicles.get(
                                (session,owner.get('id')),{}),record)):
                    birth_alias_owners[previous]=owner.get('id');break
        handoff_keys=set(handoff_owners)
        birth_alias_keys=set(birth_alias_owners)
        chain_alias_owners={}
        for owner in measured_mature:
            owner_id=owner.get('id')
            if not _mature_matches_birth(owner,
                    self.vehicles.get((session,owner_id),{})):
                continue
            connected=_connected_alias_ids(session,owner_id,
                self._unknown_alias_edges)
            for name,record in self.vehicles.items():
                if (name[0]==session and name[1]!=owner_id and
                        name[1] in connected and
                        _stale_unknown_alias_record(record)):
                    chain_alias_owners[name]=owner_id
        chain_alias_keys=set(chain_alias_owners)
        coalesced_now=(handoff_keys|birth_alias_keys|chain_alias_keys|
            {(session,identifier) for identifier in split_ids})
        if type(source) is int:
            for name in coalesced_now:
                identifier=name[1]
                if identifier in split_owners:
                    partial=next(track for track in tracks
                        if track.get('id')==identifier)
                    record=dict(kind='same_body_split',
                        owner_id=split_owners[identifier],
                        last_track=dict(partial))
                elif name in chain_alias_keys:
                    record=dict(kind='unknown_alias_chain',
                        owner_id=chain_alias_owners[name])
                elif name in birth_alias_keys:
                    record=dict(kind='track_handoff',
                        owner_id=birth_alias_owners[name])
                else:record=dict(kind='track_handoff',
                    owner_id=handoff_owners[name])
                record['until_ns']=source+1_200_000_000
                self._coalesced_missed_aliases[name]=record
        for previous in handoff_keys|birth_alias_keys|chain_alias_keys:
            del self.vehicles[previous]
        for identifier in split_ids:self.vehicles.pop((session,identifier),None)
        for track in tracks:
            if not track.get('source_footprints_raw'):continue
            name=(session,track['id'])
            if name in coalesced_now:continue
            if name in self._coalesced_missed_aliases:
                if track.get('missed'):continue
                record=self._coalesced_missed_aliases[name]
                if _same_split_alias(record,track,moving_owners):
                    record['last_track']=dict(track)
                    record['until_ns']=source+1_200_000_000
                    continue
                # A fresh non-missed observation must be proved again.  This
                # prevents a later tracker-ID reuse from inheriting an alias.
                self._coalesced_missed_aliases.pop(name,None)
            if track['missed']:
                shape=Polygon(projected_piece(track,0.,max(0.,now-track['state_source_ns']/1e9),1.5))
            else:shape=unary_union([Polygon(inflate(p,padding)) for p in track['source_footprints_raw']])
            for previous,record in list(self.vehicles.items()):
                if previous[0]!=session and record['shape'].intersects(shape) and record['shape'].centroid.distance(shape.centroid)<.75:
                    # A reset can rename a continuously observed vehicle.
                    # Positive overlapping source geometry replaces that
                    # vehicle hypothesis; unowned static history is untouched.
                    del self.vehicles[previous]
            previous=self.vehicles.get(name,{});last=(previous.get('last_observed_track')
                if track.get('missed') else dict(track))
            if not isinstance(last,dict):last=dict(track)
            first=previous.get('first_observed_track')
            if not isinstance(first,dict) and not track.get('missed'):
                first=dict(track)
            self.vehicles[name]=dict(shape=shape,observed_ns=track['observed_ns'],
                motion=track.get('motion','UNKNOWN'),last_observed_track=last,
                first_observed_track=first,
                ever_velocity_valid=bool(
                    previous.get('ever_velocity_valid') is True or
                    track.get('velocity_valid') is True),
                ever_classified_actor=bool(
                    previous.get('ever_classified_actor') is True or
                    track.get('motion') in ('MOVING','STATIC')))
        for name,record in list(self.vehicles.items()):
            shape=record['shape'];x0,y0,x1,y1=shape.bounds
            corners=((x0,y0),(x0,y1),(x1,y0),(x1,y1))
            if all(math.cos(pose[2])*(x-pose[0])+math.sin(pose[2])*(y-pose[1])<-rear-.5 for x,y in corners) and all(index.project(p)<ego-rear-.5 for p in corners):del self.vehicles[name]
        current_collision=list(observed)
        current_keys={key(piece) for piece in current_collision}
        for piece in mapped_current:
            if key(piece) not in current_keys:
                current_collision.append(piece);current_keys.add(key(piece))
        shapes=[t['shape'] for t in self.static.tracks]+[v['shape'] for v in self.vehicles.values()]+[Polygon(inflate(p,padding)) for p in current_collision]
        shapes=[part for shape in shapes for part in collision_parts(shape)];self.tree=STRtree(shapes);self.geometry=GeometryCollection(shapes)
        self.debug=dict(static=self.static.debug,tracked_vehicle_solids=len(self.vehicles),current_raw_solids=len(observed),source_owned_partition=True,missing_vehicle_is_not_free_space=True,
            coalesced_same_body_split_ids=sorted(identifier for identifier in split_ids if identifier is not None),
            coalesced_track_handoff_ids=sorted(previous[1] for previous in handoff_keys),
            coalesced_unknown_birth_alias_ids=sorted(previous[1]
                for previous in birth_alias_keys),
            coalesced_unknown_chain_alias_ids=sorted(previous[1]
                for previous in chain_alias_keys),
            coalesced_missed_alias_ids=sorted(name[1] for name in
                self._coalesced_missed_aliases),
            mapped_physical_infrastructure_retired_vehicle_ids=
                sorted(retired_infrastructure),
            mapped_physical_infrastructure_raw_preserved=bool(
                infrastructure.get('raw_collision_points_preserved'))
                if isinstance(infrastructure,dict) else False,
            mapped_current_raw_solids=len(mapped_current),
            mapped_current_raw_collision_preserved=(
                not mapped_current or all(
                    key(piece) in current_keys for piece in mapped_current)),
            mapped_static_history_retired=retired_static_history,
            mapped_static_history_union_deduplicated=bool(
                mapped_current and infrastructure.get(
                    'mapped_static_history_union_deduplicated') is True),
            coalesced_missed_alias_owners=sorted((dict(alias_id=name[1],
                owner_id=record.get('owner_id'),kind=record.get('kind'))
                for name,record in self._coalesced_missed_aliases.items()
                if type(record.get('owner_id'))is int),
                key=lambda row:(row['alias_id'],row['owner_id'])),
            retained_vehicle_evidence=[dict(tracker_session_id=name[0],track_id=name[1],observed_ns=record['observed_ns'],motion=record['motion'],bounds=record['shape'].bounds) for name,record in self.vehicles.items()])
        return self.geometry

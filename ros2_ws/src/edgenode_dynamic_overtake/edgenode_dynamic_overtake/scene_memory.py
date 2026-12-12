"""Separate source-owned vehicle observations from persistent static memory.

Every latest raw return remains an immediate collision solid. Static history
uses the complete paired LiDAR frame, excluding only pieces positively owned
by a sensor track in that exact source frame. Derived vehicle geometry may
bridge only the system-wide 0.6 second source-freshness window; after that,
current raw collision and visibility checks remain authoritative rather than
an indefinitely projected tracker shape.
"""
import math,os,time
from concurrent.futures import Future,ProcessPoolExecutor
from functools import lru_cache
from multiprocessing import get_context
from shapely import wkb
from shapely.geometry import Polygon,Point,GeometryCollection,LineString,box
from shapely.prepared import prep
from shapely.strtree import STRtree
from shapely.ops import unary_union
from .static_memory import DStaticObservationMemory
from .geometry_ops import inflate
from .traffic import projected_piece
from .mapped_infrastructure import BASIS as MAPPED_INFRASTRUCTURE_BASIS


DERIVED_TRACK_FRESHNESS_NS = 600_000_000


_STATIC_HISTORY_WORKER_SUPPORT=None


def _initialize_static_history_worker(support_wkb,cpu_affinity=()):
    """Build the immutable surveyed-road predicate once in its own process."""
    global _STATIC_HISTORY_WORKER_SUPPORT
    if cpu_affinity:
        os.sched_setaffinity(0,set(cpu_affinity))
    _STATIC_HISTORY_WORKER_SUPPORT=prep(wkb.loads(support_wkb))


def _select_static_history_wkb(shapes_wkb):
    support=_STATIC_HISTORY_WORKER_SUPPORT
    if support is None:raise RuntimeError('static-history worker not initialized')
    return tuple(index for index,payload in enumerate(shapes_wkb)
        if support.intersects(wkb.loads(payload)))


class _CombinedStaticHistorySelection:
    """Expose two independent GEOS workers as one ordered selection future."""
    def __init__(self,parts):self.parts=tuple(parts)
    def done(self):return all(future.done() for _,future in self.parts)
    def result(self):
        selected=[]
        for offset,future in self.parts:
            selected.extend(offset+index for index in future.result())
        return tuple(selected)


class LazyCollisionMetadata(dict):
    """Resolve map provenance only for queried current/history raw solids."""
    def __init__(self,values,raw_pieces,resolver):
        super().__init__(values);self._raw_pieces=raw_pieces
        self._resolver=resolver;self._resolved=set()
    def get(self,key,default=None):
        value=super().get(key,default)
        if (key in self._resolved or not isinstance(value,dict) or
                value.get('solid_source') not in (
                    'CURRENT_RAW','STATIC_HISTORY') or
                key not in self._raw_pieces or self._resolver is None):
            return value
        self._resolved.add(key)
        raw=self._raw_pieces[key]
        if isinstance(raw,dict):
            pieces=raw.get('static_history_recent_raw_pieces')
            if not isinstance(pieces,tuple) or not pieces:return value
            proofs=[]
            for piece in pieces:
                try:proof=self._resolver(piece)
                except Exception:proof=None
                if (not isinstance(proof,dict) or
                        proof.get('raw_margin_only') is not True or
                        not proof.get('source_ids')):
                    return value
                proofs.append(proof)
            identities={tuple(sorted(proof['source_ids']))
                for proof in proofs}
            if len(identities)!=1:return value
            value=dict(value,solid_source='MAPPED_STATIC_HISTORY',
                paired_physical_face_proof=True,
                single_physical_face_margin_only=True,
                static_history_physical_face_proof=True,
                physical_face_source_ids=list(next(iter(identities))),
                physical_face_margin_proofs=proofs)
            self[key]=value
            return value
        try:proof=self._resolver(raw)
        except Exception:proof=None
        if not isinstance(proof,dict):return value
        value=dict(value,solid_source='MAPPED_CURRENT_RAW',
            paired_physical_face_proof=True,
            single_physical_face_margin_only=True,
            physical_face_margin_proof=proof)
        self[key]=value
        return value


def _fresh_derived_track(track, source_ns):
    observed_ns=track.get('observed_ns') if isinstance(track,dict) else None
    if (type(source_ns) is not int or type(observed_ns) is not int or
            not 0<=source_ns-observed_ns<=DERIVED_TRACK_FRESHNESS_NS):
        return False
    # Tracker ``age_s`` is measured on its coherent processing clock and can
    # be older than the raw source-stamp delta after delayed pairing.  Trust
    # the stricter age, then advance a retained record from the source at
    # which that age was reported.  Otherwise a .615 s missed UNKNOWN can
    # re-enter collision memory as a many-metre covariance projection even
    # though its LiDAR stamps differ by only .3 s.
    intrinsic=(track.get('last_observed_track')
        if isinstance(track.get('last_observed_track'),dict) else track)
    age=intrinsic.get('age_s');state_source=intrinsic.get('state_source_ns')
    if age is None:return True
    if (isinstance(age,bool) or not isinstance(age,(int,float)) or
            not math.isfinite(age) or age<0.):
        return False
    effective=float(age)
    if type(state_source) is int:
        if source_ns<state_source:return False
        effective+=(source_ns-state_source)/1e9
    return effective<=DERIVED_TRACK_FRESHNESS_NS/1e9


class DrivableStaticHistoryFilter:
    """Keep long-lived raw history only where a legal vehicle can reach it.

    Every latest raw solid still enters ``SceneMemory.geometry`` and its
    collision STRtree below.  This filter changes only whether an *unowned*
    raw surface is copied into the temporal static-history matcher.  Planning
    already requires the complete vehicle body to be covered by the surveyed
    road corridor.  A padded solid outside that corridor plus the unchanged
    obstacle/tracking reserve therefore cannot contact any admissible body.
    Static obstacles on the road, neighboring legal lanes and all separately
    tracked vehicle records remain untouched.
    """
    BASIS='D_DRIVABLE_STATIC_HISTORY_V1'

    def __init__(self,road,clearance_m,*,worker_cpu_affinity=()):
        if (road is None or isinstance(clearance_m,bool) or
                not isinstance(clearance_m,(int,float)) or
                not math.isfinite(clearance_m) or clearance_m<0.):
            raise ValueError('valid road and static-history clearance required')
        geometry=getattr(road,'_exact_geometry',None)
        if geometry is None and hasattr(road,'cells'):
            geometry=unary_union([Polygon(cell) for cell,_ in road.cells])
        if geometry is None and hasattr(road,'geom_type'):geometry=road
        if (geometry is None or geometry.is_empty or not geometry.is_valid):
            raise ValueError('valid road and static-history clearance required')
        self.clearance_m=float(clearance_m)
        self._support=geometry.buffer(self.clearance_m)
        if self._support.is_empty or not self._support.is_valid:
            raise ValueError('valid static-history road support required')
        self._prepared=prep(self._support)
        self.worker_cpu_affinity=tuple(worker_cpu_affinity)
        if any(type(cpu)is not int or cpu<0 for cpu in self.worker_cpu_affinity):
            raise ValueError('valid static-history worker affinity required')
        self._executor=None;self._shutdown_executor=False
        self._worker_count=0;self._owner_pid=os.getpid()

    @property
    def async_enabled(self):
        return self._executor is not None and os.getpid()==self._owner_pid

    def start_async(self,executor=None):
        """Move only history classification off the essential safety plan.

        Current raw collision geometry never crosses this worker boundary and
        is indexed synchronously.  The worker returns row indices, not a path,
        speed or free-space decision.
        """
        if os.getpid()!=self._owner_pid:
            raise RuntimeError('static-history worker belongs to owner process')
        if self._executor is None:
            self._shutdown_executor=executor is None
            if executor is None:
                # Standalone D/E preserves the existing two-worker behavior.
                self._worker_count=2
                self._executor=ProcessPoolExecutor(max_workers=2,
                    mp_context=get_context('spawn'),
                    initializer=_initialize_static_history_worker,
                    initargs=(self._support.wkb,self.worker_cpu_affinity))
            else:
                # Integrated F shares one bounded queue with ENTRY, RETURN and
                # dynamic geometry. Current raw collision safety stays local.
                self._worker_count=1;self._executor=executor
            for _ in range(self._worker_count):
                self._executor.submit(_select_static_history_wkb,())

    def submit_prepared(self,rows):
        if not self.async_enabled:
            raise RuntimeError('static-history worker not started')
        payload=tuple(row[2].wkb for row in rows)
        if not payload:
            future=Future();future.set_result(());return future
        if self._worker_count==1:
            return self._executor.submit(_select_static_history_wkb,payload)
        middle=(len(payload)+1)//2
        parts=((0,self._executor.submit(_select_static_history_wkb,
                    payload[:middle])),
               (middle,self._executor.submit(_select_static_history_wkb,
                    payload[middle:])))
        return _CombinedStaticHistorySelection(parts)

    def close(self):
        executor=self._executor;self._executor=None
        if executor is not None and self._shutdown_executor:
            executor.shutdown(wait=True,cancel_futures=True)

    def __getstate__(self):
        state=dict(self.__dict__);state['_executor']=None
        state['_shutdown_executor']=False;state['_worker_count']=0
        state['_owner_pid']=os.getpid();return state

    def select(self,pieces,padding):
        selected=[]
        for piece in pieces:
            shape=Polygon(inflate(piece,padding))
            if self._prepared.intersects(shape):selected.append(piece)
        return selected

    def select_prepared(self,rows):
        """Select ``(piece, key, padded_shape)`` rows without reinflation."""
        return [row for row in rows if self._prepared.intersects(row[2])]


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
            record.get('kind')!='same_body_split' or track.get('missed') or
            not isinstance(track.get('frames'),int) or
            not 1<=track['frames']<=20):
        return False
    owner=owners.get(record.get('owner_id'))
    if owner is None or not _moving_owner(owner):return False
    same_face=_coincident_body(track,record.get('last_track',{}),
        1_200_000_000,symmetric=True)
    if (track.get('motion')=='UNKNOWN' and not track.get('usable') and
            track.get('velocity_valid') is False):
        return same_face
    # A face which was first proved to overlap the mature owner may acquire a
    # short MOVING fit one source before road conditioning becomes ready.
    # Keep only that exact identity edge while its measured body and direction
    # remain coincident; the active handoff separately requires a current,
    # road-conditioned source before it can affect motion. Otherwise the edge
    # is deleted in that one-source transition and cannot be recovered after
    # conditioning becomes ready. This does not remove either source
    # footprint or turn a miss into a current observation.
    return bool(same_face and track.get('motion')=='MOVING' and
        track.get('usable') and track.get('velocity_valid') is True and
        _coincident_motion(track,owner,1_200_000_000))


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
    historical_runs = proof.get(
        'historical_unknown_runs_requested') is True
    result = []
    for row in proof.get('accepted_runs', ()):
        if (not isinstance(row, dict) or
                (row.get('source_id') not in active_source_ids and
                 not historical_runs)):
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


@lru_cache(maxsize=4096)
def _cached_pinned_island(ring, holes, support_padding):
    """Build immutable surveyed island geometry only once."""
    shape=Polygon(ring,holes)
    return (shape,shape.boundary)


@lru_cache(maxsize=4096)
def _cached_pinned_island_support(ring, holes, support_padding):
    shape,_=_cached_pinned_island(ring,holes,support_padding)
    return shape.buffer(support_padding+1e-9)


@lru_cache(maxsize=64)
def _cached_pinned_island_index(keys):
    shapes=tuple(_cached_pinned_island(*key)[0] for key in keys)
    tree=STRtree(list(shapes))
    return tree,{id(shape):index for index,shape in enumerate(shapes)}


def _pinned_island_candidates(shape, islands):
    """Use raw-island AABBs only as a superset before exact support tests."""
    if not islands:
        return ()
    keys=tuple(region['geometry_key'] for region in islands)
    tree,identifiers=_cached_pinned_island_index(keys)
    padding=max(region['support_padding'] for region in islands)+1e-9
    x0,y0,x1,y1=shape.bounds
    indices=set()
    for candidate in tree.query(box(x0-padding,y0-padding,
                                    x1+padding,y1+padding)):
        if hasattr(candidate,'geom_type'):
            index=identifiers.get(id(candidate))
            if index is None:
                continue
        else:
            index=int(candidate)
        indices.add(index)
    return tuple(islands[index] for index in sorted(indices))


def _pinned_island_support(region):
    return _cached_pinned_island_support(*region['geometry_key'])


def _mapped_infrastructure_islands(proof, source, *, require_excluded=True):
    """Decode pinned islands referenced by a current excluded track."""
    if (not isinstance(proof, dict) or
            proof.get('basis') != MAPPED_INFRASTRUCTURE_BASIS or
            proof.get('source_ns') != source or
            proof.get('raw_collision_points_preserved') is not True or
            proof.get('c3_physical_hard_gate_preserved') is not True):
        return ()
    support_padding = proof.get('island_support_padding_m')
    track_support_band = proof.get('track_support_band_m')
    minimum_sparse_span = proof.get('minimum_sparse_span_m')
    if (isinstance(support_padding, bool) or
            not isinstance(support_padding, (int, float)) or
            not math.isfinite(support_padding) or
            not 0. < support_padding <= .25 or
            isinstance(track_support_band, bool) or
            not isinstance(track_support_band, (int, float)) or
            not math.isfinite(track_support_band) or
            not support_padding <= track_support_band <= 1. or
            isinstance(minimum_sparse_span, bool) or
            not isinstance(minimum_sparse_span, (int, float)) or
            not math.isfinite(minimum_sparse_span) or
            not 10. <= minimum_sparse_span <= 100.):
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
            ring=tuple(tuple(float(value) for value in point)
                       for point in row.get('ring_coordinates'))
            holes=tuple(tuple(tuple(float(value) for value in point)
                              for point in hole)
                        for hole in row.get('hole_coordinates', ()))
            geometry_key=(ring,holes,float(support_padding))
            shape,boundary=_cached_pinned_island(
                ring,holes,float(support_padding))
        except (TypeError, ValueError, IndexError):
            continue
        if shape.is_empty or not shape.is_valid or shape.area <= 0.:
            continue
        result.append(dict(source_ids=source_ids, shape=shape,
            boundary=boundary,geometry_key=geometry_key,
            support_padding=float(support_padding),
            track_support_band_m=float(track_support_band),
            minimum_sparse_span_m=float(minimum_sparse_span)))
    return tuple(result)


def _mapped_current_raw(proof, source, scene_points, *, scene_keys=None):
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
    if scene_keys is None:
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


def _paired_physical_face_keys(proof, source, scene_keys):
    """Decode current pieces carrying a bounded pinned paired-C3 proof."""
    if (not isinstance(proof,dict) or
            proof.get('basis')!=MAPPED_INFRASTRUCTURE_BASIS or
            proof.get('source_ns')!=source or
            proof.get('raw_collision_points_preserved') is not True or
            proof.get('mapped_current_raw_collision_preserved') is not True or
            proof.get('c3_physical_hard_gate_preserved') is not True):
        return set()
    result=set()
    for row in proof.get('accepted_paired_physical_faces',()):
        if (not isinstance(row,dict) or row.get('evidence_mode') not in (
                'PINNED_C3_PAIRED_PHYSICAL_FACES_CURRENT_RAW',
                'PINNED_C3_PAIRED_PHYSICAL_BAND_CURRENT_RAW',
                'PINNED_C3_CLOSED_ISLAND_PAIRED_BAND_CURRENT_RAW')):
            return set()
        footprint=row.get('footprint');source_ids=row.get('source_ids')
        separation=row.get('face_separation_m')
        minimum=row.get('minimum_face_separation_m')
        minimum_residual=row.get('minimum_face_residual_m')
        residual=row.get('maximum_face_residual_m')
        anchor=row.get('anchor_band_m')
        exact_count=row.get('exact_face_count')
        closed_island_pair=row.get('closed_island_pair_proof',False)
        try:
            piece_key=tuple(sorted((float(point[0]),float(point[1]))
                for point in footprint))
        except (TypeError,ValueError,IndexError):
            return set()
        if (not isinstance(source_ids,list) or len(source_ids)!=2 or
                any(not isinstance(value,str) or not value
                    for value in source_ids) or source_ids[0]==source_ids[1] or
                piece_key not in scene_keys or
                isinstance(separation,bool) or
                not isinstance(separation,(int,float)) or
                isinstance(minimum,bool) or
                not isinstance(minimum,(int,float)) or
                isinstance(residual,bool) or
                not isinstance(residual,(int,float)) or
                isinstance(minimum_residual,bool) or
                not isinstance(minimum_residual,(int,float)) or
                isinstance(anchor,bool) or
                not isinstance(anchor,(int,float)) or
                isinstance(exact_count,bool) or
                not isinstance(exact_count,int) or
                type(closed_island_pair) is not bool or
                not all(math.isfinite(value) for value in
                    (separation,minimum,minimum_residual,residual,anchor)) or
                minimum<=0. or separation<=minimum or
                not 0<=exact_count<=2 or anchor<=0. or
                anchor>minimum/2.+1e-9 or
                minimum_residual<0. or minimum_residual>anchor+1e-9 or
                residual<0. or residual>minimum/2.+1e-9 or
                (row['evidence_mode'].endswith('FACES_CURRENT_RAW') and
                    (exact_count!=2 or residual>1e-9)) or
                (row['evidence_mode'].endswith('BAND_CURRENT_RAW') and
                    exact_count not in (0,1)) or
                (row['evidence_mode']==
                    'PINNED_C3_CLOSED_ISLAND_PAIRED_BAND_CURRENT_RAW' and
                    (closed_island_pair is not True or
                     residual>anchor+1e-9)) or
                (row['evidence_mode']!=
                    'PINNED_C3_CLOSED_ISLAND_PAIRED_BAND_CURRENT_RAW' and
                    closed_island_pair is True)):
            return set()
        result.add(piece_key)
    return result


def historical_unknowns_resolved_by_current_islands(
        records, proof, source, scene_points, padding):
    """Prove that every retained UNKNOWN can use this frame's island proof.

    The planner uses this only to decide whether the much broader pinned-line
    scan is still necessary.  It reuses the exact proof decoders and the same
    ``_mapped_unknown_raw_shape`` predicate that SceneMemory immediately runs
    on the returned snapshot.  A missing/invalid proof, an unmatched record,
    or a line-only record therefore remains fail-closed and requests the
    original scan.  Current raw collision geometry is never removed here.
    """
    records = tuple(records)
    if not records:
        return False
    islands = _mapped_infrastructure_islands(
        proof, source, require_excluded=False)
    current_raw = _mapped_current_raw(
        proof, source, scene_points)
    if not islands or not current_raw:
        return False
    return all(_mapped_unknown_raw_shape(
        record, (), islands, padding, current_raw) is not None
        for record in records)


def _mapped_static_history_shape(shape, islands):
    if shape is None or shape.is_empty or not shape.is_valid:
        return False
    return any(
        _pinned_island_support(region).covers(shape)
        and shape.distance(region['boundary']) <=
            region['support_padding'] + 1e-9
        for region in _pinned_island_candidates(shape,islands))


def _mapped_static_history_indices(tracks, islands):
    """Return exact mapped-history matches with one query per active island.

    The previous implementation queried the immutable island index once for
    every retained static track.  Reversing only that broad phase is exact:
    if an island support covers a track, their envelopes necessarily
    intersect.  Track order, island proof order and the final covers/distance
    predicates remain unchanged.
    """
    if not tracks or not islands:return set()
    shapes=[];track_indices=[];by_identity={}
    for index,record in enumerate(tracks):
        shape=record.get('shape') if isinstance(record,dict) else None
        if shape is None or shape.is_empty or not shape.is_valid:continue
        position=len(shapes);shapes.append(shape);track_indices.append(index)
        by_identity.setdefault(id(shape),[]).append(index)
    if not shapes:return set()
    tree=STRtree(shapes);candidates=[[] for _ in tracks]
    for region in islands:
        support=_pinned_island_support(region)
        for candidate in tree.query(support):
            if hasattr(candidate,'geom_type'):
                indices=by_identity.get(id(candidate),())
            else:
                position=int(candidate)
                indices=(track_indices[position],) if 0<=position<len(track_indices) else ()
            for index in indices:candidates[index].append((region,support))
    matched=set()
    for index,record in enumerate(tracks):
        shape=record.get('shape') if isinstance(record,dict) else None
        if shape is None:continue
        for region,support in candidates[index]:
            if (support.covers(shape) and
                    shape.distance(region['boundary']) <=
                    region['support_padding'] + 1e-9):
                matched.add(index);break
    return matched


def _longest_rectangle_edge(shape):
    if shape is None or shape.is_empty:
        return 0.
    rectangle = shape.minimum_rotated_rectangle
    if rectangle.is_empty or rectangle.geom_type != 'Polygon':
        return 0.
    points = tuple(rectangle.exterior.coords)
    return max((math.dist(first, second)
                for first, second in zip(points, points[1:])), default=0.)


def _fresh_closed_island_cap_fragment(shapes, region,
                                      current_island_shapes):
    """Bind one compact cap return only with a fresh closed-island proof.

    A single tracker footprint can be the joined return from a surveyed
    island cap.  It cannot use the historical/recent bridge, which correctly
    requires multiple stored views.  This narrower path instead requires two
    independent boundary-supported pieces in the *current* source, an exact
    intersection with the immutable closed island, and the existing cap-only
    longitudinal envelope.  A side excess or detached object remains on the
    conservative projection path.
    """
    if not shapes or len(current_island_shapes) < 2:
        return False
    combined=unary_union(shapes)
    compact_limit=region['minimum_sparse_span_m']/6.
    if (_longest_rectangle_edge(combined)>compact_limit+1e-9 or
            not all(shape.intersects(region['shape']) for shape in shapes)):
        return False
    tolerance=region['support_padding']
    track_support_band=region.get('track_support_band_m')
    if (not isinstance(track_support_band,(int,float)) or
            isinstance(track_support_band,bool) or
            not math.isfinite(track_support_band) or
            not tolerance<=track_support_band<=1.):
        return False
    ring,holes,_=region['geometry_key']
    track_support=_cached_pinned_island_support(
        ring,holes,float(track_support_band))
    rectangle=region['shape'].minimum_rotated_rectangle
    coordinates=(list(rectangle.exterior.coords)[:4]
        if rectangle.geom_type=='Polygon' else [])
    edges=[]
    for first,second in zip(coordinates,coordinates[1:]+coordinates[:1]):
        dx=second[0]-first[0];dy=second[1]-first[1]
        edges.append((math.hypot(dx,dy),dx,dy))
    if len(edges)!=4:return False
    length,dx,dy=max(edges,key=lambda row:row[0])
    width=min(row[0] for row in edges)
    if not (length>0. and width>0. and length>=3.*width):return False
    ux,uy=dx/length,dy/length;vx,vy=-uy,ux
    island_coordinates=list(region['shape'].exterior.coords)[:-1]
    island_long=[ux*x+uy*y for x,y in island_coordinates]
    island_side=[vx*x+vy*y for x,y in island_coordinates]
    long_low,long_high=min(island_long),max(island_long)
    side_low,side_high=min(island_side),max(island_side)
    cap_extension=track_support_band+tolerance
    low_tail=False;high_tail=False
    for shape in shapes:
        if not track_support.covers(shape.centroid):return False
        points=list(shape.exterior.coords)[:-1]
        along=[ux*x+uy*y for x,y in points]
        across=[vx*x+vy*y for x,y in points]
        if (min(across)<side_low-tolerance-1e-9 or
                max(across)>side_high+tolerance+1e-9 or
                min(along)<long_low-cap_extension-1e-9 or
                max(along)>long_high+cap_extension+1e-9):
            return False
        low_tail=low_tail or min(along)<long_low-tolerance
        high_tail=high_tail or max(along)>long_high+tolerance
    return bool(low_tail!=high_tail)


def _mapped_static_history_residuals(tracks, islands, current_raw,
                                     fully_retired):
    """Split stale map-wide island accumulation from unrelated residuals.

    A confirmed static union may have inherited its confirmation from a long
    permanent C3 island and then accumulated one-frame pieces outside the
    strict island support.  Whole-shape ``covers`` cannot retire that record.
    With two exact current raw island pieces and at least two vehicle lengths
    of confirmed history inside the strict support, remove only the mapped
    part.  The filter's pinned sparse span is exactly three vehicle lengths,
    so two thirds retains that physical scale without another free constant.
    The outside residual loses the island-derived confirmation and must be
    re-observed; it remains collision occupancy meanwhile.
    """
    if not tracks or not islands or not current_raw:
        return {}
    current_shapes = []
    for piece in current_raw:
        try:
            shape = Polygon([(float(point[0]), float(point[1]))
                             for point in piece])
        except (TypeError, ValueError, IndexError):
            continue
        if not shape.is_empty and shape.is_valid and shape.area > 0.:
            current_shapes.append(shape)
    if not current_shapes:
        return {}
    active = []
    for region in islands:
        support = _pinned_island_support(region)
        count = sum(support.covers(shape) and
            shape.distance(region['boundary']) <=
                region['support_padding'] + 1e-9
            for shape in current_shapes)
        if count >= 2:
            active.append((region, support, support.bounds))
    residuals = {}
    for index, record in enumerate(tracks):
        if index in fully_retired or not isinstance(record, dict):
            continue
        if record.get('confirmed') is not True:
            continue
        shape = record.get('shape')
        if shape is None or shape.is_empty or not shape.is_valid:
            continue
        x0,y0,x1,y1=shape.bounds
        for region, support, support_bounds in active:
            sx0,sy0,sx1,sy1=support_bounds
            # Exact intersection/difference is needed only after this
            # conservative envelope test.  Previously every confirmed track
            # was intersected with every active surveyed island on every
            # source, even when they were kilometres apart.  The AABB reject
            # cannot hide an overlap and changes no retirement predicate.
            if x1<sx0 or sx1<x0 or y1<sy0 or sy1<y0:
                continue
            core = shape.intersection(support)
            contamination_span=(2./3.)*region['minimum_sparse_span_m']
            if (core.is_empty or core.area <= 1e-8 or
                    _longest_rectangle_edge(core) + 1e-9 <
                        contamination_span):
                continue
            residual = shape.difference(support)
            residuals[index] = (None if residual.is_empty or
                not residual.is_valid or residual.area <= 1e-8 else residual)
            break
    return residuals


def _mapped_unknown_raw_shape(record, runs, islands, padding,
                              current_raw=(), current_proved_islands=()):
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
    current_proved_keys={region.get('geometry_key')
        for region in current_proved_islands if isinstance(region,dict)}
    for region in _pinned_island_candidates(combined,islands):
        tolerance = region['support_padding']
        support = _pinned_island_support(region)
        boundary = region['boundary']
        current_island_shapes = []
        for piece in current_raw:
            if not isinstance(piece, (list, tuple)) or len(piece) != 8:
                return None
            try:
                values = [(float(point[0]), float(point[1]))
                          for point in piece]
            except (TypeError, ValueError, IndexError):
                return None
            if not all(math.isfinite(value)
                       for point in values for value in point):
                return None
            shape = Polygon(values)
            if shape.is_empty or not shape.is_valid or shape.area <= 0.:
                return None
            if (support.covers(shape) and
                    shape.distance(boundary) <= tolerance + 1e-9):
                current_island_shapes.append(shape)
        # A current, exact pinned-island proof is mandatory.  Two current raw
        # pieces establish it for a new missed UNKNOWN.  One current piece may
        # only continue a record that was already reduced to its raw support.
        continued_island = bool(
            record.get('mapped_physical_infrastructure_raw_only') is True and
            _mapped_anchor_covers(record, combined))
        # A compact multi-return wholly inside the exact closed exclusion can
        # be an interior face of that same C3 structure.  Do not infer this
        # from the map or a cached proof alone: require two current raw pieces
        # on the immutable boundary in this exact source.  The stored raw must
        # also stay inside the exclusion (not merely its registration buffer)
        # and below the existing compact-fragment bound.  This replaces only
        # the tracker's synthetic passenger projection; both stored and
        # current raw collision geometry remain present.
        current_closed_island_proof = len(current_island_shapes) >= 2
        compact_interior = bool(
            len(shapes) >= 2 and
            region['shape'].covers(combined) and
            _longest_rectangle_edge(combined) <=
                region['minimum_sparse_span_m'] / 6. + 1e-9)
        # A missed UNKNOWN can carry two exact recent views of an island's
        # interior while the current coherent scene sees one opposing-boundary
        # return.  ``current_proved_islands`` contains only islands owned by a
        # currently excluded track, not a map-only or one-side raw match, and
        # ``current_island_shapes`` binds that proof to this exact immutable
        # island.  In that narrow case the recent pair need not itself touch
        # the boundary.  One-sided current raw, a cached map alone, one recent
        # piece, a vehicle-length body, or anything outside the unchanged
        # quarter-metre support remains fail-closed.
        current_proved_multiview = bool(
            record.get('recent_missed_pinned_island_raw') is True and
            region.get('geometry_key') in current_proved_keys and
            len(shapes) >= 2 and current_island_shapes and
            all(support.covers(shape) for shape in shapes) and
            _longest_rectangle_edge(combined) <=
                region['minimum_sparse_span_m'] / 6. + 1e-9)
        boundary_supported = all(
            support.covers(shape) and
            shape.distance(boundary) <= tolerance + 1e-9
            for shape in shapes)
        compact_cap_fragment = _fresh_closed_island_cap_fragment(
            shapes,region,current_island_shapes)
        if ((len(current_island_shapes) >= 2 or continued_island or
                current_proved_multiview)
                and current_island_shapes and
                support.covers(combined.centroid) and
                (boundary_supported or
                 (current_closed_island_proof and compact_interior) or
                 compact_cap_fragment or current_proved_multiview)):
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


def _mapped_unconditioned_moving_raw_shape(record, islands, padding,
                                            current_raw=(),
                                            paired_raw_proof=None):
    """Reduce only a never-road-conditioned moving hypothesis to C3 raw.

    A changing pair of roadside LiDAR faces can accumulate statistically
    significant displacement and briefly satisfy the tracker's generic
    ``MOVING`` test.  If that hypothesis is then missed, the unconstrained
    covariance projection is several metres wide even though every measured
    return belongs to one immutable, non-driving C3 island.

    This is deliberately narrower than changing the tracker classification:
    the track must never have received road-motion conditioning, and the
    exact last raw surfaces remain collision solids.  Either an independently
    decoded closed-island proof or a same-source proof spanning two separated
    physical C3 faces is required.  One roadside line is never sufficient.
    """
    if not isinstance(record, dict) or record.get('motion') != 'MOVING':
        return None
    # A stale identity may have been road-conditioned while it represented a
    # different roadside face.  Do not let that historical bit overrule a
    # fresh, same-source proof that every current return spans two immutable
    # C3 physical faces.  Without that stronger proof, retain the original
    # fail-closed rule for every identity ever conditioned as road motion.
    historically_road_conditioned=(
        record.get('ever_road_motion_conditioned') is not False)
    if historically_road_conditioned and paired_raw_proof is None:
        return None
    first = record.get('first_observed_track')
    last = record.get('last_observed_track')
    if not isinstance(first, dict) or not isinstance(last, dict):
        return None
    frames = last.get('frames')
    if (last.get('motion') != 'MOVING' or
            last.get('missed') is not False or
            last.get('usable') is not True or
            last.get('velocity_valid') is not True or
            last.get('road_motion_conditioned') is not False or
            not isinstance(frames, int) or frames < 5):
        return None
    if paired_raw_proof is not None:
        source_ids=paired_raw_proof.get('source_ids') if isinstance(
            paired_raw_proof,dict) else None
        count=paired_raw_proof.get('raw_piece_count') if isinstance(
            paired_raw_proof,dict) else None
        if (paired_raw_proof.get('evidence_mode')!=
                'PINNED_C3_PAIRED_UNCONDITIONED_MOVING_RAW' or
                not isinstance(source_ids,(list,tuple)) or
                len(source_ids)!=2 or source_ids[0]==source_ids[1] or
                any(not isinstance(value,str) or not value
                    for value in source_ids) or
                not isinstance(count,int) or count<2 or
                paired_raw_proof.get('track_id')!=last.get('id') or
                paired_raw_proof.get('source_ns')!=last.get('observed_ns') or
                paired_raw_proof.get('raw_collision_preserved') is not True or
                paired_raw_proof.get('c3_physical_hard_gate_preserved') is
                    not True or
                paired_raw_proof.get('road_motion_conditioned') is not False):
            return None
        return _exact_track_raw_shape(last,padding)
    if historically_road_conditioned:
        return None
    # Reuse the closed-island geometry proof without weakening its existing
    # UNKNOWN-only public contract.  Classification fields are normalized in
    # a private copy solely for that predicate; the stored tracker evidence
    # and its collision metadata remain unchanged.
    proxy = dict(record, motion='UNKNOWN', ever_velocity_valid=False,
                 ever_classified_actor=False)
    proxy['first_observed_track'] = dict(
        first, motion='UNKNOWN', velocity_valid=False)
    proxy['last_observed_track'] = dict(
        last, motion='UNKNOWN', velocity_valid=False)
    return _mapped_unknown_raw_shape(
        proxy, (), islands, padding, current_raw)


def _recent_missed_pinned_island_raw_shape(record, islands, padding):
    """Replay only a short exact raw proof on a previously proved island.

    This closes a planner-frame gap without turning tracker identity into map
    evidence.  The island was already proved from a coherent current source,
    is SHA-pinned and has no driving centerline.  The missed row must contain
    multiple compact raw pieces still lying on that same immutable boundary.
    """
    if (not isinstance(record,dict) or
            record.get('recent_missed_pinned_island_raw') is not True):
        return None
    last=record.get('last_observed_track')
    pieces=last.get('source_footprints_raw') if isinstance(last,dict) else None
    if not isinstance(pieces,(list,tuple)) or len(pieces)<2:
        return None
    shapes=[]
    for piece in pieces:
        if not isinstance(piece,(list,tuple)) or len(piece)!=8:return None
        try:values=[(float(point[0]),float(point[1])) for point in piece]
        except (TypeError,ValueError,IndexError):return None
        if not all(math.isfinite(value) for point in values for value in point):
            return None
        shape=Polygon(values)
        if shape.is_empty or not shape.is_valid or shape.area<=0.:return None
        shapes.append(shape)
    combined=unary_union(shapes)
    for region in _pinned_island_candidates(combined,islands):
        support=_pinned_island_support(region)
        tolerance=region['support_padding']
        # A compact fragment may be a permanent island return.  A full
        # vehicle-length side cannot use this bridge even if one face happens
        # to align with the boundary.  The limit is derived from the existing
        # three-body sparse-span contract, not a new vehicle constant.
        compact_limit=region['minimum_sparse_span_m']/6.
        # At least one exact piece must still touch the surveyed boundary.
        # Other compact pieces may be returns from the interior face of the
        # same closed protection structure, but every one remains bounded by
        # its immutable support.  Zero-boundary interior objects stay on the
        # conservative passenger-projection path.
        boundary_supported=sum(
            shape.distance(region['boundary'])<=tolerance+1e-9
            for shape in shapes)
        strict_support=all(support.covers(shape) for shape in shapes)
        # At a surveyed closed-island cap, a time-aligned paired return can
        # straddle the cap endpoint by more than the quarter-metre absolute
        # registration band while remaining inside the unchanged 2x tracking
        # support band.  This is not a global tolerance increase: the island
        # must already have an independent coherent-source proof, at least two
        # exact recent pieces must each touch its immutable boundary, their
        # combined centroid stays in the strict support, and the existing
        # compact-fragment bound still rejects a vehicle-length side.  Current
        # and stored raw collision geometry remain present byte-for-byte.
        track_support_band=region.get('track_support_band_m')
        bounded_cap_tail=False
        if (not strict_support and len(shapes)>=2 and
                boundary_supported>=2 and
                isinstance(track_support_band,(int,float)) and
                not isinstance(track_support_band,bool) and
                math.isfinite(track_support_band) and
                tolerance<=track_support_band<=1.):
            ring,holes,_=region['geometry_key']
            track_support=_cached_pinned_island_support(
                ring,holes,float(track_support_band))
            bounded_cap_tail=(
                all(support.covers(shape.centroid) for shape in shapes) and
                all(track_support.covers(shape) for shape in shapes))
            if not bounded_cap_tail:
                # Time-aligned cap returns can include a short tail beyond
                # the isotropic track band while still crossing the surveyed
                # cap.  Admit only that longitudinal case: the pinned island
                # must be strongly elongated, every centroid remains inside
                # the unchanged track support, lateral extent stays inside
                # the strict registration band, and longitudinal extent is
                # bounded by the existing track + registration bands.  A
                # side return, compact square island or detached object
                # cannot use this cap-only envelope.
                rectangle=region['shape'].minimum_rotated_rectangle
                coordinates=(list(rectangle.exterior.coords)[:4]
                    if rectangle.geom_type=='Polygon' else [])
                edges=[]
                for first,second in zip(
                        coordinates,coordinates[1:]+coordinates[:1]):
                    dx=second[0]-first[0];dy=second[1]-first[1]
                    edges.append((math.hypot(dx,dy),dx,dy))
                if len(edges)==4:
                    length,dx,dy=max(edges,key=lambda row:row[0])
                    width=min(row[0] for row in edges)
                    if length>0. and width>0. and length>=3.*width:
                        ux,uy=dx/length,dy/length
                        vx,vy=-uy,ux
                        island_coordinates=list(
                            region['shape'].exterior.coords)[:-1]
                        island_long=[ux*x+uy*y
                            for x,y in island_coordinates]
                        island_side=[vx*x+vy*y
                            for x,y in island_coordinates]
                        long_low,long_high=min(island_long),max(island_long)
                        side_low,side_high=min(island_side),max(island_side)
                        cap_extension=track_support_band+tolerance
                        low_tail=False;high_tail=False;cap_bounded=True
                        for shape in shapes:
                            if not track_support.covers(shape.centroid):
                                cap_bounded=False;break
                            points=list(shape.exterior.coords)[:-1]
                            along=[ux*x+uy*y for x,y in points]
                            across=[vx*x+vy*y for x,y in points]
                            if (min(across)<side_low-tolerance-1e-9 or
                                    max(across)>side_high+tolerance+1e-9 or
                                    min(along)<long_low-cap_extension-1e-9 or
                                    max(along)>long_high+cap_extension+1e-9):
                                cap_bounded=False;break
                            low_tail=low_tail or min(along)<long_low-tolerance
                            high_tail=high_tail or max(along)>long_high+tolerance
                        bounded_cap_tail=bool(cap_bounded and
                            low_tail!=high_tail)
        if (_longest_rectangle_edge(combined)<=compact_limit+1e-9 and
                support.covers(combined.centroid) and
                boundary_supported>=1 and
                (strict_support or bounded_cap_tail)):
            result=unary_union([Polygon(inflate(piece,padding))
                                for piece in pieces])
            return result if not result.is_empty and result.is_valid else None
    return None


def _mapped_anchor_covers(record, shape):
    anchor = (record.get('mapped_physical_infrastructure_anchor_shape')
        if isinstance(record, dict) else None)
    if (anchor is None or anchor.is_empty or not anchor.is_valid or
            shape is None or shape.is_empty or not shape.is_valid):
        return False
    tolerance = .25 + 1e-9
    return bool(anchor.buffer(tolerance).covers(shape) and
        anchor.intersects(shape))


def _exact_track_raw_shape(track, padding):
    pieces = track.get('source_footprints_raw') if isinstance(track, dict) \
        else None
    if not pieces:
        return None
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
        raw = Polygon(values)
        if raw.is_empty or not raw.is_valid or raw.area <= 0.:
            return None
        shapes.append(Polygon(inflate(piece, padding)))
    result = unary_union(shapes)
    return result if not result.is_empty and result.is_valid else None


def _retained_unclassified_missed_raw_shape(track, previous, padding):
    """Keep the last exact surface for a never-classified short miss.

    An unusable UNKNOWN birth has neither a measured vehicle body nor a
    measured velocity.  Promoting its two small LiDAR faces to the tracker's
    passenger-car prior on the first missed frame can turn sub-metre roadside
    clutter into a many-metre collision solid.  The normal guard already owns
    the exact raw surface and its braking-distance check.  Retain that surface
    for the same 0.6 s derived-track freshness window, while leaving every
    classified/velocity-valid vehicle on the existing covariance projection.

    Planning can legitimately skip the track's one measured callback and see
    its first row only after the tracker marks it missed.  The missed row still
    carries that exact measured source footprint, age and source timestamps.
    Those intrinsic fields may establish raw-only collision state; requiring a
    pre-existing SceneMemory polygon otherwise falls through to the synthetic
    passenger prior solely because of callback scheduling.  A prior record, if
    present, must still be the same never-classified state and can never be
    downgraded from a classified/velocity-valid actor.
    """
    if (not isinstance(track, dict) or not isinstance(previous, dict) or
            track.get('motion') != 'UNKNOWN' or
            track.get('missed') is not True or
            track.get('usable') is not False or
            track.get('velocity_valid') is not False):
        return None
    if previous and (
            previous.get('unclassified_raw_collision_only') is not True or
            previous.get('motion') != 'UNKNOWN' or
            previous.get('ever_velocity_valid') is not False or
            previous.get('ever_classified_actor') is not False):
        return None
    observed = track.get('observed_ns')
    state_source = track.get('state_source_ns')
    previous_observed = previous.get('observed_ns')
    age = track.get('age_s')
    if (type(observed) is not int or type(state_source) is not int or
            not 0 <= state_source - observed <= DERIVED_TRACK_FRESHNESS_NS or
            isinstance(age, bool) or not isinstance(age, (int, float)) or
            not math.isfinite(age) or not 0. <= age <= .6):
        return None
    if previous and (type(previous_observed) is not int or
            not 0 <= observed - previous_observed <=
                DERIVED_TRACK_FRESHNESS_NS):
        return None
    raw = _exact_track_raw_shape(track, padding)
    shape = previous.get('shape')
    if raw is None:return None
    if (shape is not None and not shape.is_empty and shape.is_valid and
            shape.buffer(1e-9).covers(raw)):
        return shape
    return raw


def _continues_mapped_unknown_raw(track, previous, shape, source,
                                  current_piece_keys):
    """Carry a pinned verdict across one exact, stationary re-observation.

    A fresh tracker row normally replaces the SceneMemory record.  Without
    this continuity check it also discarded a prior map verdict, so the next
    missed row expanded the same sub-metre C3 return by its covariance.  The
    carry is deliberately narrower than tracker association: same identity is
    supplied by the caller key, source time must be measured (not predicted),
    the gap stays inside the configured 1.2 s missed lifetime, and the exact
    raw support must remain inside the immutable last independently pinned
    anchor.  This path never advances that anchor.
    """
    if (not isinstance(track, dict) or not isinstance(previous, dict) or
            previous.get('mapped_physical_infrastructure_raw_only') is not True or
            previous.get('motion') != 'UNKNOWN' or
            previous.get('ever_velocity_valid') is not False or
            previous.get('ever_classified_actor') is not False or
            track.get('motion') != 'UNKNOWN' or
            track.get('missed') is not False or
            track.get('usable') is not False or
            track.get('velocity_valid') is not False):
        return False
    observed = track.get('observed_ns')
    state_source = track.get('state_source_ns')
    previous_observed = previous.get('observed_ns')
    if (type(source) is not int or type(observed) is not int or observed <= 0 or
            state_source != observed or observed != source or
            type(previous_observed) is not int or
            not 0 <= observed - previous_observed <= 1_200_000_000):
        return False
    pieces=track.get('source_footprints_raw') or ()
    try:
        piece_keys={tuple(sorted((float(point[0]),float(point[1]))
            for point in piece)) for piece in pieces if len(piece)==8}
    except (TypeError,ValueError,IndexError):
        return False
    if (not pieces or len(piece_keys)!=len(pieces) or
            not piece_keys.issubset(current_piece_keys)):
        return False
    return _mapped_anchor_covers(previous, shape)


def _anchored_missed_unknown_raw_shape(track, previous, padding, source):
    """Retain an immutable pinned shape only inside the tracker missed TTL.

    The planner can legitimately skip the intervening measured tracker row.
    In that case ``track.observed_ns`` advances while the SceneMemory record
    still names the older observation.  The identity alone is insufficient,
    so accept that bridge only when the current track's exact last measured
    raw support remains inside the immutable independently pinned anchor.
    Neither the bridge nor a later missed row may advance that anchor.
    """
    if (not isinstance(track, dict) or not isinstance(previous, dict) or
            previous.get('mapped_physical_infrastructure_raw_only') is not True or
            previous.get('motion') != 'UNKNOWN' or
            previous.get('ever_velocity_valid') is not False or
            previous.get('ever_classified_actor') is not False or
            track.get('motion') != 'UNKNOWN' or
            track.get('missed') is not True or
            track.get('usable') is not False or
            track.get('velocity_valid') is not False):
        return None
    observed = track.get('observed_ns')
    state_source = track.get('state_source_ns')
    previous_observed = previous.get('observed_ns')
    age = track.get('age_s')
    if (type(source) is not int or type(observed) is not int or
            type(state_source) is not int or state_source != source or
            type(previous_observed) is not int or
            not 0 <= observed - previous_observed <= 1_200_000_000 or
            isinstance(age, bool) or not isinstance(age, (int, float)) or
            not math.isfinite(age) or not 0. <= age <= 1.2 or
            not 0 <= source - observed <= 1_200_000_000):
        return None
    last = previous.get('last_observed_track')
    if (not isinstance(last, dict) or last.get('motion') != 'UNKNOWN' or
            last.get('velocity_valid') is True):
        return None
    raw = _exact_track_raw_shape(track, padding)
    if not _mapped_anchor_covers(previous, raw):
        return None
    anchor = previous.get('mapped_physical_infrastructure_anchor_shape')
    shape = unary_union((anchor, raw))
    return shape if not shape.is_empty and shape.is_valid else None


def _anchored_missed_unconditioned_moving_raw_shape(
        track, previous, padding, source):
    """Carry a freshly C3-proved unconditioned track for at most 0.6 s."""
    if (not isinstance(track, dict) or not isinstance(previous, dict) or
            previous.get('mapped_physical_infrastructure_raw_only') is not True or
            previous.get('motion') != 'MOVING' or
            previous.get('ever_road_motion_conditioned') is not False or
            track.get('motion') != 'MOVING' or
            track.get('missed') is not True or
            track.get('velocity_valid') is not True or
            track.get('road_motion_conditioned') is not False):
        return None
    last = previous.get('last_observed_track')
    if (not isinstance(last, dict) or
            last.get('road_motion_conditioned') is not False):
        return None
    observed = track.get('observed_ns')
    state_source = track.get('state_source_ns')
    previous_observed = previous.get('observed_ns')
    age = track.get('age_s')
    if (type(source) is not int or type(observed) is not int or
            type(state_source) is not int or state_source != source or
            type(previous_observed) is not int or
            not 0 <= observed - previous_observed <=
                DERIVED_TRACK_FRESHNESS_NS or
            isinstance(age, bool) or not isinstance(age, (int, float)) or
            not math.isfinite(age) or not 0. <= age <= .6 or
            not 0 <= source - observed <= DERIVED_TRACK_FRESHNESS_NS):
        return None
    raw = _exact_track_raw_shape(track, padding)
    if not _mapped_anchor_covers(previous, raw):
        return None
    anchor = previous.get('mapped_physical_infrastructure_anchor_shape')
    shape = unary_union((anchor, raw))
    return shape if not shape.is_empty and shape.is_valid else None


def _mapped_missed_unknown_raw_shape(track, previous, runs, islands,
                                     current_proved_islands, proved_islands,
                                     padding, current_raw, source):
    """Keep measured raw support for one fail-closed missed C3 track.

    ``runs`` and ``islands`` are both fresh proofs from the current complete
    scene.  Omitting runs here allowed an UNKNOWN roadside face that was
    proved against a pinned C3 line while measured to expand through its
    unbounded tracker covariance as soon as it became missed.
    """
    if (not isinstance(track, dict) or track.get('motion') != 'UNKNOWN' or
            track.get('missed') is not True or
            track.get('usable') is not False or
            track.get('road_motion_conditioned') is not False or
            track.get('velocity_valid') is not False):
        return None
    observed=track.get('observed_ns');state_source=track.get('state_source_ns')
    age=track.get('age_s')
    if (type(source) is not int or type(observed) is not int or
            type(state_source) is not int or state_source != source or
            isinstance(age,bool) or not isinstance(age,(int,float)) or
            not math.isfinite(age) or not 0. <= age <= 1.2 or
            not 0 <= source-observed <= 1_200_000_000):
        return None
    if previous:
        if (not isinstance(previous, dict) or
                previous.get('motion') != 'UNKNOWN' or
                previous.get('ever_velocity_valid') is not False or
                previous.get('ever_classified_actor') is not False):
            return None
        first = previous.get('first_observed_track')
    else:
        first = track
    # A missed tracker row carries the exact raw footprints of its most recent
    # measured observation.  Use that row rather than a SceneMemory record
    # that can legitimately lag by one planner transaction.  For a pinned,
    # centerline-free closed C3 island, two such recent raw pieces plus at
    # least one current exact island return are the same geometric proof the
    # fresh-row classifier applies; the current raw collision solid remains.
    last = track
    if not isinstance(first, dict) or not isinstance(last, dict):
        return None
    record = dict(motion='UNKNOWN', first_observed_track=first,
        last_observed_track=last, ever_velocity_valid=False,
        ever_classified_actor=False,
        recent_missed_pinned_island_raw=bool(
            age <= 1.2 and source-observed <= 1_200_000_000))
    recent=_recent_missed_pinned_island_raw_shape(
        record,proved_islands,padding)
    if recent is not None:return recent
    return _mapped_unknown_raw_shape(
        record, runs, islands, padding, current_raw,
        current_proved_islands)

class SceneMemory:
    def __init__(self,provider,*,cached_observation_properties=False,
            static_history_filter=None):
        self.provider=provider;self.static=DStaticObservationMemory();self.vehicles={};self.geometry=GeometryCollection();self.tree=STRtree([]);self.debug={};self.timing_ms={};self._coalesced_missed_aliases={};self._unknown_alias_edges={};self._proved_pinned_islands={};self._collision_parts={};self._static_raw_shapes={};self.static_history_filter=static_history_filter;self._static_history_filter_debug={};self._static_history_future=None;self._static_history_payload=None;self._static_history_last_submitted_source=None;self._static_history_last_completed_source=None;self._pending_static_rows={};self._static_history_worker_error=None
        if cached_observation_properties:
            from .observation_properties import CachedObservationProperties
            self.static=CachedObservationProperties()

    def _apply_ready_static_history(self):
        """Commit a completed history-only classification between plans.

        Pending raw shapes remain collision solids until this exact source is
        committed.  A worker failure therefore retains occupancy instead of
        inventing free space.  It never publishes or renews a Planning output.
        """
        future=self._static_history_future
        if future is None or not future.done():return None
        payload=self._static_history_payload
        self._static_history_future=None;self._static_history_payload=None
        try:
            positions=tuple(future.result())
            rows=payload['rows']
            if (any(type(position)is not int or not 0<=position<len(rows)
                    for position in positions) or
                    len(set(positions))!=len(positions)):
                raise ValueError('invalid static-history worker result')
        except Exception as error:
            self._static_history_worker_error=repr(error)
            return dict(error=repr(error),applied=False)
        selected=tuple(rows[position] for position in positions)
        raw_shapes=getattr(self,'_static_raw_shapes',{})
        for piece,_,shape in selected:
            raw_shapes[id(shape)]=(shape,tuple(tuple(float(value)
                for value in point[:2]) for point in piece))
        static_input=([row[2] for row in selected]
            if getattr(self.static,'accepts_prepared_shapes',False) else
            [row[0] for row in selected])
        self.static.update(static_input,payload['index'],payload['ego'],
            payload['rear'],payload['padding'],pose=payload['pose'],
            stamp=payload['source'],now=payload['now'])
        completed=payload['source']
        if type(completed)is int:
            self._pending_static_rows={piece_key:row for piece_key,row in
                self._pending_static_rows.items()
                if type(row[0])is not int or row[0]>completed}
        self._static_history_last_completed_source=completed
        self._static_history_worker_error=None
        return dict(applied=True,source_ns=completed,
            submitted_rows=len(rows),selected_rows=len(selected))
    @property
    def tracks(self):return self.static.tracks
    @property
    def cells(self):return self.static.cells+list(self.vehicles.values())
    def exact_path_sweeps_clear(self,rows,body_margin,reference_margin,
            tracking_limit):
        """Prove the unchanged NORMAL body/axle predicates have no hit.

        NORMAL historically queries the obstacle STRtree once for every path
        segment and computes an exact distance to every broad-phase candidate.
        Complex raw surfaces made those repeated distances dominate Planning.
        Cached path buffers are conservative supersets of the unchanged
        distance floors, so a non-intersection proves the original predicate
        clear using only prepared topology checks.  A possible hit returns
        ``False`` and NORMAL runs its original ordered exact predicate to
        retain the first-conflict distance and provenance.
        """
        if not rows:return True
        # GEOS represents every quadrant with 16 chords by default.  Inflate
        # the probe radius by sec(pi/64), making every chord lie outside the
        # requested Euclidean-distance circle instead of inside it.
        chord_scale=1./math.cos(math.pi/64.)
        metadata_by_identity=getattr(
            self,'collision_metadata_by_identity',{})
        def prepared_probe(shape,margin):
            radius=(float(margin)+1e-9)*chord_scale
            cached=getattr(shape,'prepared_buffer',None)
            if callable(cached):return cached(radius)
            probe=shape.buffer(radius)
            return probe,prep(probe)
        for _,body,axle in rows:
            for shape,margin in ((body,body_margin),
                                 (axle,reference_margin)):
                probe,prepared=prepared_probe(shape,margin)
                for obstacle in self.tree.query(probe):
                    metadata=metadata_by_identity.get(id(obstacle),{})
                    effective=(min(float(margin),float(tracking_limit))
                        if isinstance(metadata,dict) and
                        metadata.get('solid_source')=='MAPPED_CURRENT_RAW' and
                        metadata.get('paired_physical_face_proof') is True
                        else float(margin))
                    candidate_prepared=prepared
                    if effective<float(margin):
                        _,candidate_prepared=prepared_probe(shape,effective)
                    if candidate_prepared.intersects(obstacle):return False
        return True
    def exact_first_path_conflict(self,rows,body_margin,reference_margin,
            tracking_limit):
        """Run NORMAL's ordered exact path predicate in one indexed pass.

        A possible buffered hit used to make NORMAL repeat the whole STRtree
        walk with exact distances.  Preserve first-segment and body-before-
        axle safety priority, query each conservative probe separately to
        avoid the old combined-AABB candidate explosion, and retain the
        unchanged exact GEOS distance as the final conflict predicate.
        """
        if not rows:return dict(verified=True,clear=True)
        chord_scale=1./math.cos(math.pi/64.)
        metadata_by_identity=getattr(
            self,'collision_metadata_by_identity',{})
        indexed=getattr(self,'_indexed_collision_shapes',())
        prepared_cache={}
        def prepared_probe(shape,margin):
            key=(id(shape),float(margin))
            cached=prepared_cache.get(key)
            if cached is not None and cached[0] is shape:return cached[1]
            radius=(float(margin)+1e-9)*chord_scale
            factory=getattr(shape,'prepared_buffer',None)
            if callable(factory):probe,prepared=factory(radius)
            else:
                probe=shape.buffer(radius);prepared=prep(probe)
            prepared_cache[key]=(shape,(probe,prepared))
            return probe,prepared
        # Dense normal-driving scenes used to issue two obstacle-tree queries
        # for every 0.5 m path segment.  The relation is symmetric: build one
        # tree over the already cached conservative path probes, query it once
        # per collision solid, and then restore the original ordered
        # segment/body-before-axle decision.  Exact GEOS distance and the
        # per-solid mapped margin remain the final predicates.  Sparse scenes
        # retain the old lazy loop, which can stop before constructing the
        # rest of the path.
        if len(indexed)>=32:
            entries=[];probes=[]
            for segment_index,body,axle in rows:
                for shape,requested,gate in (
                        (body,float(body_margin),'BODY_DISTANCE'),
                        (axle,float(reference_margin),'REFERENCE_DISTANCE')):
                    probe,prepared=prepared_probe(shape,requested)
                    entries.append((int(segment_index),shape,requested,gate,
                        probe,prepared))
                    probes.append(probe)
            if not entries:return dict(verified=True,clear=True)
            path_tree=STRtree(probes)
            probe_positions={}
            for position,probe in enumerate(probes):
                probe_positions.setdefault(id(probe),[]).append(position)
            best_position=len(entries);best=None
            for obstacle in indexed:
                candidates=path_tree.query(obstacle)
                if len(candidates)==0:continue
                paired=None
                for candidate in candidates:
                    positions=(probe_positions.get(id(candidate),())
                        if hasattr(candidate,'geom_type') else
                        (int(candidate),))
                    for position in positions:
                        if position>=best_position:continue
                        segment_index,shape,requested,gate,_,prepared=\
                            entries[position]
                        # Map provenance can only reduce the original
                        # requested margin.  Reject a miss at that conservative
                        # outer margin before invoking its lazy exact C3 proof.
                        if not prepared.intersects(obstacle):continue
                        if paired is None:
                            metadata=metadata_by_identity.get(
                                id(obstacle),{})
                            paired=(isinstance(metadata,dict) and
                                metadata.get('solid_source')==
                                    'MAPPED_CURRENT_RAW' and
                                metadata.get('paired_physical_face_proof')
                                    is True)
                        required=(min(requested,float(tracking_limit))
                            if paired else requested)
                        candidate_prepared=prepared
                        if required<requested:
                            _,candidate_prepared=prepared_probe(shape,required)
                        if not candidate_prepared.intersects(obstacle):continue
                        distance=float(shape.distance(obstacle))
                        if distance<=required:
                            best_position=position
                            best=dict(verified=True,clear=False,
                                segment_index=segment_index,solid=obstacle,
                                gate=gate,distance_m=distance,
                                required_m=float(required))
            return best if best is not None else dict(
                verified=True,clear=True)
        for segment_index,body,axle in rows:
            pairs=((body,float(body_margin),'BODY_DISTANCE'),
                (axle,float(reference_margin),'REFERENCE_DISTANCE'))
            for shape,requested,gate in pairs:
                probe,prepared=prepared_probe(shape,requested)
                for candidate in self.tree.query(probe):
                    obstacle=(candidate if hasattr(candidate,'geom_type') else
                        indexed[int(candidate)])
                    if not prepared.intersects(obstacle):continue
                    metadata=metadata_by_identity.get(id(obstacle),{})
                    paired=(isinstance(metadata,dict) and
                        metadata.get('solid_source')=='MAPPED_CURRENT_RAW' and
                        metadata.get('paired_physical_face_proof') is True)
                    required=(min(requested,float(tracking_limit))
                        if paired else requested)
                    candidate_prepared=prepared
                    if required<requested:
                        _,candidate_prepared=prepared_probe(shape,required)
                        if not candidate_prepared.intersects(obstacle):continue
                    distance=float(shape.distance(obstacle))
                    if distance<=required:
                        return dict(verified=True,clear=False,
                            segment_index=int(segment_index),solid=obstacle,
                            gate=gate,distance_m=distance,
                            required_m=float(required))
        return dict(verified=True,clear=True)
    def update(self,observed,index,ego,rear,padding,*,pose,stamp,now):
        timing={};started=time.perf_counter();mark=started
        value=self.provider();scene=value.get('observation_scene',{});source=scene.get('source_ns')
        provider_owner=getattr(self.provider,'__self__',None)
        moving_raw_resolver=getattr(provider_owner,
            '_unconditioned_moving_paired_raw_proof',None)
        timing['provider']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        def key(piece):
            return tuple(sorted((float(p[0]),float(p[1])) for p in piece))
        # Planning can validate one admitted sensor transaction more than once
        # before the next source arrives.  Its current raw collision polygons,
        # static history and non-missed vehicle shapes are immutable for that
        # transaction, so rebuilding all GEOS parts and the same STRtree only
        # adds callback contention.  Keep an exact immutable observation key;
        # a changed auxiliary view cannot accidentally reuse the old index.
        #
        # Missed tracks are deliberately excluded: their projected collision
        # envelope depends on ``now`` even while the source stamp is fixed.
        # Pose-based behind retirement may wait for the next distinct source;
        # retaining a solid slightly longer is conservative and never proves
        # free space.
        observation_key=tuple(tuple(tuple(float(value) for value in point)
            for point in piece) for piece in observed)
        reuse=getattr(self,'_collision_source_reuse',None)
        tracks=value.get('tracks',()) if isinstance(value,dict) else ()
        time_dependent=any(isinstance(track,dict) and track.get('missed')
            for track in tracks)
        if (not time_dependent and reuse is not None and reuse[0] is value and
                reuse[1:]==(source,stamp,float(padding),observation_key)):
            timing.update(same_source_collision_reused=True,
                pose_retirement_deferred_conservatively=True,
                total=(time.perf_counter()-started)*1000.)
            self.timing_ms=timing
            self.debug=dict(self.debug,
                same_source_collision_reused=True,
                pose_retirement_deferred_conservatively=True)
            return self.geometry
        # The same padded current polygon used to be rebuilt independently by
        # the drivable-history filter, DStaticObservationMemory, and the final
        # collision index.  Construct it once per admitted source and pass the
        # immutable GEOS object through all three consumers.  This is only an
        # allocation/cache change: every original current raw solid remains in
        # the final geometry and every exact predicate uses the same padding.
        observed_rows=[]
        observed_shapes_by_key={}
        for piece in observed:
            piece_key=key(piece)
            shape=Polygon(inflate(piece,padding))
            observed_rows.append((piece,piece_key,shape))
            observed_shapes_by_key.setdefault(piece_key,shape)
        timing['current_geometry']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        infrastructure=value.get('mapped_physical_infrastructure_nontraffic',{})
        scene_points=scene.get('points',[]) if isinstance(scene,dict) else []
        scene_rows=[]
        if isinstance(scene_points,list) and len(scene_points)%8==0:
            for offset in range(0,len(scene_points),8):
                piece=scene_points[offset:offset+8]
                scene_rows.append((piece,key(piece)))
        scene_keys={piece_key for _,piece_key in scene_rows}
        infrastructure_runs=_mapped_infrastructure_runs(
            infrastructure,source)
        infrastructure_islands=_mapped_infrastructure_islands(
            infrastructure,source)
        static_islands=_mapped_infrastructure_islands(
            infrastructure,source,require_excluded=False)
        # A coherent current raw proof may be reused only as immutable map
        # geometry for the short recent-missed bridge above.  Static-history
        # retirement continues to use ``static_islands`` from this source and
        # never consumes this cache.
        for region in static_islands:
            self._proved_pinned_islands.setdefault(
                region['geometry_key'],region)
        proved_pinned_islands=tuple(self._proved_pinned_islands.values())
        mapped_current=_mapped_current_raw(
            infrastructure,source,scene_points,scene_keys=scene_keys)
        mapped_keys={key(piece) for piece in mapped_current}
        paired_physical_face_keys=_paired_physical_face_keys(
            infrastructure,source,scene_keys)
        margin_only_face_keys=set()
        for row in infrastructure.get(
                'accepted_paired_physical_faces',()) if isinstance(
                    infrastructure,dict) else ():
            if (not isinstance(row,dict) or
                    row.get('raw_margin_only') is not True):continue
            try:
                piece_key=tuple(sorted((float(point[0]),float(point[1]))
                    for point in row.get('footprint',())))
            except (TypeError,ValueError,IndexError):continue
            if piece_key in paired_physical_face_keys:
                margin_only_face_keys.add(piece_key)
        strong_paired_physical_face_keys=(paired_physical_face_keys-
            margin_only_face_keys)
        timing['mapped_decode']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        static_started=mark
        async_history=self._apply_ready_static_history()
        timing['static_async_apply']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        if async_history is not None:
            timing['static_async_result']=async_history
        retired_static_history=0
        pruned_static_history=0
        if mapped_keys and static_islands:
            retired_indices=_mapped_static_history_indices(
                self.static.tracks,static_islands)
            residuals=_mapped_static_history_residuals(
                self.static.tracks,static_islands,mapped_current,
                retired_indices)
            retained=[]
            for track_index,record in enumerate(self.static.tracks):
                if track_index in retired_indices:
                    retired_static_history+=1
                    continue
                if track_index in residuals:
                    residual=residuals[track_index]
                    if residual is None:
                        retired_static_history+=1
                        continue
                    # Confirmation belonged to the long, immutable island
                    # core.  Keep the outside residual as immediate
                    # occupancy, but require it to earn confirmation again.
                    updated=dict(record,shape=residual,confirmed=False,
                        count=1,seen_sequence=self.static.sequence,
                        clear_frames=0,recent_shapes=(residual,))
                    retained.append(updated)
                    pruned_static_history+=1
                    continue
                retained.append(record)
            self.static.tracks=retained
        # A compact return proved to be two surveyed C3 faces is still kept
        # as exact current collision geometry.  It must not simultaneously
        # survive as an ordinary STATIC_HISTORY solid: that duplicate loses
        # the paired-face provenance and re-applies the generic obstacle
        # margin to the same physical surface.  This can happen when the
        # first one or two views predate the coherent paired-face proof.
        # Remove only the area occupied by the current proved footprint; any
        # unrelated part of a merged static record remains conservative and
        # has to earn confirmation again.
        if strong_paired_physical_face_keys and self.static.tracks:
            paired_shapes=[]
            for piece,piece_key in scene_rows:
                if piece_key not in strong_paired_physical_face_keys:continue
                shape=observed_shapes_by_key.get(piece_key)
                try:
                    if shape is None:shape=Polygon(inflate(piece,padding))
                except (TypeError,ValueError,IndexError):continue
                if not shape.is_empty and shape.is_valid and shape.area>0.:
                    paired_shapes.append(shape)
            if paired_shapes:
                paired_union=unary_union(paired_shapes)
                retained=[]
                for record in self.static.tracks:
                    shape=(record.get('shape')
                           if isinstance(record,dict) else None)
                    if (shape is None or shape.is_empty or
                            not shape.is_valid):
                        retained.append(record);continue
                    overlap=shape.intersection(paired_union)
                    if overlap.is_empty or overlap.area<=1e-8:
                        retained.append(record);continue
                    residual=shape.difference(paired_union)
                    if (residual.is_empty or not residual.is_valid or
                            residual.area<=1e-8):
                        retired_static_history+=1
                        continue
                    retained.append(dict(record,shape=residual,
                        confirmed=False,count=1,
                        seen_sequence=self.static.sequence,
                        clear_frames=0,recent_shapes=(residual,)))
                    pruned_static_history+=1
                self.static.tracks=retained
        timing['static_retirement']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        static_covered_keys=set()
        async_filter=False
        if source is not None and source==value.get('source_stamp_ns'):
            owned={key(piece) for t in value.get('tracks',[]) if t['observed_ns']==source for piece in t.get('source_footprints_raw',[])}
            unowned_rows=[]
            for piece,piece_key in scene_rows:
                if (len(piece)==8 and piece_key not in owned and
                        piece_key not in mapped_keys and
                        piece_key not in paired_physical_face_keys):
                    shape=observed_shapes_by_key.get(piece_key)
                    if shape is None:
                        shape=Polygon(inflate(piece,padding))
                        observed_shapes_by_key[piece_key]=shape
                    unowned_rows.append((piece,piece_key,shape))
            unfiltered_count=len(unowned_rows)
            raw_shapes=getattr(self,'_static_raw_shapes',{})
            history_filter=self.static_history_filter
            async_filter=bool(history_filter is not None and
                getattr(history_filter,'async_enabled',False))
            if async_filter:
                # Classification changes temporal history only.  Keep every
                # candidate from the in-flight source and the newest source
                # as pending collision occupancy while a dedicated process
                # evaluates the surveyed-road predicate.  Intermediate
                # sources are neither classifier inputs nor confirmed static
                # history; retaining all of them made a slow worker grow an
                # unbounded collision index.  Current raw geometry is still
                # indexed below, the in-flight source remains fail-closed,
                # and confirmed history is unchanged.
                pending={}
                payload=self._static_history_payload
                if (self._static_history_future is not None and
                        isinstance(payload,dict)):
                    pending_source=payload.get('source')
                    for piece,piece_key,shape in payload.get('rows',()):
                        pending[piece_key]=(pending_source,shape,
                            tuple(tuple(float(value) for value in point[:2])
                                for point in piece))
                for piece,piece_key,shape in unowned_rows:
                    pending[piece_key]=(source,shape,
                        tuple(tuple(float(value) for value in point[:2])
                            for point in piece))
                self._pending_static_rows=pending
                scheduled=False
                if (self._static_history_future is None and
                        source!=self._static_history_last_submitted_source):
                    try:
                        self._static_history_future=\
                            history_filter.submit_prepared(unowned_rows)
                        self._static_history_payload=dict(rows=tuple(
                            unowned_rows),index=index,ego=ego,rear=rear,
                            padding=padding,pose=tuple(pose),source=source,
                            now=now)
                        self._static_history_last_submitted_source=source
                        scheduled=True
                    except Exception as error:
                        self._static_history_worker_error=repr(error)
                        self._static_history_future=None
                        self._static_history_payload=None
                self._static_history_filter_debug=dict(
                    basis=history_filter.BASIS,
                    execution='LATEST_VALUE_PROCESS_V1',
                    current_unowned_raw=unfiltered_count,
                    current_drivable_raw=None,
                    admitted_to_static_history=0,
                    worker_scheduled=scheduled,
                    worker_busy=self._static_history_future is not None,
                    worker_error=self._static_history_worker_error,
                    last_completed_source_ns=
                        self._static_history_last_completed_source,
                    pending_raw_solids=len(self._pending_static_rows),
                    pending_raw_collision_preserved=True,
                    current_raw_collision_preserved=True,
                    c3_physical_hard_gate_preserved=True,
                    tracked_vehicle_history_unchanged=True)
            else:
                if history_filter is not None:
                    unowned_rows=history_filter.select_prepared(unowned_rows)
                drivable_count=len(unowned_rows)
                # Retain the exact raw footprint beside each immutable
                # prepared shape for the lazy pinned-C3 proof below.
                for piece,_,shape in unowned_rows:
                    raw_shapes[id(shape)]=(shape,tuple(tuple(float(value)
                        for value in point[:2]) for point in piece))
                self._static_history_filter_debug=dict(
                    basis=(history_filter.BASIS if history_filter is not None
                        else 'UNFILTERED_FAIL_CLOSED'),
                    current_unowned_raw=unfiltered_count,
                    current_drivable_raw=drivable_count,
                    admitted_to_static_history=len(unowned_rows),
                    current_raw_collision_preserved=True,
                    c3_physical_hard_gate_preserved=True,
                    tracked_vehicle_history_unchanged=True)
            timing['static_partition']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
            if not async_filter:
                static_input=([row[2] for row in unowned_rows]
                    if getattr(self.static,'accepts_prepared_shapes',False)
                    else [row[0] for row in unowned_rows])
                self.static.update(static_input,index,ego,rear,padding,
                    pose=pose,stamp=source,now=now)
            # Confirmed road-edge tiles used to survive twelve clear frames.
            # Once three distinct fresh, unobstructed views have already
            # removed a tile for at least 0.6 s, pay for a map proof only for
            # that small clear set.  Retire it early only when every recent
            # measured footprint independently resolves to the same pinned
            # C3 face(s).  Current raw, tracked actors, occluded history and
            # all unproved geometry retain the original behavior.
            single_face_resolver=getattr(provider_owner,
                '_single_physical_face_margin_proof',None)
            mapped_clear_retired=0
            if single_face_resolver is not None:
                retained=[]
                for record in self.static.tracks:
                    clear_frames=record.get('clear_frames',0)
                    last_seen=record.get('last_seen')
                    recent=tuple(record.get('recent_shapes',()))
                    eligible=(isinstance(clear_frames,int) and
                        clear_frames>=self.static.PROVISIONAL_RETIRE_CLEAR_FRAMES and
                        isinstance(last_seen,(int,float)) and
                        not isinstance(last_seen,bool) and
                        now-last_seen>=self.static.PROVISIONAL_RETIRE_AGE_SEC and
                        bool(recent))
                    proofs=[]
                    if eligible:
                        for shape in recent:
                            raw=raw_shapes.get(id(shape))
                            if raw is None or raw[0] is not shape:
                                proofs=[];break
                            try:proof=single_face_resolver(raw[1])
                            except Exception:proof=None
                            if (not isinstance(proof,dict) or
                                    proof.get('raw_margin_only') is not True or
                                    not proof.get('source_ids') or
                                    (proof.get('exact_face_intersection') is not True and
                                     proof.get('paired_evidence_mode') is None)):
                                proofs=[];break
                            proofs.append(proof)
                    identities={tuple(sorted(proof['source_ids']))
                        for proof in proofs}
                    if proofs and len(proofs)==len(recent) and len(identities)==1:
                        mapped_clear_retired+=1
                    else:retained.append(record)
                if mapped_clear_retired:
                    self.static.tracks=retained
                    shapes=[record['shape'] for record in retained]
                    self.static.tree=STRtree(shapes)
                    self.static.geometry=GeometryCollection(shapes)
                    self.static.debug=dict(
                        confirmed=sum(record.get('confirmed') is True
                            for record in retained),
                        provisional=sum(record.get('confirmed') is not True
                            for record in retained),
                        source_sequence=self.static.sequence)
            active_raw_shapes={id(shape):shape for record in self.static.tracks
                for shape in record.get('recent_shapes',())}
            self._static_raw_shapes={identity:row for identity,row in
                raw_shapes.items() if identity in active_raw_shapes and
                row[0] is active_raw_shapes[identity]}
            self._static_history_filter_debug[
                'mapped_physical_face_clear_retired']=mapped_clear_retired
            # ``NormalObservationMemory.update`` either unions every current
            # unowned solid into a matched track or appends that same solid as
            # a new track.  This is an exact same-transaction covers proof;
            # retain it by source key so the final collision index need not
            # rediscover the relationship with one STRtree query per solid.
            if not async_filter:
                static_covered_keys={row[1] for row in unowned_rows}
        timing['static_update']=(time.perf_counter()-mark)*1000.
        timing['static_memory']=(time.perf_counter()-static_started)*1000.;mark=time.perf_counter()
        static_timing=getattr(self.static,'timing_ms',None)
        if isinstance(static_timing,dict):
            timing['static_memory_detail']=dict(static_timing)
        session=value.get('tracker_session_id')
        freshness_source=(stamp if type(stamp) is int else source)
        retired_stale_vehicle_ids=[]
        if type(freshness_source) is int:
            for name,record in list(self.vehicles.items()):
                if not _fresh_derived_track(record,freshness_source):
                    retired_stale_vehicle_ids.append(name[1])
                    del self.vehicles[name]
            tracks=[track for track in value.get('tracks',[])
                if _fresh_derived_track(track,freshness_source)]
        else:
            tracks=[]
        # A planner-side classifier may prove that transient UNKNOWN IDs are
        # parts of one pinned C3 physical structure.  Current polygons remain
        # above as unowned static collision input.  For ID churn, replace only
        # a matching synthetic passenger projection with its own last exact
        # raw footprints; never delete the collision record itself.
        retired_infrastructure=[]
        for name,record in self.vehicles.items():
            if name[0]!=session:continue
            raw_shape=_mapped_unknown_raw_shape(
                record,infrastructure_runs,static_islands,padding,
                mapped_current)
            if raw_shape is None:
                raw_shape=_mapped_unconditioned_moving_raw_shape(
                    record,static_islands,padding,mapped_current)
            if raw_shape is None:continue
            record['shape']=raw_shape
            record['mapped_physical_infrastructure_raw_only']=True
            # This branch succeeded against a fresh current-source pinned
            # line/island proof.  Only such an independent proof may advance
            # the immutable continuity anchor.
            record['mapped_physical_infrastructure_anchor_shape']=raw_shape
            record['mapped_physical_infrastructure_anchor_observed_ns']=\
                record.get('observed_ns')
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
        timing['identity_association']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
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
            previous=self.vehicles.get(name,{})
            mapped_missed_shape=None
            anchored_missed_shape=None
            retained_unclassified_shape=None
            fresh_mapped_proof=False
            fresh_mapped_unconditioned_proof=False
            continued_mapped_raw=False
            if track['missed']:
                anchored_missed_shape=_anchored_missed_unknown_raw_shape(
                    track,previous,padding,source)
                if anchored_missed_shape is None:
                    anchored_missed_shape=\
                        _anchored_missed_unconditioned_moving_raw_shape(
                            track,previous,padding,source)
                if anchored_missed_shape is not None:
                    mapped_missed_shape=anchored_missed_shape
                else:
                    mapped_missed_shape=_mapped_missed_unknown_raw_shape(
                        track,previous,infrastructure_runs,static_islands,
                        infrastructure_islands,proved_pinned_islands,padding,
                        mapped_current,source)
                    fresh_mapped_proof=mapped_missed_shape is not None
                if mapped_missed_shape is None:
                    retained_unclassified_shape=\
                        _retained_unclassified_missed_raw_shape(
                            track,previous,padding)
                shape=(mapped_missed_shape if mapped_missed_shape is not None
                    else retained_unclassified_shape
                    if retained_unclassified_shape is not None else
                    Polygon(projected_piece(track,0.,max(
                        0.,now-track['state_source_ns']/1e9),1.5)))
                if (mapped_missed_shape is not None and
                        track['id'] not in retired_infrastructure):
                    retired_infrastructure.append(track['id'])
            else:
                shape=unary_union([Polygon(inflate(p,padding))
                    for p in track['source_footprints_raw']])
                continued_mapped_raw=_continues_mapped_unknown_raw(
                    track,previous,shape,source,scene_keys)
                if continued_mapped_raw:
                    # Keep both the immutable proved support and the current
                    # exact raw collision return.  Neither is free space.
                    shape=unary_union((previous[
                        'mapped_physical_infrastructure_anchor_shape'],shape))
            for previous_name,record in list(self.vehicles.items()):
                if previous_name[0]!=session and record['shape'].intersects(shape) and record['shape'].centroid.distance(shape.centroid)<.75:
                    # A reset can rename a continuously observed vehicle.
                    # Positive overlapping source geometry replaces that
                    # vehicle hypothesis; unowned static history is untouched.
                    del self.vehicles[previous_name]
            last=(previous.get('last_observed_track')
                if track.get('missed') else dict(track))
            if not isinstance(last,dict):last=dict(track)
            first=previous.get('first_observed_track')
            if (not isinstance(first,dict) and
                    (not track.get('missed') or
                     mapped_missed_shape is not None)):
                first=dict(track)
            ever_velocity_valid=bool(
                    previous.get('ever_velocity_valid') is True or
                    track.get('velocity_valid') is True)
            ever_classified_actor=bool(
                    previous.get('ever_classified_actor') is True or
                    track.get('motion') in ('MOVING','STATIC'))
            ever_road_motion_conditioned=bool(
                    previous.get('ever_road_motion_conditioned') is True or
                    track.get('road_motion_conditioned') is True)
            raw_collision_only=bool(
                track.get('motion')=='UNKNOWN' and
                not ever_velocity_valid and not ever_classified_actor and
                (track.get('missed') is False or
                 mapped_missed_shape is not None or
                 retained_unclassified_shape is not None))
            updated=dict(shape=shape,observed_ns=track['observed_ns'],
                motion=track.get('motion','UNKNOWN'),last_observed_track=last,
                first_observed_track=first,
                ever_velocity_valid=ever_velocity_valid,
                ever_classified_actor=ever_classified_actor,
                ever_road_motion_conditioned=ever_road_motion_conditioned,
                unclassified_raw_collision_only=raw_collision_only)
            if not track.get('missed'):
                paired_moving_proof=None
                if (moving_raw_resolver is not None and
                        track.get('road_motion_conditioned') is not True):
                    try:
                        paired_moving_proof=moving_raw_resolver(
                            track,source,scene_keys)
                    except Exception:
                        paired_moving_proof=None
                mapped_shape=_mapped_unconditioned_moving_raw_shape(
                    updated,static_islands,padding,mapped_current,
                    paired_moving_proof)
                if mapped_shape is not None:
                    shape=mapped_shape;updated['shape']=shape
                    fresh_mapped_unconditioned_proof=True
                    if paired_moving_proof is not None:
                        updated['mapped_paired_moving_raw_proof']=\
                            paired_moving_proof
            if fresh_mapped_proof or fresh_mapped_unconditioned_proof:
                updated['mapped_physical_infrastructure_raw_only']=True
                updated['mapped_physical_infrastructure_anchor_shape']=shape
                updated['mapped_physical_infrastructure_anchor_observed_ns']=\
                    track.get('observed_ns')
            elif anchored_missed_shape is not None or continued_mapped_raw:
                updated['mapped_physical_infrastructure_raw_only']=True
                updated['mapped_physical_infrastructure_anchor_shape']=\
                    previous['mapped_physical_infrastructure_anchor_shape']
                updated['mapped_physical_infrastructure_anchor_observed_ns']=\
                    previous.get(
                        'mapped_physical_infrastructure_anchor_observed_ns')
            self.vehicles[name]=updated
        timing['vehicle_geometry']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        for name,record in list(self.vehicles.items()):
            shape=record['shape'];x0,y0,x1,y1=shape.bounds
            corners=((x0,y0),(x0,y1),(x1,y0),(x1,y1))
            if all(math.cos(pose[2])*(x-pose[0])+math.sin(pose[2])*(y-pose[1])<-rear-.5 for x,y in corners) and all(index.project(p)<ego-rear-.5 for p in corners):del self.vehicles[name]
        current_collision=list(observed)
        collision_rows=list(observed_rows)
        current_keys={piece_key for _,piece_key,_ in collision_rows}
        for piece in mapped_current:
            if key(piece) not in current_keys:
                piece_key=key(piece);current_collision.append(piece)
                shape=observed_shapes_by_key.get(piece_key)
                if shape is None:shape=Polygon(inflate(piece,padding))
                collision_rows.append((piece,piece_key,shape))
                current_keys.add(piece_key)
        static_shapes=[t['shape'] for t in self.static.tracks]
        vehicle_rows=list(self.vehicles.items())
        vehicle_shapes=[record['shape'] for _,record in vehicle_rows]
        current_shapes=[(shape,piece_key)
                        for _,piece_key,shape in collision_rows]
        current_shape_ids={id(shape) for shape,_ in current_shapes}
        pending_static_rows=list(self._pending_static_rows.values())
        pending_static_shapes=[row[1] for row in pending_static_rows]
        # A first-source unowned raw polygon is inserted into static memory
        # as the exact same immutable prepared Polygon.  The collision index
        # then drops its redundant CURRENT_RAW copy because that static shape
        # covers it.  Preserve the raw footprint only for this identity-exact
        # case so the existing lazy pinned-C3 proof is not lost merely by
        # deduplication.  Merged or occluded history has a different geometry
        # identity and remains ordinary fail-closed STATIC_HISTORY.
        current_piece_by_shape_identity={id(shape):tuple(
            tuple(float(value) for value in point[:2]) for point in piece)
            for piece,_,shape in collision_rows}
        # A retained GEOS geometry is immutable.  Its exact normalized
        # collision parts therefore remain byte-for-byte valid until a
        # matching observation replaces that shape with a new union object.
        # Dense K-City frames otherwise repeat GeometryCollection/MultiPolygon
        # normalization for hundreds of unchanged history rows every source.
        # Keep the geometry object beside the id to make Python id reuse
        # impossible, and discard entries as soon as the owner shape retires.
        collision_cache=getattr(self,'_collision_parts',{})
        def remembered_collision_parts(shape):
            record=collision_cache.get(id(shape))
            if record is not None and record[0] is shape:return record[1]
            parts=tuple(collision_parts(shape))
            collision_cache[id(shape)]=(shape,parts)
            return parts
        static_parts=[]
        static_metadata=[]
        static_current_raw_pieces={}
        static_history_raw_pieces={}
        static_raw_shapes=getattr(self,'_static_raw_shapes',{})
        for track_index,record in enumerate(self.static.tracks):
            current_raw_piece=current_piece_by_shape_identity.get(
                id(record['shape']))
            recent=tuple(record.get('recent_shapes',()))
            recent_raw=[]
            for recent_shape in recent:
                raw=static_raw_shapes.get(id(recent_shape))
                if raw is None or raw[0] is not recent_shape:
                    recent_raw=[];break
                recent_raw.append(raw[1])
            for part in remembered_collision_parts(record['shape']):
                static_parts.append(part)
                static_metadata.append(dict(solid_source='STATIC_HISTORY',
                    static_track_index=track_index,
                    confirmed=record.get('confirmed') is True,
                    count=record.get('count'),
                    clear_frames=record.get('clear_frames')))
                if current_raw_piece is not None:
                    static_current_raw_pieces[id(part)]=current_raw_piece
                elif recent_raw and len(recent_raw)==len(recent):
                    static_history_raw_pieces[id(part)]=dict(
                        static_history_recent_raw_pieces=tuple(recent_raw))
        pending_static_parts=[]
        pending_static_metadata=[]
        for pending_source,shape,_ in pending_static_rows:
            # The newest current source already owns this exact immutable
            # geometry below.  Keep it in the pending set for future frames,
            # but do not duplicate it in this frame's STRtree.
            if id(shape) in current_shape_ids:continue
            for part in remembered_collision_parts(shape):
                pending_static_parts.append(part)
                pending_static_metadata.append(dict(
                    solid_source='PENDING_STATIC_RAW',
                    source_ns=pending_source,
                    classification_pending=True,
                    fail_closed_full_margin=True))
        vehicle_parts=[]
        vehicle_metadata=[]
        for name,record in vehicle_rows:
            last=record.get('last_observed_track')
            raw=_exact_track_raw_shape(last,0.) if isinstance(last,dict) else None
            for part in remembered_collision_parts(record['shape']):
                vehicle_parts.append(part)
                vehicle_metadata.append(dict(
                    solid_source=('MAPPED_VEHICLE_RAW' if record.get(
                        'mapped_physical_infrastructure_raw_only') is True
                        else 'VEHICLE_TRACK'),
                    tracker_session_id=name[0],track_id=name[1],
                    motion=record.get('motion'),
                    observed_ns=record.get('observed_ns'),
                    ever_velocity_valid=record.get('ever_velocity_valid'),
                    ever_classified_actor=record.get(
                        'ever_classified_actor'),
                    missed=(last.get('missed') if isinstance(last,dict)
                        else None),
                    last_age_s=(last.get('age_s') if isinstance(last,dict)
                        else None),
                    last_state_source_ns=(last.get('state_source_ns')
                        if isinstance(last,dict) else None),
                    last_usable=(last.get('usable') if isinstance(last,dict)
                        else None),
                    last_velocity_valid=(last.get('velocity_valid')
                        if isinstance(last,dict) else None),
                    last_road_motion_conditioned=(last.get(
                        'road_motion_conditioned')
                        if isinstance(last,dict) else None),
                    raw_count=(len(last.get('source_footprints_raw') or ())
                        if isinstance(last,dict) else 0),
                    raw_bounds=(tuple(float(value) for value in raw.bounds)
                        if raw is not None else None),
                    proved_pinned_island_count=len(proved_pinned_islands)))
        remembered_parts=static_parts+vehicle_parts+pending_static_parts
        remembered_metadata=(static_metadata+vehicle_metadata+
            pending_static_metadata)
        current_parts=[(part,piece_key) for shape,piece_key in current_shapes
                       for part in collision_parts(shape)]
        # Current raw geometry remains in ``geometry`` byte-for-byte.  For the
        # safety query index only, a current part wholly covered by one
        # remembered static/vehicle solid is an exact union duplicate: it can
        # neither lower distance nor add an intersection.  Removing only that
        # duplicate keeps every final predicate exact while shrinking the
        # high-density STRtree queried hundreds of times per callback.
        indexed_current=[]
        indexed_current_metadata=[]
        current_piece_by_key={piece_key:tuple(tuple(float(value)
            for value in point[:2]) for point in piece)
            for piece,piece_key,_ in collision_rows}
        indexed_current_raw_pieces={}
        for part,piece_key in current_parts:
            # Only the same-source static update can prove an exact duplicate
            # without more GEOS work.  Previous-history and vehicle ``covers``
            # scans were merely an index-size optimization: a miss kept the
            # current raw solid, while a hit removed only an exact union
            # duplicate.  Dense scenes spent up to 160 ms rediscovering that
            # relation and blocked fresh Planning output.  Keep every other
            # current raw part instead; this enlarges neither free space nor
            # any safety threshold, and the dense path join is already
            # bounded against the resulting collision set.
            covered=piece_key in static_covered_keys
            if not covered:
                indexed_current.append(part)
                indexed_current_metadata.append(dict(
                    solid_source=('MAPPED_CURRENT_RAW'
                        if piece_key in mapped_keys else 'CURRENT_RAW'),
                    paired_physical_face_proof=(
                        piece_key in paired_physical_face_keys)))
                indexed_current_raw_pieces[id(part)]=current_piece_by_key[
                    piece_key]
        # Preserve the original exact parts in the query index.  Live opt40
        # measurement showed that rebuilding their exact unary union every
        # frame costs more than it saves even after 350 solids.  STRtree over
        # these parts represents the identical collision set without that
        # repeated construction.
        static_index_union=False
        indexed_static=static_parts
        indexed_static_metadata=static_metadata
        indexed_shapes=(indexed_static+vehicle_parts+pending_static_parts+
            indexed_current)
        indexed_metadata=(indexed_static_metadata+vehicle_metadata+
            pending_static_metadata+indexed_current_metadata)
        all_shapes=remembered_parts+[part for part,_ in current_parts]
        self.tree=STRtree(indexed_shapes);self.geometry=GeometryCollection(all_shapes)
        self._indexed_collision_shapes=tuple(indexed_shapes)
        retained_shapes=static_shapes+vehicle_shapes+pending_static_shapes
        self._collision_parts={id(shape):collision_cache[id(shape)]
            for shape in retained_shapes if id(shape) in collision_cache and
            collision_cache[id(shape)][0] is shape}
        # Diagnostics only: preserve the exact STRtree order/geometry while
        # allowing a fail-closed stop to name the solid class that triggered
        # it.  No metadata participates in any collision predicate.
        metadata_values={
            id(shape):metadata for shape,metadata in
            zip(indexed_shapes,indexed_metadata)}
        resolver=getattr(provider_owner,
            '_single_physical_face_margin_proof',None)
        indexed_current_raw_pieces.update(static_current_raw_pieces)
        indexed_current_raw_pieces.update(static_history_raw_pieces)
        self.collision_metadata_by_identity=LazyCollisionMetadata(
            metadata_values,indexed_current_raw_pieces,resolver)
        timing['retirement_and_index']=(time.perf_counter()-mark)*1000.
        timing['static_index_union']=static_index_union
        timing['static_index_input_solids']=len(static_parts)
        timing['static_index_solids']=len(indexed_static)
        timing['pending_static_raw_solids']=len(pending_static_parts)
        timing['collision_solids_all']=len(all_shapes)
        timing['collision_solids_indexed']=len(indexed_shapes)
        timing['total']=(time.perf_counter()-started)*1000.
        self.timing_ms=timing
        self.debug=dict(static=self.static.debug,tracked_vehicle_solids=len(self.vehicles),current_raw_solids=len(observed),source_owned_partition=True,missing_vehicle_is_not_free_space=True,
            static_history_filter=dict(self._static_history_filter_debug),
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
            mapped_static_history_pruned=pruned_static_history,
            stale_vehicle_tracks_retired=sorted(
                retired_stale_vehicle_ids),
            derived_vehicle_freshness_limit_s=
                DERIVED_TRACK_FRESHNESS_NS/1e9,
            proved_pinned_island_count=len(proved_pinned_islands),
            mapped_static_history_union_deduplicated=bool(
                mapped_current and infrastructure.get(
                    'mapped_static_history_union_deduplicated') is True),
            coalesced_missed_alias_owners=sorted((dict(alias_id=name[1],
                owner_id=record.get('owner_id'),kind=record.get('kind'))
                for name,record in self._coalesced_missed_aliases.items()
                if type(record.get('owner_id'))is int),
                key=lambda row:(row['alias_id'],row['owner_id'])),
            retained_vehicle_evidence=[dict(tracker_session_id=name[0],track_id=name[1],observed_ns=record['observed_ns'],motion=record['motion'],bounds=record['shape'].bounds) for name,record in self.vehicles.items()])
        self._collision_source_reuse=(value,source,stamp,float(padding),
            observation_key)
        return self.geometry

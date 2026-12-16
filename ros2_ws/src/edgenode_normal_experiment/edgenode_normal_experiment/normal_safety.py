"""Phase A: keep the normal path and brake for hazards; no lateral search.

The v61 source modules are imported unchanged for body, source-time and map
contracts. Observed occupancy is an exact union in spatial tiles, without
convex filling or costly triangulation. Missing observations never clear it.
"""
import math,time
from functools import lru_cache
from itertools import islice
from shapely.geometry import Polygon,LineString,MultiLineString,box
from shapely.ops import unary_union
from shapely.prepared import prep
from edgenode_planning.static_obstacle_planner import StaticObstaclePlanner
from edgenode_planning.avoidance_geometry import obstacle_polygons,inflate,swept_body
from edgenode_planning.lane_geometry import PolylineIndex,sample
from edgenode_planning.lattice_path import poses
from edgenode_planning.normal_occlusion import \
    PHASE_A_NORMAL_VISIBILITY_AUTHORITY
from .provenance import implementation_sha256
from .observation_memory import NormalObservationMemory


_VISIBILITY_BATCH_SIZE=16


def _shape_bounds(shape):
    """Reuse exact GEOS bounds only for D's immutable keyed geometries."""
    cached=getattr(shape,'_normal_safety_bounds',None)
    if cached is not None:return cached
    bounds=shape.bounds
    if hasattr(shape,'_d_key'):
        object.__setattr__(shape,'_normal_safety_bounds',bounds)
    return bounds


@lru_cache(maxsize=16384)
def _query_box(bounds):
    """Return the same immutable query rectangle for identical exact bounds."""
    return box(*bounds)


@lru_cache(maxsize=65536)
def _swept_polygon(body,first,second):
    """Reuse immutable exact sweeps for unchanged route segments.

    The local route window advances over the same surveyed segment tuples on
    successive frames.  Rebuilding every GEOS polygon consumes the whole 10 Hz
    callback budget even though ``swept_body`` is a pure function of the fixed
    vehicle body and its two exact endpoint poses.  Cached polygons are only
    queried, never mutated, so this preserves the original collision geometry.
    """
    return Polygon(swept_body(body,first,second))


def _first_visibility_occlusion(tree,source,samples,
                                batch_size=_VISIBILITY_BATCH_SIZE,
                                collision_metadata=None):
    """Return the first ray-fan occlusion in bounded exact batches.

    The combined fan is only an exact superset filter. Every retained blocker
    is checked again in distance order. Unproved obstacles use the unchanged
    generic fan; a pinned physical face uses the supplied tracking-only fan.
    """
    pending=iter(samples)
    while True:
        batch=tuple(islice(pending,batch_size))
        if not batch:return None
        fans=[];lines=[]
        for row in batch:
            distance,shape=row[:2]
            mapped_shape=row[2] if len(row)>2 else shape
            segments=tuple((source,target) for target in shape)
            mapped_segments=tuple((source,target) for target in mapped_shape)
            rays=MultiLineString(segments)
            mapped_rays=MultiLineString(mapped_segments)
            fans.append((distance,rays,mapped_rays))
            lines.extend(segments);lines.extend(mapped_segments)
        combined=MultiLineString(tuple(lines));candidates=tree.query(combined)
        if not len(candidates):continue
        prepared_combined=prep(combined)
        blockers=tuple(solid for solid in candidates
                       if prepared_combined.intersects(solid))
        if not blockers:continue
        for distance,rays,mapped_rays in fans:
            prepared_rays=prep(rays)
            prepared_mapped=None
            for solid in blockers:
                metadata=(collision_metadata.get(id(solid),{})
                    if collision_metadata is not None else {})
                mapped=bool(isinstance(metadata,dict) and
                    metadata.get('solid_source') in (
                        'MAPPED_CURRENT_RAW','MAPPED_STATIC_HISTORY') and
                    metadata.get('paired_physical_face_proof') is True)
                if mapped:
                    if prepared_mapped is None:
                        prepared_mapped=prep(mapped_rays)
                    intersects=prepared_mapped.intersects(solid)
                else:intersects=prepared_rays.intersects(solid)
                if intersects:return max(0.,distance-2.)


class ExactObservedTiles:
    """Retain every padded observation; no temporal or unobserved free-space erase."""
    def __init__(self,size=4.):self.size=size;self.cells={};self.geometry=None
    def update(self,observed,index,ego,rear,padding):
        size=self.size;changed=False
        threshold=ego-rear-.5
        for key in list(self.cells):
            i,j=key;corners=((i*size,j*size),((i+1)*size,j*size),((i+1)*size,(j+1)*size),(i*size,(j+1)*size))
            if all(index.project(p)<threshold for p in corners):del self.cells[key];changed=True
        for polygon in observed:
            shape=Polygon(inflate(polygon,padding));x0,y0,x1,y1=shape.bounds
            for i in range(math.floor(x0/size),math.floor(x1/size)+1):
                for j in range(math.floor(y0/size),math.floor(y1/size)+1):
                    part=shape.intersection(box(i*size,j*size,(i+1)*size,(j+1)*size))
                    if part.is_empty or part.area<=0.:continue
                    old=self.cells.get((i,j))
                    if old is not None and old.covers(part):continue
                    self.cells[i,j]=part if old is None else old.union(part);changed=True
        if changed or self.geometry is None:self.geometry=unary_union(list(self.cells.values()))
        return self.geometry


class NormalSafetyPlanner(StaticObstaclePlanner):
    """Interface adapter for v61's route/FSM/Control; never calls its plan/search."""
    complete_offset_search=False
    def __init__(self,network,*,config,weights,body,route_provider):
        self.route_provider=route_provider
        super().__init__(network,config=config,weights=weights);self.body=body
        self.external_path_selected=False
    def reset(self):
        selected=getattr(self,'external_path_selected',False)
        super().reset();self.occupancy=NormalObservationMemory();self.previous_pose=None;self.normal_cap=None;self.normal_debug={}
        self.external_path_selected=selected
    def set_external_path_selected(self,selected):
        selected=bool(selected)
        if selected and not self.external_path_selected:
            # B owns a separately validated path; clear only A's original-path
            # memory at the ownership edge.
            self.reset()
            self.external_path_selected=True
        elif not selected:
            self.external_path_selected=False
    def _result(self,path=(),*,speed_cap=None):
        result=super()._result(path,speed_cap=None)
        result.update(active=self.state=='BLOCKED',speed_cap_kmh=0. if self.state=='BLOCKED' else self.normal_cap,
            selected_strategy='NORMAL_SAFETY_ONLY',static_avoidance_method='NONE_PHASE_A',
            phase_a_implementation_sha256=implementation_sha256(),phase_a_normal_safety=self.normal_debug,
            phase_a_normal_visibility_authority=PHASE_A_NORMAL_VISIBILITY_AUTHORITY)
        return result
    def needs_validation_stop(self,reference,groups):
        # This NORMAL adapter checks the admitted frame synchronously before
        # any path/speed publish. There is no asynchronous lateral revision.
        return False
    def _search_entry(self,*args,**kwargs):raise RuntimeError('PHASE_A_LATERAL_SEARCH_FORBIDDEN')
    def _generate_return(self,*args,**kwargs):raise RuntimeError('PHASE_A_LATERAL_RETURN_FORBIDDEN')
    def _map_reason(self,first,second):
        polygon=swept_body(self.body,first,second);boundaries=self.network.boundaries
        road=getattr(self.network,'road_corridor',None)
        if road is None or not road.covers(polygon):
            self._boundary_check_mode='normal_safety'
            return 'NORMAL_ROAD_CONTAINMENT_UNPROVEN'
        reason=boundaries.swept_reason(polygon)
        self._boundary_contact_reason=reason
        # Preserve the completed base contract: an ordinary B2 marking is a
        # diagnostic while NORMAL owns the unchanged route.  The same marking
        # remains a hard gate in every active avoidance body/candidate check.
        if reason.startswith('LANE_BOUNDARY_COLLISION:'):return ''
        # C3 physical contacts, invalid physical sweeps and any future unknown
        # boundary reason stay fail-closed.
        if reason:self._boundary_check_mode='normal_safety'
        return reason
    @staticmethod
    def _revalidatable_static_history(context):
        metadata=(context.get('solid_metadata',{})
            if isinstance(context,dict) else {})
        clear_frames=metadata.get('clear_frames')
        provisional=(metadata.get('confirmed') is False and
            metadata.get('count')==1 and clear_frames==0)
        cleared=(isinstance(clear_frames,int) and clear_frames>=1)
        return bool(metadata.get('solid_source')=='STATIC_HISTORY' and
            (provisional or cleared))
    def _static_clear_hold(self,reference,context,original_reason):
        """Keep the unchanged collision threshold without latching BLOCKED.

        Current raw collision geometry remains unchanged in the unified tree.
        A one-source provisional static owner commands zero but stays
        revalidatable; the next source must either confirm it or start the
        original retirement proof. Static history already absent from a newer
        unobstructed source likewise remains a zero-speed constraint while its
        confidence-dependent clear-view proof runs. Neither case can become an
        irreversible false obstacle before that fresh-source decision.
        """
        self.normal_cap=0.;self.reason='NORMAL_STATIC_CLEAR_HOLD'
        metadata=(context.get('path_conflict',context).get(
            'solid_metadata',{}) if isinstance(context,dict) else {})
        provisional=(isinstance(metadata,dict) and
            metadata.get('confirmed') is False and
            metadata.get('count')==1 and metadata.get('clear_frames')==0)
        self._failure_context=dict(context,
            original_reason=original_reason,
            recovery_basis=(
                'FRESH_STATIC_CONFIRMATION_OR_RETIREMENT'
                if provisional else
                'FRESH_UNOCCLUDED_STATIC_HISTORY_RETIREMENT'),
            current_raw_safety_unchanged=True,
            zero_speed_required=True)
        self.normal_debug=dict(static_clear_hold=True,
            original_reason=original_reason,
            failure_context=dict(self._failure_context),
            speed_cap_kmh=0.)
        return self._result(reference)
    def plan(self,reference,groups,pose,**kwargs):
        began=time.perf_counter();mark=began;timing={};self.timing_ms=timing
        self._path_conflict_solid=None
        # Keep diagnostic timings frame-local even when input/map validation
        # returns before observation memory is updated.
        if hasattr(self.occupancy,'timing_ms'):self.occupancy.timing_ms={}
        speed=kwargs.get('speed_kmh',0.);now=kwargs.get('now_sec',time.monotonic())
        if self.state=='BLOCKED':
            timing['total']=(time.perf_counter()-began)*1000.
            return self._result()
        if (len(reference)<2 or not all(math.isfinite(v) for v in (*pose,speed,now)) or speed<0 or
            not kwargs.get('observation_valid',True) or self._last_now is not None and now<self._last_now):
            timing['total']=(time.perf_counter()-began)*1000.
            return self._block('NORMAL_INVALID_OR_STALE_INPUT')
        detected=obstacle_polygons(groups);self._last_now=now;self._last_pose=pose;self._detected_count=len(detected)
        self.normal_cap=None;self.reason='';self.normal_debug={};self._boundary_check_mode='diagnostic'
        if self.external_path_selected:
            # Keep A's route/readiness stream fresh without checking an
            # unselected original corridor.  B validates the selected path.
            self.previous_pose=pose
            self.normal_debug=dict(
                lateral_planning_enabled=False,
                external_path_selected=True,
                elapsed_ms=(time.perf_counter()-began)*1000)
            timing['total']=(time.perf_counter()-began)*1000.
            return self._result(reference)
        reason=self._map_reason(self.previous_pose or pose,pose);self.previous_pose=pose
        timing['input_and_map']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        if reason:
            timing['total']=(time.perf_counter()-began)*1000.
            return self._block(reason)
        index=PolylineIndex(reference);ego=max(0.,min(index.lengths[-1],index.project(pose[:2])))
        occupancy=self.occupancy.update(detected,index,ego,self.body.rear_overhang_m,self.config.observation_padding_m,pose=pose,stamp=kwargs.get('observation_stamp_ns',now),now=now)
        timing['occupancy']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        self.remembered=tuple(() for _ in self.occupancy.cells) # count only; geometry is never re-convexified
        self._min_clearance=math.inf
        if occupancy.is_empty:
            timing['total']=(time.perf_counter()-began)*1000.
            return self._result(reference)
        tree=self.occupancy.tree
        def collision_context(solid,**values):
            context=dict(values,solid_bounds=tuple(float(value)
                for value in solid.bounds))
            metadata=getattr(
                self.occupancy,'collision_metadata_by_identity',{}).get(
                    id(solid))
            if isinstance(metadata,dict):
                context['solid_metadata']=dict(metadata)
            return context
        def collision_margin(solid,requested):
            metadata=getattr(
                self.occupancy,'collision_metadata_by_identity',{}).get(
                    id(solid),{})
            if (isinstance(metadata,dict) and
                    metadata.get('solid_source') in (
                        'MAPPED_CURRENT_RAW','MAPPED_STATIC_HISTORY') and
                    metadata.get('paired_physical_face_proof') is True):
                # The exact current raw solid remains in the query, and the
                # immutable C3 whole-body gate remains fail-closed.  Avoid
                # counting the generic obstacle margin a second time for the
                # same two proved physical faces; keep the configured tracking
                # margin, so a real body contact or tracking-risk contact still
                # stops normally.
                return min(requested,self.config.tracking_limit_m)
            return requested
        def near_either(first,first_margin,second=None,second_margin=0.,
                        labels=('BODY_DISTANCE','REFERENCE_DISTANCE'),
                        phase='MEASURED_BODY'):
            pairs=((first,first_margin,labels[0]),) if second is None else (
                (first,first_margin,labels[0]),
                (second,second_margin,labels[1]))
            expanded=[]
            for shape,margin,_ in pairs:
                x0,y0,x1,y1=_shape_bounds(shape);amount=margin+1e-9
                expanded.append((x0-amount,y0-amount,x1+amount,y1+amount))
            query_bounds=(min(row[0] for row in expanded),
                min(row[1] for row in expanded),
                max(row[2] for row in expanded),
                max(row[3] for row in expanded))
            for solid in tree.query(_query_box(query_bounds)):
                for shape,margin,label in pairs:
                    margin=collision_margin(solid,margin)
                    distance=shape.distance(solid)
                    if distance<=margin:
                        if phase=='PATH_SWEEP':
                            self._path_conflict_solid=solid
                        self._collision_context=collision_context(solid,
                            phase=phase,
                            gate=label,distance_m=float(distance),
                            required_m=float(margin))
                        return True
            return False
        actual=Polygon(self.body.polygon(*pose));nearest=tree.nearest(actual)
        self._min_clearance=actual.distance(nearest)
        axle_probe=LineString((pose[:2],(pose[0]+1e-10,pose[1])))
        measured_margin=collision_margin(
            nearest,self.config.obstacle_margin_m)
        measured_collision=self._min_clearance<=measured_margin
        if measured_collision:
            self._collision_context=collision_context(nearest,
                phase='MEASURED_BODY',
                gate='BODY_NEAREST_DISTANCE',
                distance_m=float(self._min_clearance),
                required_m=float(measured_margin))
        else:
            measured_collision=near_either(actual,
                self.config.obstacle_margin_m,axle_probe,
                self.config.reference_clearance_m)
        if measured_collision:
            timing['measured_body']=(time.perf_counter()-mark)*1000.
            timing['total']=(time.perf_counter()-began)*1000.
            self._failure_context=dict(self._collision_context,
                body_clearance_m=self._min_clearance)
            if self._revalidatable_static_history(self._failure_context):
                return self._static_clear_hold(reference,
                    self._failure_context,
                    'NORMAL_BODY_OR_REFERENCE_COLLISION')
            return self._block('NORMAL_BODY_OR_REFERENCE_COLLISION')
        timing['measured_body']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        path_poses=poses(reference);lengths=index.lengths;conflict=None
        path_conflict_context={}
        path_sweeps=[]
        for i,(a,b) in enumerate(zip(path_poses,path_poses[1:])):
            if lengths[i+1]<ego:continue
            path_sweeps.append((i,_swept_polygon(self.body,a,b),
                LineString((a[:2],b[:2]))))
        exact_conflict=getattr(
            self.occupancy,'exact_first_path_conflict',None)
        exact_result=None
        if callable(exact_conflict):
            try:
                exact_result=exact_conflict(path_sweeps,
                    self.config.obstacle_margin_m,
                    self.config.reference_clearance_m,
                    self.config.tracking_limit_m)
            except Exception:
                # An acceleration is never allowed to become a free-space
                # assumption.  Fall back to the original ordered predicate.
                exact_result=None
        proved_clear=bool(isinstance(exact_result,dict) and
            exact_result.get('verified') is True and
            exact_result.get('clear') is True)
        if (isinstance(exact_result,dict) and
                exact_result.get('verified') is True and
                exact_result.get('clear') is False):
            i=exact_result['segment_index'];solid=exact_result['solid']
            self._path_conflict_solid=solid
            self._collision_context=collision_context(solid,
                phase='PATH_SWEEP',gate=exact_result['gate'],
                distance_m=exact_result['distance_m'],
                required_m=exact_result['required_m'])
            conflict=max(0.,lengths[i]-ego)
            path_conflict_context=dict(self._collision_context,
                segment_index=i,
                segment_start_m=float(lengths[i]),
                segment_end_m=float(lengths[i+1]))
        elif exact_result is None:
            exact_clear=getattr(
                self.occupancy,'exact_path_sweeps_clear',None)
            if callable(exact_clear):
                try:
                    proved_clear=bool(exact_clear(path_sweeps,
                        self.config.obstacle_margin_m,
                        self.config.reference_clearance_m,
                        self.config.tracking_limit_m))
                except Exception:
                    proved_clear=False
        # The first intersecting WHOLE swept body defines rear-axle travel to
        # the unchanged body/axle floors. Do not subtract its front overhang twice.
        if not proved_clear and conflict is None:
            for i,solid,axle in path_sweeps:
                if near_either(solid,self.config.obstacle_margin_m,
                        axle,self.config.reference_clearance_m,
                        phase='PATH_SWEEP'):
                    conflict=max(0.,lengths[i]-ego)
                    path_conflict_context=dict(self._collision_context,
                        segment_index=i,
                        segment_start_m=float(lengths[i]),
                        segment_end_m=float(lengths[i+1]))
                    break
        timing['path_conflict']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        self._path_obstacle_count=int(conflict is not None)
        required=speed/3.6*self.config.reaction_time_s+(speed/3.6)**2/(2*self.config.deceleration_mps2)
        self._distance_context=dict(scope='NORMAL_ONLY_NO_LATERAL_MANEUVER',available_distance_m=conflict,required_stopping_m=required,speed_kmh=speed,body_clearance_m=self._min_clearance,path_conflict=path_conflict_context)
        path_conflict_cap=None
        if conflict is not None:
            if conflict<=required:
                timing['total']=(time.perf_counter()-began)*1000.
                self._failure_context=dict(self._distance_context)
                if self._revalidatable_static_history(
                        path_conflict_context):
                    return self._static_clear_hold(reference,
                        self._failure_context,'NORMAL_BRAKING_DISTANCE')
                return self._block('NORMAL_BRAKING_DISTANCE')
            available=max(0.,conflict-2.);a=self.config.deceleration_mps2;reaction=1.1
            path_conflict_cap=3.6*(math.sqrt((a*reaction)**2+2*a*available)-a*reaction)
            self.normal_cap=path_conflict_cap
        # Same strict 2D full-body occlusion model, now against the exact SAME
        # retained observations used by collision safety. No fresh-looking age.
        source=(pose[0]+1.19*math.cos(pose[2]),pose[1]+1.19*math.sin(pose[2]))
        start=self.body.wheelbase_m+self.body.front_overhang_m+2.
        def visibility_samples():
            for distance in (start+2*i for i in range(max(0,
                    math.floor((lengths[-1]-ego-start)/2)+1))):
                point,tangent=sample(reference,ego+distance,lengths)
                body=self.body.polygon(point[0],point[1],
                    math.atan2(tangent[1],tangent[0]))
                shape=inflate(body,
                    self.config.tracking_limit_m+
                    self.config.obstacle_margin_m)
                # A raw surface proved to be a pinned physical C3 face keeps
                # the exact raw padding and remains an occluder of the actual
                # swept body.  Do not add the generic movable-obstacle margin
                # a second time to its ray fan; the unchanged C3 whole-body
                # gate still owns physical road containment.
                mapped_shape=inflate(body,self.config.tracking_limit_m)
                yield distance,shape,mapped_shape
        visibility=_first_visibility_occlusion(
            tree,source,visibility_samples(),collision_metadata=getattr(
                self.occupancy,'collision_metadata_by_identity',None))
        visibility_cap=None
        if visibility is not None:
            a=self.config.deceleration_mps2;reaction=1.7 # original 1.1 + unchanged worst-case .6 source age
            visibility_cap=3.6*(math.sqrt((a*reaction)**2+2*a*max(0.,visibility-1.))-a*reaction)
            # Visibility remains diagnostic on a clear path.  In particular,
            # mapped road faces beside the route can occlude a ray fan without
            # representing an object in the vehicle's swept path; that must not
            # make obstacle-free NORMAL driving enter an obstacle speed mode.
            # Once the exact swept-body test has found a real conflict, retain
            # the visibility cap as an additional stopping constraint.
            if conflict is not None:
                self.normal_cap=visibility_cap if self.normal_cap is None else min(self.normal_cap,visibility_cap)
        timing['visibility']=(time.perf_counter()-mark)*1000.
        timing['total']=(time.perf_counter()-began)*1000.
        self.normal_debug=dict(lateral_planning_enabled=False,occupancy='CURRENT_PLUS_CONFIRMED_STATIC',observation_memory=self.occupancy.debug,memory_cells=len(self.occupancy.cells),first_conflict_distance_m=conflict,path_conflict_speed_cap_kmh=path_conflict_cap,visible_distance_m=visibility,visibility_speed_cap_kmh=visibility_cap,speed_cap_kmh=self.normal_cap,elapsed_ms=(time.perf_counter()-began)*1000)
        return self._result(reference)

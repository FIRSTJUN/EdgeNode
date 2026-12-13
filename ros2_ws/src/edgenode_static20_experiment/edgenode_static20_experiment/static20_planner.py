"""B adapter: A normal safety, original static gates, waypoint-proven native join."""
import json,math,time
from copy import copy
from dataclasses import replace
from pathlib import Path
from shapely.geometry import Polygon,LineString
from shapely.strtree import STRtree
from edgenode_planning.lane_candidate_planner import LaneCandidatePlanner
from edgenode_planning.static_obstacle_planner import StaticObstaclePlanner
from edgenode_planning.lane_geometry import LanePair,PolylineIndex,arc,cross,sample
from edgenode_planning.lattice_path import (LatticeCandidate,center_suffix,
    control_local_path,curvatures,heading_error,poses)
from edgenode_planning.avoidance_geometry import obstacle_polygons,swept_body,inflate
from edgenode_planning.maneuver_selection import Strategy
from edgenode_planning.search_budget import SearchBudgetExceeded
from edgenode_normal_experiment.normal_safety import NormalSafetyPlanner
from .natural_join import waypoint_join_proof
from .provenance import implementation_sha256

class Static20Planner(LaneCandidatePlanner):
    def __init__(self,network,*,config,weights,body,route_provider):
        self.normal_guard=None;self.requested_avoidance_kmh=config.avoid_speed_kmh
        self.requested_command_delay_s=config.command_delay_s
        self._fixed_scenarios=();self._fixed_scenario_active=None
        self._fixed_scenario_completed=set()
        self._fixed_normal_speed_kmh=0.
        self._fixed_command_delay_s=config.command_delay_s
        self._fixed_approach_deceleration_mps2=config.deceleration_mps2
        self._fixed_approach_reaction_time_s=config.reaction_time_s
        super().__init__(network,config=config,weights=weights);self.body=body
        self.normal_guard=NormalSafetyPlanner(network,config=config,weights=weights,body=body,route_provider=route_provider)
    def __getstate__(self):
        state=super().__getstate__();state['normal_guard']=None
        # Fixed-demo paths and prepared GEOS corridors belong only to the
        # serialized owner callback. D proposal workers never execute them,
        # and PreparedGeometry is intentionally not pickleable.
        state['_fixed_scenarios']=()
        state['_static_rollout_map_corridor']=None
        return state # Search workers need static proofs, never the node-bound guard.
    def reset(self):
        if hasattr(self,'config') and hasattr(self,'requested_avoidance_kmh'):
            self.config=replace(self.config,
                avoid_speed_kmh=self.requested_avoidance_kmh,
                command_delay_s=self.requested_command_delay_s)
        super().reset()
        self._static_rollout_map_corridor=None
        if hasattr(self,'_fixed_scenarios'):
            self._fixed_scenario_active=None
            self._fixed_scenario_completed=set()
        if getattr(self,'normal_guard',None) is not None:self.normal_guard.reset()
    def load_fixed_scenarios(self,manifest_file):
        """Load the recorded out-and-back paths for the explicit demo only."""
        path=Path(manifest_file).resolve();manifest=json.loads(path.read_text())
        self._fixed_normal_speed_kmh=float(
            manifest['speed_policy_kmh']['normal'])
        approach_policy=manifest['approach_longitudinal_policy']
        self._fixed_approach_deceleration_mps2=float(
            approach_policy['deceleration_mps2'])
        self._fixed_approach_reaction_time_s=float(
            approach_policy['reaction_time_s'])
        self._fixed_command_delay_s=float(
            manifest['static_full_v61']['execution_profile'][
                'command_delay_s'])
        selected=set(manifest['final_combined_demo']['static_actor_names'])
        actors={row['name']:row for row in manifest['static_full_v61']['actors']}
        rows=[]
        for maneuver in manifest['static_full_v61']['maneuvers']:
            name=maneuver['actor_name']
            if name not in selected:continue
            source=json.loads((path.parent/maneuver['selected_path_file']).read_text())
            points=tuple(tuple(float(value) for value in point)
                for point in source['points'])
            if (len(points)<2 or any(len(point)!=3 or
                    not all(math.isfinite(value) for value in point)
                    for point in points)):
                raise ValueError('invalid fixed static scenario path: '+name)
            phases=maneuver['phase_positions']
            recorded_speed=float(
                phases['avoidance_entry']['target_speed_kmh'])
            maximum_curvature=max(map(abs,curvatures(points)))
            curvature_speed=(math.sqrt(
                .8*self.config.max_lateral_acceleration_mps2/
                maximum_curvature)*3.6 if maximum_curvature>0. else
                self.config.avoid_speed_kmh)
            path_speed=min(self.config.avoid_speed_kmh,recorded_speed,
                curvature_speed)
            previous=(self.selected,self._road_area,
                self._planning_tracking_reserve,
                getattr(self,'_complete_return_proof_active',False),
                self._map_sweep_cache,
                getattr(self,'_static_rollout_map_corridor',None),
                self.config)
            try:
                self.config=replace(self.config,
                    command_delay_s=self._fixed_command_delay_s)
                self.selected=type('FixedScenarioProofSelection',(),{
                    'complete_return':True})()
                self._road_area=getattr(self.network,'road_corridor',None)
                self._planning_tracking_reserve=0.
                self._complete_return_proof_active=False
                self._map_sweep_cache=type(previous[4])()
                reason=self._path_safety(points,(),path_speed)
                if reason:
                    raise ValueError('fixed scenario map proof failed: '+
                        name+':'+reason)
                rollout_corridor=self._make_static_rollout_map_corridor(points)
                if rollout_corridor is None:
                    raise ValueError('fixed scenario corridor unavailable: '+name)
                map_sweep_cache=copy(self._map_sweep_cache)
            finally:
                (self.selected,self._road_area,
                 self._planning_tracking_reserve,
                 self._complete_return_proof_active,
                 self._map_sweep_cache,
                 self._static_rollout_map_corridor,
                 self.config)=previous
            rows.append(dict(name=name,actor=actors[name],points=points,
                selected_path_id=maneuver['selected_path_id'],
                phase_positions=phases,
                path_speed_kmh=path_speed,
                maximum_curvature_m_inv=maximum_curvature,
                map_sweep_cache=map_sweep_cache,
                rollout_corridor=rollout_corridor,
                deceleration_xy=(float(phases['deceleration_start']['x']),
                    float(phases['deceleration_start']['y'])),
                return_xy=(float(phases['return_start']['x']),
                    float(phases['return_start']['y'])),
                reacceleration_xy=(
                    float(phases['normal_reacceleration']['x']),
                    float(phases['normal_reacceleration']['y']))))
        if len(rows)!=len(selected):
            raise ValueError('fixed static scenario paths incomplete')
        self._fixed_scenarios=tuple(rows)
        self._fixed_scenario_active=None
        self._fixed_scenario_completed=set()
    @staticmethod
    def _fixed_projection_distance(index,point):
        station=max(0.,min(index.lengths[-1],index.project(point[:2])))
        row=sample(index.points,station,index.lengths)
        return station,math.dist(point[:2],row[0][:2])
    def _accept_motion_progress(self,progress):
        # The recorded fixed maneuver is driven only forwards.  While Ego is
        # laterally offset on a curved road, nearest-point projection onto the
        # original lane can move backwards even though the vehicle did not.
        # Keep that route station monotonic for the fixed maneuver only; all
        # live body, obstacle, road and active-path validation remains in the
        # inherited execution path.
        if (self._fixed_scenario_active is not None and
                self._motion_authorized and self._last_progress is not None):
            progress=max(progress,self._last_progress)
        return super()._accept_motion_progress(progress)
    def fixed_scenario_status(self,global_reference,pose,speed):
        """Return the configured fixed-demo approach/activation status."""
        if self._fixed_scenario_active is not None:
            return dict(active=True,name=self._fixed_scenario_active,ready=True)
        if not self._fixed_scenarios or len(global_reference or ())<2:
            return None
        index=PolylineIndex(global_reference)
        progress=max(0.,min(index.lengths[-1],index.project(pose[:2])))
        velocity=max(0.,speed,self._fixed_normal_speed_kmh)/3.6
        for scenario in self._fixed_scenarios:
            if scenario['name'] in self._fixed_scenario_completed:continue
            target=scenario['path_speed_kmh']/3.6
            braking=max(0.,velocity*velocity-target*target)/(
                2*self._fixed_approach_deceleration_mps2)
            approach=max(35.,velocity*self._fixed_approach_reaction_time_s+
                braking+10.)
            start=index.project(scenario['points'][0][:2])
            end=index.project(scenario['points'][-1][:2])
            if not start-approach<=progress<=end+2.:continue
            path_index=PolylineIndex(scenario['points'])
            station=max(0.,min(path_index.lengths[-1],
                path_index.project(pose[:2])))
            on_path=sample(scenario['points'],station,path_index.lengths)
            path_error=math.dist(pose[:2],on_path[0][:2])
            yaw_error=abs(heading_error(pose[2],
                math.atan2(on_path[1][1],on_path[1][0])))
            return dict(active=False,name=scenario['name'],scenario=scenario,
                ready=(speed<=scenario['path_speed_kmh']+.5 and
                    path_error<=self.config.tracking_limit_m and
                    yaw_error<=self.config.acquisition_heading_rad),
                path_error_m=path_error,yaw_error_rad=yaw_error,
                approach_distance_m=approach,
                target_speed_kmh=scenario['path_speed_kmh'])
        return None
    def fixed_scenario_relevant(self,global_reference,pose,speed):
        return self.fixed_scenario_status(global_reference,pose,speed) is not None
    def _activate_fixed_scenario(self,scenario,global_reference,pose,
            current_link_id,route_link_ids,route_link_index):
        global_index=PolylineIndex(global_reference);points=scenario['points']
        first=global_index.project(points[0][:2]);last=global_index.project(points[-1][:2])
        start=max(0.,first-5.);end=min(global_index.lengths[-1],last+5.)
        original=center_suffix(global_reference,start,end)
        original_index=PolylineIndex(original)
        offsets=[self._fixed_projection_distance(original_index,point)[1]
            for point in points]
        apex=max(range(len(points)),key=offsets.__getitem__)
        apex_station=self._fixed_projection_distance(original_index,points[apex])[0]
        row=sample(original,apex_station,original_index.lengths)
        lateral=cross(row[1],(points[apex][0]-row[0][0],
            points[apex][1]-row[0][1]))
        side='left' if lateral>=0. else 'right'
        pair=LanePair(original,points,
            [(current_link_id or scenario['actor']['link'],
              current_link_id or scenario['actor']['link'])],side,
            [original_index.lengths[-1]])
        pair.mode='road_offset'
        return_start=original_index.project(scenario['return_xy'])
        # Hand control back at the measured v61 NORMAL/reacceleration point,
        # after the ordinary lateral/heading acquisition confirmations.  The
        # recorded path keeps its suffix for a continuous handoff command;
        # it is not held until that finite suffix becomes shorter than the
        # mandatory PP rollout horizon.
        return_end=original_index.project(scenario['reacceleration_xy'])
        candidate=LatticeCandidate(side,points,apex_station,return_start,
            return_end,max(1.,return_start-apex_station),0.,
            {'source':'RECORDED_MORAI_V61_FIXED_SCENARIO'},'',points,points,
            points,0.,'road_offset',math.inf,True,True)
        self.selected=candidate;self.pair=pair;self.candidates=(candidate,)
        self.state='AVOID_ENTRY';self.reason='FIXED_SCENARIO_PATH_SELECTED'
        self._strategy=Strategy.OFFSET_STATIC
        self._global_path=tuple(tuple(point) for point in global_reference)
        self._route_links=tuple(route_link_ids);self._route_occurrence=route_link_index
        self._continuation=self._continuation_index=None
        self._original=pair.original;self._road_area=getattr(self.network,'road_corridor',None)
        self._map_sweep_cache=copy(scenario['map_sweep_cache'])
        self._static_rollout_map_corridor=scenario['rollout_corridor']
        self._return_path=();self._hold_path=();self._last_progress=None
        self._entry_context=dict(fixed_scenario=True,name=scenario['name'],
            selected_path_id=scenario['selected_path_id'],
            source='MORAI_LIVE_V61_FIXED_PLACEMENT',
            current_link_id=current_link_id)
        self.entry_commits+=1;self.generated_transition_count+=1
        self.config=replace(self.config,
            avoid_speed_kmh=scenario['path_speed_kmh'],
            command_delay_s=self._fixed_command_delay_s)
        self.candidate_lane_batches+=1
        self._fixed_scenario_active=scenario['name']
    def _fixed_scenario_approach(self,reference,global_reference,pose,speed,
            normal,current_link_id,route_link_ids,route_link_index):
        status=self.fixed_scenario_status(global_reference,pose,speed)
        if status is None:return None
        scenario=status.get('scenario')
        if status['ready'] and scenario is not None:
            self._activate_fixed_scenario(scenario,global_reference,pose,
                current_link_id,route_link_ids,route_link_index)
            return 'ACTIVATED'
        result=self._normal_guard_result(reference,pose,normal)
        cap=result.get('speed_cap_kmh')
        result.update(active=True,
            speed_cap_kmh=(status['target_speed_kmh'] if cap is None else
                min(cap,status['target_speed_kmh'])),
            fixed_static_scenario=dict(name=status['name'],phase='APPROACH',
                selected_path_id=scenario['selected_path_id'],
                path_error_m=status['path_error_m'],
                approach_distance_m=status['approach_distance_m'],
                target_speed_kmh=status['target_speed_kmh']))
        return result
    def _result(self,*args,**kwargs):
        result=super()._result(*args,**kwargs)
        if result['blocked']:result['speed_cap_kmh']=0.
        result.update(phase_b_implementation_sha256=implementation_sha256(),phase_b_mode='STATIC_WITH_PHASE_A_NORMAL_GUARD',requested_avoidance_kmh=self.requested_avoidance_kmh,effective_avoidance_kmh=self.config.avoid_speed_kmh,
            fixed_static_scenario=(None if self._fixed_scenario_active is None else
                dict(name=self._fixed_scenario_active,phase=self.state)))
        return result
    def _refresh_normal_bank(self,kwargs):
        current=kwargs.get('current_link_id');route=tuple(kwargs.get('route_link_ids',()));occurrence=kwargs.get('route_link_index')
        if occurrence is not None and 0<=occurrence<len(route) and route[occurrence]==current:native_route=route[occurrence:]
        elif route.count(current)==1:native_route=route[route.index(current):]
        else:native_route=(current,)
        if self._lane_bank is not None and current is not None:self._lane_snapshot=self._lane_bank.refresh(current,native_route)
    @staticmethod
    def _confirmed_static_rows(guard):
        """Return Phase A's already-padded confirmed history as polygons."""
        rows=[]
        def append(shape):
            if shape.is_empty:return
            if shape.geom_type=='Polygon':
                row=tuple((float(x),float(y))
                    for x,y,*_ in tuple(shape.exterior.coords)[:-1])
                if len(row)>=3:rows.append(row)
                return
            if hasattr(shape,'geoms'):
                for child in shape.geoms:append(child)
        history=getattr(guard.occupancy,'static',guard.occupancy)
        for record in getattr(history,'tracks',()):
            if isinstance(record,dict) and record.get('confirmed'):
                shape=record.get('shape')
                if hasattr(shape,'geom_type'):append(shape)
        return tuple(rows)
    def _preparation_conflict(self,reference,groups):
        # Start the original two-source-frame confirmation as soon as a
        # CURRENT return conflicts. Requiring the normal guard's stricter
        # surface-shape association first delays braking/search by metres as
        # a distant vehicle is revealed in changing LiDAR fragments.
        # Confirmed static memory also remains a valid preparation trigger.
        # A vanished provisional return alone cannot trigger preparation.
        shapes=[t['shape'] for t in self.normal_guard.occupancy.tracks if t['confirmed']]
        shapes.extend(Polygon(p) for p in self.remembered)
        # Use the SAME observation padding as the normal guard and core.
        # Raw thin LiDAR fragments can fall outside the risk corridor while
        # their admitted uncertainty footprint already intersects it.
        shapes.extend(Polygon(inflate(p,self.config.observation_padding_m))
            for p in obstacle_polygons(groups))
        if not shapes:return False
        tree=STRtree(shapes);path_poses=poses(reference)
        for a,b in zip(path_poses,path_poses[1:]):
            body=Polygon(swept_body(self.body,a,b));axis=LineString((a[:2],b[:2]))
            for solid in tree.query(body.buffer(self.config.obstacle_margin_m)):
                if body.distance(solid)<=self.config.obstacle_margin_m:return True
            for solid in tree.query(axis.buffer(self.config.reference_clearance_m)):
                if axis.distance(solid)<self.config.reference_clearance_m:return True
        return False
    def _normal_guard_result(self,reference,pose,normal):
        self._last_pose=pose
        self._detected_count=normal['detected_object_count']
        self._path_obstacle_count=normal['path_obstacle_count']
        result=self._result(reference)
        result.update(active=False,speed_cap_kmh=normal['speed_cap_kmh'],
            phase_a_normal_guard_implementation_sha256=
                normal['phase_a_implementation_sha256'],
            phase_a_normal_safety=normal['phase_a_normal_safety'],
            clearance_m=normal['clearance_m'],
            boundary_contact_reason=normal['boundary_contact_reason'],
            boundary_check_mode=normal['boundary_check_mode'])
        authority=normal.get('phase_a_normal_visibility_authority')
        if authority is not None:
            result['phase_a_normal_visibility_authority']=authority
        return result
    def _preparation_source_confirmed(self,guard,groups,kwargs):
        """Confirm a NORMAL path candidate before entering the B/E planner.

        Phase A has already run the full current+retained body, path, braking
        and visibility safety pass and continues to impose its speed cap (or
        immediate stop).  B's configured multi-source confirmation therefore
        belongs before, not inside, its second full-scene planning pass.  This
        keeps one-frame road returns from running duplicate obstacle geometry
        for hundreds of solids while preserving the original distinct-source
        threshold for a real static obstacle.
        """
        context=getattr(guard,'_distance_context',{}).get(
            'path_conflict',{})
        metadata=context.get('solid_metadata',{}) \
            if isinstance(context,dict) else {}
        if (isinstance(metadata,dict) and
                metadata.get('solid_source') in (
                    'MAPPED_CURRENT_RAW','MAPPED_STATIC_HISTORY') and
                metadata.get('paired_physical_face_proof') is True):
            # SceneMemory still keeps the exact current raw solid in Phase A's
            # body/path tree and applies the unchanged tracking/physical C3
            # floors.  The independent paired-face proof says only that this
            # same return is fixed road infrastructure, so dispatching B's
            # lateral obstacle planner for it would duplicate the geometry as
            # a fictitious movable obstacle.  Any unproved/current obstacle
            # remains on the ordinary distinct-source confirmation path.
            return False
        if (isinstance(metadata,dict) and
                metadata.get('solid_source')=='STATIC_HISTORY'):
            # SceneMemory is the single temporal owner for retained static
            # geometry.  Do not let this planner's coarse intersection cache
            # re-confirm a one-frame (or already clear) history fragment with
            # a different nearby raw road return.  The Phase-A guard keeps the
            # exact zero-speed safety constraint while that record is either
            # confirmed by SceneMemory or retired from a fresh clear view.
            return metadata.get('confirmed') is True
        solid=getattr(guard,'_path_conflict_solid',None)
        if solid is None or getattr(solid,'geom_type',None)!='Polygon':
            return True
        points=tuple((float(x),float(y))
            for x,y,*_ in tuple(solid.exterior.coords)[:-1])
        if len(points)<3:return True
        stamp=kwargs.get('observation_stamp_ns')
        if stamp is None:stamp=kwargs.get('now_sec')
        detected=obstacle_polygons(groups)
        return bool(self._confirm_normal_hazards(
            (points,),detected,stamp))
    def plan(self,reference,groups,pose,*,route_waypoints=(),**kwargs):
        self._route_waypoints=tuple((identifier,tuple(point)) for identifier,point in route_waypoints)
        guard=self.normal_guard;normal=None;was_normal=self.state=='NORMAL'
        # D keeps the recorded approach on the unchanged A path.  At the
        # recorded acquisition point select the fixed maneuver before B's
        # NORMAL-reference containment check; the selected path then enters
        # the unchanged live raw-body, road-boundary and map validation below.
        if self.state=='NORMAL':
            fixed_status=self.fixed_scenario_status(
                kwargs.get('global_reference'),pose,
                kwargs.get('speed_kmh',0.))
            scenario=(fixed_status or {}).get('scenario')
            if fixed_status is not None and fixed_status['ready'] and \
                    scenario is not None:
                self._activate_fixed_scenario(scenario,
                    kwargs.get('global_reference'),pose,
                    kwargs.get('current_link_id',''),
                    kwargs.get('route_link_ids',()),
                    kwargs.get('route_link_index'))
                was_normal=False
        if self.state=='NORMAL' and guard is not None:
            self._refresh_normal_bank(kwargs)
            normal=guard.plan(reference,groups,pose,**kwargs)
            if normal['blocked']:
                self._failure_context=normal.get('failure_context',{});return self.stop('B_NORMAL_'+normal['reason'])
            fixed=self._fixed_scenario_approach(reference,
                kwargs.get('global_reference'),pose,
                kwargs.get('speed_kmh',0.),normal,
                kwargs.get('current_link_id',''),
                kwargs.get('route_link_ids',()),
                kwargs.get('route_link_index'))
            if fixed!='ACTIVATED' and fixed is not None:return fixed
            if fixed=='ACTIVATED':was_normal=False
            conflict=normal.get('phase_a_normal_safety',{}).get('first_conflict_distance_m')
            if conflict is None:
                # Phase A owns the unified current + confirmed-static scene.
                # Do not let Static20's separate confirmation cache resurrect
                # a road-surface fragment after SENSOR_HOLD when that owner
                # proves the route clear.  A real occluded obstacle remains in
                # Phase A's confirmed occupancy and therefore still reports a
                # conflict here.
                self.remembered=();self._normal_tracks=[]
                self._normal_detection_frames=self._confirmed_path_obstacles=0
                self._hazards=();self._detection_trigger_m=None
            preparation=conflict is not None and \
                self._preparation_conflict(reference,groups)
            if (not preparation or
                    self.config.normal_obstacle_confirmations>1 and
                    not self._preparation_source_confirmed(
                        guard,groups,kwargs)):
                return self._normal_guard_result(
                    reference,pose,normal)
        elif guard is not None and len(reference)>=2 and kwargs.get('observation_valid',True):
            index=PolylineIndex(reference);ego=max(0.,min(index.lengths[-1],index.project(pose[:2])))
            guard.occupancy.update(obstacle_polygons(groups),index,ego,self.body.rear_overhang_m,self.config.observation_padding_m,
                pose=pose,stamp=kwargs.get('observation_stamp_ns'),now=kwargs.get('now_sec',0.))
        if guard is not None and self.config.integrated_strategy:
            self._integrated_retained_static=self._confirmed_static_rows(guard)
        fixed_active=self._fixed_scenario_active
        result=super().plan(reference,groups,pose,route_waypoints=route_waypoints,**kwargs)
        if fixed_active is not None and self.state=='NORMAL':
            self._fixed_scenario_completed.add(fixed_active)
            self._fixed_scenario_active=None
        if guard is not None:guard.previous_pose=pose
        if self.state=='NORMAL':
            self.config=replace(self.config,
                avoid_speed_kmh=self.requested_avoidance_kmh,
                command_delay_s=self.requested_command_delay_s)
            result['effective_avoidance_kmh']=self.config.avoid_speed_kmh
            if normal is not None:
                cap=normal['speed_cap_kmh'];previous=result.get('speed_cap_kmh')
                if cap is not None:result['speed_cap_kmh']=cap if previous is None else min(cap,previous)
                result['phase_a_normal_guard_implementation_sha256']=normal['phase_a_implementation_sha256']
                result['phase_a_normal_safety']=normal['phase_a_normal_safety']
                authority=normal.get('phase_a_normal_visibility_authority')
                if authority is not None:
                    result['phase_a_normal_visibility_authority']=authority
            # NORMAL may confirm an obstruction just outside the speed-based
            # detection trigger, then temporarily lose its current LiDAR face.
            # Preserve that TWO-SOURCE-FRAME proof until preparation begins;
            # deleting it forces a dangerously late second detection. Single
            # frame convex history remains excluded from NORMAL memory.
            if was_normal:
                self.remembered=tuple(t['solid'] for t in self._normal_tracks if t['confirmed'])
            else:
                # A completed fixed maneuver has already passed its captured
                # obstruction. A owns exact static history for the next NORMAL
                # segment; the old core confirmation episode must not leak.
                self.remembered=();self._normal_tracks=[]
                self._normal_detection_frames=self._confirmed_path_obstacles=0
        return result
    def _natural_waypoints_preserved(self,chosen,option,pose):
        proof=waypoint_join_proof(chosen.entry_path,option.continuation,self._global_path,pose,
            getattr(self,'_route_waypoints',()),self.config.tracking_limit_m)
        if proof is None:return False
        self._entry_context['natural_join_waypoint_proof']=proof
        return True

    def _native_candidates_with_headroom(self,candidates):
        """Reserve E's measured side-reveal growth before native commitment.

        The hard live collision floor is unchanged.  A zero reserve preserves
        the completed B/D native-lane selection byte-for-byte; Phase E alone
        asks the existing road-offset solver for more space when a bus-sized
        surface leaves too little repeatability headroom.
        """
        reserve=getattr(self,'native_lane_clearance_headroom_m',0.)
        if reserve==0.:return candidates
        required=self.config.obstacle_margin_m+reserve;rows=[];evaluated=[]
        for candidate in candidates:
            if candidate.rejection or not candidate.entry_path:
                evaluated.append(candidate);continue
            clearance=self._hazard_clearance(candidate.entry_path)
            accepted=not math.isnan(clearance) and clearance+1e-9>=required
            rows.append(dict(clearance_m=clearance,required_m=required,
                accepted=accepted,entry_end_s=candidate.entry_end_s,
                transition_length_m=candidate.transition_length_m))
            evaluated.append(replace(candidate,obstacle_clearance_m=clearance,
                rejection=(candidate.rejection if accepted else
                    'NATIVE_CLEARANCE_HEADROOM_UNPROVEN')))
        self._entry_context['native_clearance_headroom']=dict(
            reserve_m=reserve,required_m=required,candidates=rows)
        return evaluated

    def _native_return_slice_deadline(self,remaining_options):
        """Share one worker budget without starving the proved offset fallback."""
        deadline=getattr(self,'_search_deadline_sec',None)
        budget=float(getattr(self,'_worker_search_budget_sec',0.) or 0.)
        corridor=getattr(self.network,'road_corridor',None)
        if (deadline is None or budget<=0. or remaining_options<=0 or
                not getattr(self,'complete_offset_search',False) or corridor is None):
            return deadline,None
        now=time.perf_counter()
        # Native lanes remain first choice, but an unprovable return family
        # cannot consume the whole episode. Reserve 60% for the independent
        # road-offset/return proof and share the rest across native options.
        fallback_reserve=.6*budget
        available=max(0.,deadline-now-fallback_reserve)
        window=available/remaining_options
        sliced=min(deadline,now+window)
        return sliced,dict(window_s=window,remaining_options=remaining_options,
            fallback_reserve_s=fallback_reserve,global_remaining_s=max(0.,deadline-now))

    def _search_entry(self,reference,pose,speed_kmh,actual_curvature,current_link_id,
                      route_link_ids,route_link_index,distance,body_cache=None,*,_native_only=False):
        self._complete_offsets={}
        self._complete_offset_proofs={}
        self._return_component_cache={}
        self._entry_proof_origin=(tuple(pose),actual_curvature)
        if getattr(self,'_entry_native_exhausted_episode',False):
            if _native_only:return self._block('NO_VALID_ADJACENT_LANE')
            result=self._offset_speed_search(reference,pose,speed_kmh,actual_curvature,
                current_link_id,route_link_ids,route_link_index,distance,body_cache,
                lane_search_exhausted=True)
            self._entry_context['native_lane_episode_reuse']=dict(
                classification='SAME_BOUNDED_OBSTACLE_EPISODE',
                action='SKIP_DUPLICATE_NATIVE_GEOMETRY_AND_REPROVE_ROAD_OFFSET')
            return self._adopt_complete_offset(result)
        if (self.network.links.get(current_link_id,{}).get('link_type') not in ('6',6) or
                self.selected is not None and self.selected.mode=='road_offset'):
            if _native_only:return self._block('NO_VALID_ADJACENT_LANE')
            # Keep the existing offset implementation and its return proof.
            result=self._offset_speed_search(reference,pose,speed_kmh,actual_curvature,current_link_id,
                route_link_ids,route_link_index,distance,body_cache)
            return self._adopt_complete_offset(result)
        snapshot=self._lane_snapshot
        if snapshot is None:return self._block('LANE_BANK_PREPARING')
        self._entry_context=dict(current_link_id=current_link_id,pose=tuple(pose),
            candidate_source='PRECOMPUTED_MGEO_NATIVE_LANES',candidate_count=len(snapshot.options),
            precompute_ms=snapshot.elapsed_ms,candidate_checks=[])
        options=[o for o in snapshot.options if o.pair is not None and
                 current_link_id in {a for a,b in o.pair.ids}]
        options.sort(key=lambda o:(o.hops,o.continuation.merge_station_m is None,o.lane_id))
        generated=[]
        for option_index,option in enumerate(options):
            check=dict(lane_id=option.lane_id,hops=option.hops,reason=option.exit_reason)
            self._entry_context['candidate_checks'].append(check)
            if option.exit_reason:continue
            try:guide=control_local_path(option.points,pose,self.config.prediction_distance_m)
            except ValueError:check['reason']='NATIVE_GUIDE_UNAVAILABLE';continue
            if self._normal_hazards(guide,self.remembered):
                check['reason']='NATIVE_LANE_BLOCKED';continue
            front=min(option.pair.original_index.project(p) for o in self._hazards for p in o)
            candidates=self._generate_entry(option.pair,pose,speed_kmh,actual_curvature,front,body_cache)
            candidates=self._native_candidates_with_headroom(candidates)
            generated.extend(candidates)
            self.candidates=tuple(generated)
            safe=[c for c in candidates if not c.rejection]
            if not safe:check['reason']='ENTRY_GEOMETRY_REJECTED';continue
            chosen=min(safe,key=lambda c:c.cost);original_chosen=chosen
            # Mission waypoints must remain reachable after the diversion.
            # Prove a complete native return now, rather than cruising past
            # intermediate route nodes in a parallel lane. Standalone callers
            # without waypoint constraints retain the existing continuation.
            reserve=(self.config.lookahead_min_m+max(speed_kmh,self.config.avoid_speed_kmh)/3.6*4.+
                     max(self.config.transition_lengths_m)+self._rollout_distance(speed_kmh)+10.)
            if ((getattr(self,'_route_waypoints',()) and not self._natural_waypoints_preserved(chosen,option,pose)) or
                    option.continuation.merge_station_m is None and
                    option.pair.length-chosen.entry_end_s<=reserve):
                global_deadline=getattr(self,'_search_deadline_sec',None)
                sliced,budget_row=self._native_return_slice_deadline(len(options)-option_index)
                proved=None;budget_exhausted=False
                if budget_row is not None:
                    budget_row['lane_id']=option.lane_id
                    self._entry_context.setdefault('native_return_budget_slices',[]).append(budget_row)
                    self._search_deadline_sec=sliced
                try:
                    for proposed in sorted(safe,key=lambda c:c.cost):
                        proof=self._complete_return_proof(proposed,option.pair,speed_kmh)
                        if proof is not None:
                            proved=(self._complete_offsets.pop(id(proposed)),proposed,proof)
                            break
                except SearchBudgetExceeded:
                    budget_exhausted=True
                finally:
                    self._search_deadline_sec=global_deadline
                if proved is not None:
                    chosen,original_chosen,proof=proved
                    self._entry_context['native_return_proof']=proof
                else:
                    reason=('NATIVE_RETURN_SEARCH_BUDGET_EXHAUSTED' if budget_exhausted
                            else 'NATIVE_RETURN_OPENING_UNPROVEN')
                    check['reason']=reason
                    generated=[replace(c,rejection=reason)
                               if any(c is item for item in safe) else c for c in generated]
                    continue
            # Commit one validated lane; future bank updates cannot change it.
            self.selected=chosen;self.pair=option.pair
            self._strategy=Strategy.LANE_STATIC;self._road_area=getattr(self.pair,'road_area',None)
            if chosen.complete_return and self._road_area is None:
                self._road_area=getattr(self.network,'road_corridor',None)
            self._original=self.pair.original;self._last_progress=None;self._entry_wait_path=()
            setattr(self,self.pair.side+'_lane',self.pair.adjacent)
            self.candidates=tuple(chosen if c is original_chosen else c for c in generated)
            self.state='AVOID_ENTRY';self.reason='';self.entry_commits+=1
            self._entry_context.update(committed_lane_token=option.lane_id,
                lane_selection_reason='CLEAR_NATIVE_CENTERLINE_AND_VALIDATED_SMOOTH_ENTRY',
                natural_join_prepared=option.continuation.merge_station_m is not None)
            check['reason']='SELECTED'
            return self._result(self.selected.entry_path)
        self.candidates=tuple(generated)
        if _native_only:return self._block('NO_VALID_ADJACENT_LANE')
        # Ordinary roads can have one lane, or all legal adjacent lanes can
        # be occupied. Topology alone must not suppress a proved within-road
        # offset. Run it only after native candidates are exhausted; execution
        # still has one owner and every shared map/LiDAR/return gate applies.
        native_context=self._entry_context
        try:
            result=self._offset_speed_search(reference,pose,speed_kmh,actual_curvature,current_link_id,
                route_link_ids,route_link_index,distance,body_cache,lane_search_exhausted=True)
        finally:
            self._entry_context['native_lane_search']=native_context
        self.candidates=tuple(generated)+self.candidates
        return self._adopt_complete_offset(self._result(result['points'],speed_cap=result['speed_cap_kmh']))


    def _offset_speed_search(self,*args,**kwargs):
        requested=self.requested_avoidance_kmh
        proof_cap=float(getattr(self,'road_offset_proof_speed_cap_kmh',0.))
        speeds=(min(requested,proof_cap),) if proof_cap>0. else tuple(
            dict.fromkeys([requested]+[v for v in (15.,10.) if v<requested]))
        deadline=getattr(self,'_search_deadline_sec',None)
        if deadline is None:deadline=time.perf_counter()+12.
        probes=[];last=None
        for index,speed in enumerate(speeds):
            if time.perf_counter()>=deadline:break
            remaining=deadline-time.perf_counter()
            # Prefer the request, but do not consume the final complete-proof
            # window on intermediate speed attempts after a curved approach.
            # This reallocates the SAME episode deadline; it never extends it.
            window=min(3.,max(0.,remaining-4.)) if index<len(speeds)-1 else remaining
            if window<=0.:
                probes.append(dict(speed_kmh=speed,elapsed_ms=0.,proven=False,
                    reason='BUDGET_RESERVED_FOR_LOWER_COMPLETE_PROOF',
                    classification='BOUNDED_SEARCH_NOT_A_PHYSICAL_IMPOSSIBILITY_PROOF'))
                continue
            probe=copy(self);probe.config=replace(self.config,avoid_speed_kmh=speed)
            # Speed changes invalidate controller/kinematic proofs, not exact
            # fixed-body map sweeps. Reuse only those bounded immutable caches
            # inside this one worker episode; live obstacles remain uncached.
            probe._map_sweep_cache=self._map_sweep_cache
            probe._fixed_sweep_cache=self._fixed_sweep_cache
            probe._search_deadline_sec=min(deadline,time.perf_counter()+window)
            probe_args=list(args)
            # A lower-speed proof is CONDITIONAL on adoption at that speed.
            # EntrySearch waits for measured speed <= selected+.2, then runs
            # the original current-pose/speed/curvature validation. Proving it
            # at the old pre-braking speed needlessly rejects viable curves.
            probe_args[2]=min(probe_args[2],speed)
            began=time.perf_counter()
            try:
                if index>0 and kwargs.get('lane_search_exhausted'):
                    # A20 native return rejection does not reject the native
                    # lane at15/10. Couple speed and strategy before forcing
                    # all lower-speed trials into the road-offset fallback.
                    result=probe._search_entry(*probe_args,_native_only=True)
                    if result['blocked']:
                        tier_deadline=probe._search_deadline_sec
                        probe=copy(self);probe.config=replace(self.config,avoid_speed_kmh=speed)
                        probe._map_sweep_cache=self._map_sweep_cache
                        probe._fixed_sweep_cache=self._fixed_sweep_cache
                        probe._search_deadline_sec=tier_deadline
                        result=StaticObstaclePlanner._search_entry(probe,*probe_args,**kwargs)
                else:result=StaticObstaclePlanner._search_entry(probe,*probe_args,**kwargs)
            except SearchBudgetExceeded:result=probe._block('ENTRY_SEARCH_BUDGET_EXHAUSTED')
            probes.append(dict(speed_kmh=speed,elapsed_ms=(time.perf_counter()-began)*1000,
                proven=not result['blocked'],reason=result['reason'],selected_mode=getattr(probe.selected,'mode',None),classification='BOUNDED_SEARCH_NOT_A_PHYSICAL_IMPOSSIBILITY_PROOF'))
            last=(result,probe)
            if not result['blocked']:
                retained={k:getattr(self,k,None) for k in ('normal_guard','_lane_bank','_preview_executor','_preview_future')}
                self.__dict__.update(probe.__dict__)
                for key,value in retained.items():setattr(self,key,value)
                self._search_deadline_sec=deadline
                self._entry_context['offset_speed_probes']=probes
                self._entry_context['strategy_speed_probes']=probes
                self._entry_context['requested_avoidance_kmh']=requested
                self._entry_context['selected_avoidance_kmh']=speed
                return self._result(result['points'],speed_cap=result.get('speed_cap_kmh'))
            if result['reason'] not in ('NO_SAFE_ENTRY','OFFSET_RETURN_UNPROVEN','ENTRY_SEARCH_BUDGET_EXHAUSTED','NO_VALID_ADJACENT_LANE'):break
        if last is not None:
            failed=last[1]
            # A failed speed probe is still the authoritative bounded search
            # result. Preserve its candidate/rejection state so the owner can
            # distinguish retryable geometry from a hard map/body rejection
            # instead of blindly repeating the same opaque NO_SAFE_ENTRY job.
            for name in ('candidates','left_lane','right_lane',
                    'candidate_lane_batches','_collision_context','_failure_context'):
                setattr(self,name,getattr(failed,name))
            self.generated_transition_count=max(
                self.generated_transition_count,failed.generated_transition_count)
            self._entry_context=failed._entry_context
            self._entry_context['offset_speed_probes']=probes
            return self._block(last[0]['reason'])
        self._entry_context['offset_speed_probes']=probes
        return self._block('ENTRY_SEARCH_BUDGET_EXHAUSTED')

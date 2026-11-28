"""D-only dynamic passing; B static behavior is delegated outside an episode."""
import math,time
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from copy import copy
import os
from shapely.errors import ShapelyError
from .preparation import initialize,prepare_current
import numpy as np
from edgenode_static20_experiment.static20_planner import Static20Planner
from edgenode_planning.lane_candidate_planner import LaneCandidatePlanner
from edgenode_planning.lane_geometry import PolylineIndex,sample,arc
from edgenode_planning.lattice_path import LatticeCandidate,heading_error
from .fixed_path_work import control_local_path,polyline_index
from edgenode_planning.lane_candidate_bank import reverse_crossing_reason
from edgenode_planning.dynamic_traffic import following_speed_kmh
from edgenode_planning.avoidance_geometry import obstacle_polygons
from .trajectory import maneuver,APPROACH_M,PREPARED_APPROACH_M,transition_length
from .traffic import assess,rectangle
from .scene_memory import SceneMemory,collision_parts
from .lane_clearance import clearance_pair,parallel_clearance
from .provenance import implementation_sha256
from .motion_occupancy import future_fixed_pieces
from .geometry_ops import inflate as exact_inflate
from .prepared_pp import PreparedPurePursuit
from .command_envelope import command_limit,BoundedPurePursuit
from .dynamic_rollout import dynamic_rollout,CertifiedPathCorridor
from .vector_pp import VectorPreparedPurePursuit
from .cached_normal import CachedNormalSafetyPlanner,prepared_obstacle_groups
from .return_safety import return_clearance
from .speed_policy import entry_speed,stage_speed_cap
from .deadline import PlanningTransactionDeferred
from .rollout_collision_bounds import RolloutCollisionBounds
from .physical_state_forecast import SOURCE_CLOCK,PHYSICAL_BASES,select_basis
from .kinematic_time import BASIS as KINEMATIC_TIME_BASIS,LONG_WINDOW as KINEMATIC_LONG_WINDOW

TIME_HOLD_REACQUISITION_SPEED_KMH=5.0
TIME_HOLD_STATIONARY_LIMIT_KMH=.15
TIME_HOLD_REACQUISITION_RELEASE_SPEED_KMH=4.5

def stationary_fragment_partition(tracks,*,phase_e_fragment_bridge=False):
    """Separate unknown traffic from one stable static vehicle's fragments.

    Long vehicles can expose more than one disjoint face.  The tracker keeps
    the stable body and may also emit a short-lived, unusable UNKNOWN component
    at the far face.  Near the vehicle, one of two mature components can also
    lose its usable flag for one frame while the other component stays STATIC.
    Treat either component as part of the static obstacle only when its center
    is inside the same-source, same-lane vehicle prior.  A mature component
    must retain bounded stationary speed uncertainty and cannot be missed.
    Raw obstacle polygons remain untouched for B's body/path collision checks.
    """
    stable=[]
    for track in tracks:
        sigma=track.get('motion_sigma_mps')
        if (track.get('motion')=='STATIC' and track.get('usable') is True and
                track.get('missed') is False and track.get('velocity_valid') is True and
                track.get('stationary_partial_view_hypothesis') is True and
                type(track.get('frames')) is int and track['frames']>=20 and
                type(sigma) in (int,float) and math.isfinite(sigma) and sigma<=.3):
            stable.append(track)
    recent_missed_static=[]
    if phase_e_fragment_bridge is True:
        for track in tracks:
            sigma=track.get('motion_sigma_mps');age=track.get('age_s')
            speed=track.get('speed_mps')
            if (track.get('motion')=='STATIC' and track.get('usable') is True and
                    track.get('missed') is True and track.get('velocity_valid') is True and
                    track.get('stationary_partial_view_hypothesis') is True and
                    track.get('stationary_support_tolerance_m')==.6 and
                    type(track.get('frames')) is int and track['frames']>=20 and
                    type(age) in (int,float) and math.isfinite(age) and 0.<=age<=.6 and
                    type(speed) in (int,float) and math.isfinite(speed) and 0.<=speed<=.3 and
                    type(sigma) in (int,float) and math.isfinite(sigma) and sigma<=.3):
                recent_missed_static.append(track)
    owner_candidates=stable+recent_missed_static
    recent_owner_ids={track.get('id') for track in recent_missed_static}
    shadowed=[];unresolved=[];stationary_hypothesis_ids=[]
    for track in tracks:
        if track.get('motion')!='UNKNOWN':continue
        center=track.get('center_xy');source=track.get('observed_ns')
        lane=(track.get('lane') or {}).get('link_id')
        frames=track.get('frames');age=track.get('age_s');speed=track.get('speed_mps')
        sigma=track.get('motion_sigma_mps')
        anchored_static=(track.get('stationary_partial_view_hypothesis') is True and
            track.get('stationary_support_tolerance_m')==.6 and
            track.get('usable') is False and track.get('missed') is False and
            track.get('velocity_valid') is False and
            type(frames) is int and frames>=20 and
            type(age) in (int,float) and math.isfinite(age) and 0.<=age<=.6 and
            type(speed) in (int,float) and math.isfinite(speed) and speed<=.3 and
            type(sigma) in (int,float) and math.isfinite(sigma) and sigma<=.3 and
            isinstance(center,(list,tuple)) and len(center)==2 and
            all(type(x) in (int,float) and math.isfinite(x) for x in center) and
            type(source) is int)
        if anchored_static:
            stationary_hypothesis_ids.append(track.get('id'))
            shadowed.append(dict(id=track.get('id'),owner_id=track.get('id'),
                source_ns=source,lane=lane))
            continue
        fresh_fragment=type(frames) is int and 1<=frames<=8
        speed_valid=type(speed) in (int,float) and math.isfinite(speed)
        surface_reacquisition=(type(frames) is int and
            1<=frames<=(8 if phase_e_fragment_bridge is True else 3) and
            track.get('velocity_valid') is False and speed_valid and speed<=3.)
        mature_static_component=(type(frames) is int and frames>=20 and
            track.get('missed') is False and
            type(sigma) in (int,float) and math.isfinite(sigma) and sigma<=.3)
        eligible=(track.get('usable') is False and
            (fresh_fragment or mature_static_component) and
            type(age) in (int,float) and math.isfinite(age) and 0.<=age<=1.2 and
            speed_valid and (speed<=.3 or surface_reacquisition) and
            isinstance(center,(list,tuple)) and len(center)==2 and
            all(type(x) in (int,float) and math.isfinite(x) for x in center) and
            type(source) is int and (bool(lane) or track.get('missed') is True))
        owner=None
        if eligible:
            for candidate in owner_candidates:
                candidate_lane=(candidate.get('lane') or {}).get('link_id')
                candidate_source=candidate.get('observed_ns')
                if track.get('missed') is False:
                    if candidate.get('id') in recent_owner_ids:
                        if (not lane or candidate_lane!=lane or
                                type(candidate_source) is not int or source<candidate_source or
                                source-candidate_source>
                                    STATIONARY_IDENTITY_GRACE_NS):continue
                    elif candidate_lane!=lane or candidate_source!=source:continue
                elif (type(candidate_source) is not int or
                        source>candidate_source or
                        candidate_source-source>1_200_000_000 or
                        lane and candidate_lane!=lane):continue
                origin=candidate.get('center_xy');heading=candidate.get('heading_rad')
                length=candidate.get('vehicle_length_model_m');width=candidate.get('vehicle_width_model_m')
                if (not isinstance(origin,(list,tuple)) or len(origin)!=2 or
                        not all(type(x) in (int,float) and math.isfinite(x)
                                for x in (*origin,heading,length,width)) or
                        length<=0. or width<=0.):continue
                dx=center[0]-origin[0];dy=center[1]-origin[1]
                forward=abs(dx*math.cos(heading)+dy*math.sin(heading))
                lateral=abs(-dx*math.sin(heading)+dy*math.cos(heading))
                if forward<=length/2+.2 and lateral<=width/2+.2:
                    owner=candidate;break
        row=dict(id=track.get('id'),owner_id=owner.get('id') if owner else None,
            source_ns=source,lane=lane or
                ((owner.get('lane') or {}).get('link_id') if owner else None))
        (shadowed if owner else unresolved).append(row)
    return dict(stable_ids=[track.get('id') for track in stable],
        recent_missed_static_owner_ids=sorted(recent_owner_ids),
        stationary_hypothesis_ids=stationary_hypothesis_ids,
        shadowed_unknown=shadowed,unresolved_unknown=unresolved,
        raw_obstacle_geometry_preserved=True)


def stationary_body_envelopes(tracks,admitted_ids):
    """Build only bounded E static-body occupancy; never replace raw solids.

    The tracker anchor and model dimensions come from the already active
    partial-view hypothesis.  Its existing 0.6 m support tolerance is applied
    to every side, so later visible faces cannot grow outside this envelope
    without first invalidating the hypothesis.
    """
    admitted_ids=set(admitted_ids);result=[]
    for track in tracks:
        center=track.get('center_xy');heading=track.get('heading_rad')
        length=track.get('vehicle_length_model_m');width=track.get('vehicle_width_model_m')
        tolerance=track.get('stationary_support_tolerance_m')
        frames=track.get('frames');age=track.get('age_s');speed=track.get('speed_mps')
        numeric=(*center,heading,length,width,tolerance,age,speed) if (
            isinstance(center,(list,tuple)) and len(center)==2) else ()
        if (track.get('id') not in admitted_ids or
                track.get('stationary_partial_view_hypothesis') is not True or
                tolerance!=.6 or track.get('missed') is not False or
                type(frames) is not int or frames<20 or len(numeric)!=8 or
                not all(type(value) in (int,float) and math.isfinite(value)
                    for value in numeric) or
                length<=0. or width<=0. or not 0.<=age<=.6 or not 0.<=speed<=.3):
            continue
        polygon=rectangle(center,heading,length+2*tolerance,width+2*tolerance)
        result.append(dict(id=track['id'],polygon=polygon,
            model_length_m=length,model_width_m=width,
            support_tolerance_m=tolerance))
    return result


STATIONARY_IDENTITY_GRACE_NS=600_000_000
STATIONARY_PARTIAL_AXIS_E_GRACE_NS=800_000_000
STATIONARY_PARTIAL_VIEW_JITTER_GRACE_NS=200_000_000
STATIONARY_PARTIAL_VIEW_JITTER_SPEED_MPS=.35
STATIONARY_PARTIAL_VIEW_JITTER_SIGMA_MPS=.15


def stationary_identity_snapshot(track,tracker_session_id):
    """Capture only the geometry needed for bounded static-ID continuity."""
    identity=track.get('id');source=track.get('observed_ns')
    center=track.get('center_xy');heading=track.get('heading_rad')
    length=track.get('vehicle_length_model_m');width=track.get('vehicle_width_model_m')
    frames=track.get('frames');lane=(track.get('lane') or {}).get('link_id')
    if (type(identity) is not int or not isinstance(tracker_session_id,str) or
            not tracker_session_id or type(source) is not int or
            type(frames) is not int or frames<20 or
            not isinstance(center,(list,tuple)) or len(center)!=2 or
            not all(type(x) in (int,float) and math.isfinite(x)
                    for x in (*center,heading,length,width)) or
            length<=0. or width<=0.):
        return None
    return dict(id=identity,tracker_session_id=tracker_session_id,
        last_static_source_ns=source,center_xy=tuple(center),heading_rad=heading,
        vehicle_length_model_m=length,vehicle_width_model_m=width,
        frames=frames,lane=lane)


def stationary_identity_continuity(tracks,history,tracker_session_id,
        *,phase_e_partial_view_bridge=False):
    """Recognize a bounded UNKNOWN demotion of the exact mature static ID.

    This does not remove obstacle geometry.  It only prevents a <=0.6 s
    classification dropout from being treated as a new traffic participant
    while the same tracker ID remains inside its last proven static body.
    """
    if not isinstance(history,dict) or not isinstance(tracker_session_id,str):
        return []
    output=[]
    for track in tracks:
        if track.get('motion')!='UNKNOWN':continue
        previous=history.get(track.get('id'))
        if not isinstance(previous,dict) or previous.get('tracker_session_id')!=tracker_session_id:
            continue
        source=track.get('observed_ns');frames=track.get('frames')
        center=track.get('center_xy');heading=track.get('heading_rad')
        length=track.get('vehicle_length_model_m');width=track.get('vehicle_width_model_m')
        age=track.get('age_s');speed=track.get('speed_mps');sigma=track.get('motion_sigma_mps')
        lane=(track.get('lane') or {}).get('link_id');old_lane=previous.get('lane')
        delta=(source-previous['last_static_source_ns']
            if type(source) is int and type(previous.get('last_static_source_ns')) is int
            else None)
        numeric=(*center,heading,length,width,age,speed) if (
            isinstance(center,(list,tuple)) and len(center)==2) else ()
        bounded_sigma=(type(sigma) in (int,float) and math.isfinite(sigma)
            and 0.<=sigma<=.3)
        partial_axis_sigma_gap=(
            'motion_sigma_mps' in track and sigma is None and
            track.get('stationary_partial_view_hypothesis') is True and
            track.get('stationary_support_tolerance_m')==.6)
        partial_view_centroid_jitter=(phase_e_partial_view_bridge is True and
            track.get('stationary_partial_view_hypothesis') is True and
            track.get('stationary_support_tolerance_m')==.6 and
            type(delta) is int and 0<=delta<=STATIONARY_PARTIAL_VIEW_JITTER_GRACE_NS and
            type(speed) in (int,float) and math.isfinite(speed) and
            .3<speed<=STATIONARY_PARTIAL_VIEW_JITTER_SPEED_MPS and
            type(sigma) in (int,float) and math.isfinite(sigma) and
            0.<=sigma<=STATIONARY_PARTIAL_VIEW_JITTER_SIGMA_MPS)
        identity_grace_ns=(STATIONARY_PARTIAL_AXIS_E_GRACE_NS
            if phase_e_partial_view_bridge is True and partial_axis_sigma_gap
            else STATIONARY_IDENTITY_GRACE_NS)
        if (track.get('usable') is not False or track.get('missed') is not False or
                track.get('velocity_valid') is not False or
                type(frames) is not int or frames<previous.get('frames',20) or
                delta is None or not 0<=delta<=identity_grace_ns or
                len(numeric)!=7 or
                not all(type(x) in (int,float) and math.isfinite(x) for x in numeric) or
                not 0.<=age<=.6 or not (0.<=speed<=.3 or partial_view_centroid_jitter) or
                not (bounded_sigma or partial_axis_sigma_gap) or
                abs(length-previous['vehicle_length_model_m'])>.25 or
                abs(width-previous['vehicle_width_model_m'])>.25 or
                (lane and old_lane and lane!=old_lane)):
            continue
        heading_delta=abs(math.atan2(math.sin(heading-previous['heading_rad']),
            math.cos(heading-previous['heading_rad'])))
        if heading_delta>math.radians(10.):continue
        dx=center[0]-previous['center_xy'][0];dy=center[1]-previous['center_xy'][1]
        forward=abs(dx*math.cos(previous['heading_rad'])+
            dy*math.sin(previous['heading_rad']))
        lateral=abs(-dx*math.sin(previous['heading_rad'])+
            dy*math.cos(previous['heading_rad']))
        if (forward>previous['vehicle_length_model_m']/2+.3 or
                lateral>previous['vehicle_width_model_m']/2+.3):
            continue
        row=dict(id=track['id'],last_static_source_ns=previous['last_static_source_ns'],
            unknown_source_ns=source,grace_s=delta/1e9)
        if partial_axis_sigma_gap:
            row['uncertainty_basis']='RECENT_STATIC_ACTIVE_FIXED_BODY_PARTIAL_AXIS'
        elif partial_view_centroid_jitter:
            row['uncertainty_basis']='RECENT_STATIC_ACTIVE_FIXED_BODY_CENTROID_JITTER'
        output.append(row)
    return output

class DynamicPlanner(Static20Planner):
    def __init__(self,*args,traffic_provider,coverage_provider,input_admitter=None,entry_speed_kmh=None,lane_clearance_offsets_m=(0.,.2,.35,.5),reported_time_enabled=False,prediction_time_basis=SOURCE_CLOCK,approach_distance_m=APPROACH_M,maximum_clearance_offset_m=.6,independent_warmup_geometry=False,native_global_handoff_m=0.,refresh_prepared_geometry_during_follow=False,cached_observation_properties=False,native_lane_clearance_headroom_m=0.,stationary_body_envelope_enabled=False,measured_steering_recovery_tolerance_rad=0.,early_road_offset_entry=False,minimum_road_offset_transition_m=0.,road_offset_proof_speed_cap_kmh=0.,**kwargs):
        if prediction_time_basis not in (SOURCE_CLOCK,*PHYSICAL_BASES):raise ValueError('Unsupported D prediction time basis')
        if prediction_time_basis in PHYSICAL_BASES and not reported_time_enabled:raise ValueError('Physical future requires reported-time current state')
        self.prediction_time_basis=prediction_time_basis
        if type(cached_observation_properties)is not bool:raise ValueError('D observation property reuse must be boolean')
        self.cached_observation_properties=cached_observation_properties
        if (isinstance(native_lane_clearance_headroom_m,bool) or
                not math.isfinite(native_lane_clearance_headroom_m) or
                not 0.<=native_lane_clearance_headroom_m<=.5):
            raise ValueError('E native lane clearance headroom outside supported domain')
        self.native_lane_clearance_headroom_m=native_lane_clearance_headroom_m
        if type(stationary_body_envelope_enabled)is not bool:
            raise ValueError('E stationary body envelope flag must be boolean')
        self.stationary_body_envelope_enabled=stationary_body_envelope_enabled
        if (isinstance(measured_steering_recovery_tolerance_rad,bool) or
                not math.isfinite(measured_steering_recovery_tolerance_rad) or
                not 0.<=measured_steering_recovery_tolerance_rad<=math.radians(.5)):
            raise ValueError('E measured steering recovery tolerance outside supported domain')
        self.measured_steering_recovery_tolerance_rad=measured_steering_recovery_tolerance_rad
        if type(early_road_offset_entry)is not bool:
            raise ValueError('E early road offset entry flag must be boolean')
        self.early_road_offset_entry=early_road_offset_entry
        if (isinstance(minimum_road_offset_transition_m,bool) or
                not math.isfinite(minimum_road_offset_transition_m) or
                not 0.<=minimum_road_offset_transition_m<=40.):
            raise ValueError('E minimum road offset transition outside supported domain')
        self.minimum_road_offset_transition_m=minimum_road_offset_transition_m
        if (isinstance(road_offset_proof_speed_cap_kmh,bool) or
                not math.isfinite(road_offset_proof_speed_cap_kmh) or
                not (road_offset_proof_speed_cap_kmh==0. or
                     3.<=road_offset_proof_speed_cap_kmh<=20.)):
            raise ValueError('E road offset proof speed cap outside supported domain')
        self.road_offset_proof_speed_cap_kmh=road_offset_proof_speed_cap_kmh
        if type(refresh_prepared_geometry_during_follow)is not bool:raise ValueError('D follow geometry refresh must be boolean')
        self.refresh_prepared_geometry_during_follow=refresh_prepared_geometry_during_follow
        if not math.isfinite(native_global_handoff_m) or not 0.<=native_global_handoff_m<=12.:
            raise ValueError('D native Global Path handoff support invalid')
        self.native_global_handoff_m=native_global_handoff_m
        if type(independent_warmup_geometry)is not bool:raise ValueError('D independent warmup geometry must be boolean')
        self.independent_warmup_geometry=independent_warmup_geometry
        if not math.isfinite(approach_distance_m) or not 4.<=approach_distance_m<=APPROACH_M:
            raise ValueError('D_INVALID_APPROACH_GEOMETRY')
        self.approach_distance_m=approach_distance_m
        if not 0.<=maximum_clearance_offset_m<=1.:raise ValueError('D lane clearance candidates outside supported domain')
        self.maximum_clearance_offset_m=maximum_clearance_offset_m
        self.reported_time_enabled=reported_time_enabled
        self.input_admitter=input_admitter;self.lateral_admission_allowed=True
        self._time_uncertainty_hold_active=False;self._time_uncertainty_hold_session=None
        self._time_uncertainty_hold_source_ns=None;self._time_uncertainty_validation_sources=[]
        self._time_uncertainty_hold_events=[]
        self._time_uncertainty_reacquisition_active=False
        self.lane_clearance_offsets_m=tuple(lane_clearance_offsets_m)
        if not self.lane_clearance_offsets_m or any(not 0.<=x<=maximum_clearance_offset_m for x in self.lane_clearance_offsets_m):raise ValueError('D lane clearance offsets outside supported bound')
        self._proposal_executor=None;self._proposal_future=None;self._proposal_generation=0;self._proposal_map_context=None
        self.traffic_provider=traffic_provider;self.coverage_provider=coverage_provider;self.dynamic=None;self.dynamic_debug={};self.dynamic_completed=0;self.dynamic_pose=None
        self._stationary_history_session=None;self._stationary_track_history={}
        self._d_path_corridor=None
        super().__init__(*args,**kwargs)
        self.entry_speed_kmh=entry_speed(self.config.avoid_speed_kmh,min(18.,self.config.avoid_speed_kmh) if entry_speed_kmh is None else entry_speed_kmh)
        self.normal_guard=CachedNormalSafetyPlanner.from_existing(self.normal_guard)
        self.normal_guard.occupancy=SceneMemory(self.traffic_provider,cached_observation_properties=self.cached_observation_properties)
        self._proposal_executor=ProcessPoolExecutor(max_workers=1,mp_context=get_context('spawn'),initializer=initialize,initargs=(copy(self),));self._proposal_warmup=self._proposal_executor.submit(os.getpid)
    def _actual_curvature_admissible(self,actual_curvature):
        if super()._actual_curvature_admissible(actual_curvature):return True
        tolerance=self.measured_steering_recovery_tolerance_rad
        if tolerance<=0. or not math.isfinite(actual_curvature):return False
        measured_angle=abs(math.atan(actual_curvature*self.config.wheelbase_m))
        command_limit=(self.config.max_wheel_angle_rad*
            self.config.max_front_steer_normalized)
        if measured_angle>command_limit+tolerance:return False
        self._entry_context['measured_steering_recovery']=dict(
            actual_curvature_m_inv=actual_curvature,
            measured_wheel_angle_rad=measured_angle,
            command_limit_rad=command_limit,
            tolerance_rad=tolerance,
            unmodified_rollout=True)
        return True
    def close(self):
        super().close()
        if self._proposal_executor is not None:self._proposal_executor.shutdown(wait=True,cancel_futures=True)
    def __getstate__(self):
        state=super().__getstate__();state['traffic_provider']=None;state['coverage_provider']=None;state['input_admitter']=None;state['dynamic']=None;state['_proposal_executor']=None;state['_proposal_future']=None;state['_proposal_warmup']=None;state['_proposal_map_context']=None;state['_stationary_history_session']=None;state['_stationary_track_history']={}
        return state
    def reset(self):
        self._proposal_generation=getattr(self,'_proposal_generation',0)+1
        pending=getattr(self,'_proposal_future',None)
        if pending is not None:pending.cancel()
        self._proposal_future=None
        super().reset();self.dynamic=None;self.dynamic_debug={};self.dynamic_completed=0;self.dynamic_pose=None
        self._d_path_corridor=None
        self._time_uncertainty_hold_active=False;self._time_uncertainty_hold_session=None
        self._time_uncertainty_hold_source_ns=None;self._time_uncertainty_validation_sources=[]
        self._time_uncertainty_reacquisition_active=False
        self._stationary_history_session=None;self._stationary_track_history={}
        if getattr(self,'normal_guard',None) is not None:self.normal_guard.occupancy=SceneMemory(self.traffic_provider,cached_observation_properties=getattr(self,'cached_observation_properties',False))
    def _stationary_continuity(self,value,tracks,stable_ids):
        session=value.get('tracker_session_id');source=value.get('source_stamp_ns')
        if getattr(self,'_stationary_history_session',None)!=session:
            self._stationary_history_session=session;self._stationary_track_history={}
        history=getattr(self,'_stationary_track_history',{})
        history_grace_ns=(STATIONARY_PARTIAL_AXIS_E_GRACE_NS
            if getattr(self,'stationary_body_envelope_enabled',False)
            else STATIONARY_IDENTITY_GRACE_NS)
        if type(source) is int:
            history={identity:row for identity,row in history.items()
                if type(row.get('last_static_source_ns')) is int and
                0<=source-row['last_static_source_ns']<=history_grace_ns}
        else:history={}
        for track in tracks:
            identity=track.get('id')
            if track.get('motion')=='MOVING':history.pop(identity,None)
            if identity in stable_ids:
                snapshot=stationary_identity_snapshot(track,session)
                if snapshot is not None:history[identity]=snapshot
        self._stationary_track_history=history
        return stationary_identity_continuity(tracks,history,session,
            phase_e_partial_view_bridge=getattr(
                self,'stationary_body_envelope_enabled',False))
    def _result(self,*args,**kwargs):
        result=super()._result(*args,**kwargs)
        result.update(phase_d_implementation_sha256=implementation_sha256(),dynamic_debug=self.dynamic_debug,dynamic_completed=self.dynamic_completed,collision_solids_never_removed=True)
        if self.dynamic is not None:result['selected_strategy']='DYNAMIC_OVERTAKE'
        return result
    def stop(self,reason):
        if getattr(self,'dynamic',None) is not None:
            self.dynamic_debug['stop_validation_context']=dict(getattr(self,'_collision_context',{}))
        return super().stop(reason)
    def begin_time_uncertainty_hold(self,reason,source_ns,session):
        """Close motion without discarding an already committed D path.

        This never admits an uncertain time estimate.  A new failing source
        resets all recovery progress and advances the validation watermark.
        """
        if self.dynamic is None:return False
        source_ns=source_ns if type(source_ns)is int else None
        changed=(not self._time_uncertainty_hold_active
            or session!=self._time_uncertainty_hold_session)
        self._time_uncertainty_hold_active=True
        self._time_uncertainty_reacquisition_active=True
        self._time_uncertainty_hold_session=session
        if (source_ns is not None and (self._time_uncertainty_hold_source_ns is None
                or source_ns>self._time_uncertainty_hold_source_ns)):
            self._time_uncertainty_hold_source_ns=source_ns
        self._time_uncertainty_validation_sources=[]
        event=dict(kind='hold',reason=reason,source_ns=source_ns,session=session,
                   zero_speed_required=True,precision_limit_unchanged=.15)
        if changed or not self._time_uncertainty_hold_events or self._time_uncertainty_hold_events[-1]!=event:
            self._time_uncertainty_hold_events.append(event)
            del self._time_uncertainty_hold_events[:-16]
        return True
    def validate_time_uncertainty_recovery(self,source_ns,session,
            recovery_validation_sources=None,now_ns=None):
        """Require three newer sources that passed the unchanged time gate.

        The owner calls this method only after ``active_time_rejection`` has
        accepted the current original source with the existing 0.15 precision
        limit.  Requiring Ego to be stationary here is a deadlock: the
        kinematic estimator intentionally grants no estimate at zero speed.
        Motion nevertheless remains closed through this validation cycle, and
        the following plan must pass every live gate before the post-HOLD
        steering-reacquisition cap can publish a positive target.
        """
        if not self._time_uncertainty_hold_active:return True
        if type(source_ns)is not int or session!=self._time_uncertainty_hold_session:
            return False
        sources=(source_ns,)
        if recovery_validation_sources is not None:
            if (type(now_ns)is not int or not isinstance(recovery_validation_sources,list)
                    or len(recovery_validation_sources)!=3):return False
            checked=[]
            for row in recovery_validation_sources:
                if not isinstance(row,dict):return False
                proof_source=row.get('source_ns');rate=row.get('rate');std=row.get('rate_std')
                if (type(proof_source)is not int or proof_source>source_ns
                        or not -.05<=(now_ns-proof_source)/1e9<=.6
                        or not 0.<=(source_ns-proof_source)/1e9<=.6
                        or row.get('basis')!=KINEMATIC_TIME_BASIS
                        or row.get('uncertainty_model')!=KINEMATIC_LONG_WINDOW
                        or type(rate)not in (int,float)or not math.isfinite(rate)
                        or not .2<=rate<=2.
                        or type(std)not in (int,float)or not math.isfinite(std)
                        or not 0.<=std<=.15):return False
                checked.append(proof_source)
            if any(b<=a for a,b in zip(checked,checked[1:])):return False
            sources=tuple(checked)
        accepted=False
        for candidate in sources:
            if (self._time_uncertainty_hold_source_ns is not None
                    and candidate<=self._time_uncertainty_hold_source_ns):continue
            self._time_uncertainty_hold_source_ns=candidate
            self._time_uncertainty_validation_sources.append(candidate)
            del self._time_uncertainty_validation_sources[:-3]
            accepted=True
        if not accepted:return False
        if len(self._time_uncertainty_validation_sources)<3:return False
        self._time_uncertainty_hold_active=False
        self._time_uncertainty_hold_events.append(dict(
            kind='released',source_ns=source_ns,session=session,
            validation_sources=list(self._time_uncertainty_validation_sources),
            validation_basis=('EXACT_EGO_SOURCE_BUNDLE'
                if recovery_validation_sources is not None else 'CURRENT_TRACKING_SOURCES'),
            current_time_gate_passed=True,
            full_planning_validation_still_required=True,
            precision_limit_unchanged=.15))
        del self._time_uncertainty_hold_events[:-16]
        return True
    def time_uncertainty_hold_snapshot(self):
        return dict(active=self._time_uncertainty_hold_active,
            session=self._time_uncertainty_hold_session,
            source_ns=self._time_uncertainty_hold_source_ns,
            validation_sources=list(self._time_uncertainty_validation_sources),
            required_distinct_valid_sources=3,
            recovery_validation_basis='EXACT_EGO_SOURCES_USING_UNCHANGED_LONG_WINDOW',
            events=list(self._time_uncertainty_hold_events),
            current_time_gate_required=True,
            steering_reacquisition_active=self._time_uncertainty_reacquisition_active,
            steering_reacquisition_speed_cap_kmh=TIME_HOLD_REACQUISITION_SPEED_KMH,
            target_speed_kmh=0.,precision_limit_unchanged=.15,
            committed_path_preserved=True)
    def _time_uncertainty_hold_result(self,reason):
        self.dynamic_debug=dict(getattr(self,'dynamic_debug',{}))
        self.dynamic_debug.update(kinematic_time_ready=False,
            kinematic_time_hold=self.time_uncertainty_hold_snapshot(),
            decision=self.state,reason=reason)
        result=self._result(self.dynamic['points'],speed_cap=0.)
        result.update(reason=reason,kinematic_time_hold=True,
                      kinematic_time_precision_limit=.15)
        return result
    def _inflate(self,points,margin):
        return exact_inflate(points,margin)
    def _rollout(self,*args,**kwargs):
        # Only the D validation copy is accelerated. The actual Control node
        # and completed A/B implementations retain their original PP object.
        original=self.pp;self.pp=PreparedPurePursuit(original)
        limit=getattr(self,'_d_command_limit',None)
        if limit is not None:self.pp=BoundedPurePursuit(self.pp,limit)
        try:return super()._rollout(*args,**kwargs)
        finally:self.pp=original
    def _dynamic_rollout(self,points,pose,speed,actual_curvature,obstacles,
            validation_speed_floor_kmh=None):
        previous=getattr(self,'_d_command_limit',None)
        floor=(self.config.avoid_speed_kmh if validation_speed_floor_kmh is None
               else validation_speed_floor_kmh)
        self._d_command_limit=command_limit(speed,floor,self.pp.wheelbase_m,
            self.pp.max_wheel_angle_rad,self.config.max_front_steer_normalized)
        original=self.pp;self.pp=VectorPreparedPurePursuit(original)
        previous_bounds=getattr(self,'_d_rollout_collision_bounds',None)
        bounds=RolloutCollisionBounds(obstacles);self._d_rollout_collision_bounds=bounds
        try:return dynamic_rollout(self,points,pose,speed,actual_curvature,
            obstacles,validation_speed_floor_kmh=validation_speed_floor_kmh)
        finally:
            self.pp=original;self._d_command_limit=previous
            self._d_rollout_collision_bounds=previous_bounds
            if isinstance(getattr(self,'dynamic_debug',None),dict):
                self.dynamic_debug['rollout_collision_work']=bounds.diagnostics()
                certificate=getattr(self,'_d_path_corridor',None)
                if certificate is not None:
                    self.dynamic_debug['rollout_map_certificate']=certificate.diagnostics()

    def _install_path_corridor(self,points):
        """Install an optimization certificate after exact path safety passed."""
        try:self._d_path_corridor=CertifiedPathCorridor(self,points)
        except (AttributeError,TypeError,ValueError,ArithmeticError,ShapelyError):
            self._d_path_corridor=None

    def _body_safety(self,first,second,obstacles,*,prepared=None):
        certificate=getattr(self,'_d_path_corridor',None)
        if self._check_phase=='PP_ROLLOUT' and certificate is not None:
            geometry=self._body_geometry(first,second) if prepared is None else prepared
            if certificate.covers(self,geometry):
                # The certified tube replaces immutable map/boundary work
                # only.  Every current LiDAR obstacle is still checked by the
                # unchanged owner method and rollout collision bounds.
                return self._obstacle_safety(first,second,obstacles,
                    prepared=geometry)
        return super()._body_safety(first,second,obstacles,prepared=prepared)
    def _validate_live_rollout(self,path,pose,speed,actual_curvature,obstacles,
            *,force_reacquisition_cap=False):
        """Validate full speed, or a strictly capped post-HOLD reacquisition.

        Only the delay-compensated PP tracking rejection may use the capped
        retry.  Every other rejection remains terminal, and the same 0.15 m
        tracking/body/steering gates run again at the exact commanded cap.
        """
        reason=self._dynamic_rollout(path,pose,speed,actual_curvature,obstacles)
        reacquiring=getattr(self,'_time_uncertainty_reacquisition_active',False)
        if not reason:
            if reacquiring and force_reacquisition_cap:
                cap=min(TIME_HOLD_REACQUISITION_SPEED_KMH,
                        self.config.avoid_speed_kmh)
                low_reason=self._dynamic_rollout(
                    path,pose,speed,actual_curvature,obstacles,
                    validation_speed_floor_kmh=cap)
                self.dynamic_debug['tracking_reacquisition']=dict(
                    active=True,
                    full_speed_rejection='',
                    low_speed_time_reacquisition=True,
                    measured_speed_kmh=speed,
                    native_time_release_speed_kmh=
                        TIME_HOLD_REACQUISITION_RELEASE_SPEED_KMH,
                    validated_speed_cap_kmh=cap,
                    capped_validation_reason=low_reason,
                    actual_tracking_limit_m=self.config.tracking_limit_m,
                    precision_limit_unchanged=.15,
                    committed_path_preserved=True)
                if low_reason:return low_reason,None
                return '',cap
            if reacquiring:
                # Rollout success alone is not a complete reacquisition.  In
                # particular, a traffic prediction can still reject this
                # exact source.  Keep the zero-motion recovery ownership until
                # every live planning gate has passed in the owner thread.
                self.dynamic_debug['tracking_reacquisition']=dict(
                    active=True,full_speed_rollout_ready=True,
                    full_planning_validation_pending=True,
                    actual_tracking_limit_m=self.config.tracking_limit_m,
                    precision_limit_unchanged=.15,
                    committed_path_preserved=True)
            return '',None
        if reason!='TRACKING_ERROR' or not reacquiring:return reason,None
        full_context=dict(getattr(self,'_collision_context',{}))
        cap=min(TIME_HOLD_REACQUISITION_SPEED_KMH,self.config.avoid_speed_kmh)
        low_reason=self._dynamic_rollout(path,pose,speed,actual_curvature,
            obstacles,validation_speed_floor_kmh=cap)
        low_context=dict(getattr(self,'_collision_context',{})) if low_reason else {}
        self.dynamic_debug['tracking_reacquisition']=dict(
            active=True,full_speed_rejection=reason,
            full_speed_context=full_context,validated_speed_cap_kmh=cap,
            capped_validation_reason=low_reason,
            capped_validation_context=low_context,
            actual_tracking_limit_m=self.config.tracking_limit_m,
            precision_limit_unchanged=.15,
            committed_path_preserved=True)
        if low_reason:return low_reason,None
        self._collision_context={}
        return '',cap
    def _complete_time_uncertainty_reacquisition(self):
        if not self._time_uncertainty_reacquisition_active:return
        self._time_uncertainty_reacquisition_active=False
        self._time_uncertainty_hold_events.append(dict(
            kind='steering_reacquired',
            source_ns=self._time_uncertainty_hold_source_ns,
            session=self._time_uncertainty_hold_session,
            full_speed_validation=True,
            full_planning_validation=True,
            live_prediction_ready=True,
            precision_limit_unchanged=.15))
        del self._time_uncertainty_hold_events[:-16]
        proof=self.dynamic_debug.setdefault('tracking_reacquisition',{})
        proof.update(active=False,full_speed_rollout_ready=True,
            full_planning_validation_pending=False,
            full_planning_validation_complete=True,
            live_prediction_ready=True)
    def _live_traffic_reacquisition_hold_result(self,path,risk):
        """Stop on a transient post-time-HOLD prediction without blocking.

        The current path remains committed and motion remains closed.  A
        newer source must rerun the unchanged map, obstacle, rollout and
        traffic gates before reacquisition can complete.
        """
        reason='D_LIVE_TRAFFIC_REACQUISITION_HOLD'
        proof=self.dynamic_debug.setdefault('tracking_reacquisition',{})
        proof.update(active=True,full_planning_validation_pending=True,
            live_prediction_ready=False,live_prediction_reason=risk.get('reason'),
            zero_speed_required=True,committed_path_preserved=True,
            precision_limit_unchanged=.15)
        self.dynamic_debug.update(decision=self.state,reason=reason,
            kinematic_time_ready=True,
            kinematic_time_hold=self.time_uncertainty_hold_snapshot())
        result=self._result(path,speed_cap=0.)
        result.update(reason=reason,kinematic_time_hold=True,
            kinematic_time_precision_limit=.15)
        return result
    def _obstacle_safety(self,first,second,obstacles,*,prepared=None):
        original=super()._obstacle_safety
        bounds=getattr(self,'_d_rollout_collision_bounds',None)
        if bounds is None:return original(first,second,obstacles,prepared=prepared)
        return bounds.evaluate(self,first,second,obstacles,prepared,original)
    def _follow(self,reference,groups,pose,kwargs,lead=None,reason='D_TRACK_WARMUP',native_clear=False):
        normal=self.normal_guard.plan(reference,groups,pose,**kwargs)
        self.dynamic_debug['normal_follow_safety']=normal.get('phase_a_normal_safety',{})
        self.dynamic_debug['normal_follow_distance_context']=dict(getattr(self.normal_guard,'_distance_context',{}))
        if normal['blocked']:return self.stop('D_FOLLOW_'+normal['reason'])
        cap=(self.config.avoid_speed_kmh if native_clear else 5.) if lead is None else following_speed_kmh(lead['gap_m'],lead['forward_speed_mps']*3.6,self.config.avoid_speed_kmh)
        current=normal.get('speed_cap_kmh');cap=cap if current is None else min(cap,current)
        self.dynamic_debug.update(decision='FOLLOW',reason=reason,following_speed_kmh=cap)
        self.state='NORMAL';self._last_pose=pose
        result=self._result(reference,speed_cap=cap);result['active']=False
        return result
    def _forward_uncertainty(self,value,memory,pose):
        forward=np.array((math.cos(pose[2]),math.sin(pose[2])))
        for track in value.get('tracks',[]):
            if track.get('motion') not in ('UNKNOWN','MOVING'):continue
            center=track.get('center_xy')
            if center is None or float((np.asarray(center)-np.asarray(pose[:2]))@forward)>=0.:return True
        for record in getattr(memory,'vehicles',{}).values():
            if record.get('motion') not in ('UNKNOWN','MOVING'):continue
            shape=record.get('shape')
            if shape is None or shape.is_empty:return True
            center=shape.centroid
            if float((np.array((center.x,center.y))-np.asarray(pose[:2]))@forward)>=0.:return True
        return False
    def _lead(self,value,reference,pose):
        index=PolylineIndex(reference);ego=index.project(pose[:2]);candidates=[]
        for t in value.get('tracks',[]):
            if not t['usable'] or t['motion']!='MOVING' or t['missed'] or not t.get('road_motion_conditioned',False):continue
            s=index.project(t['center_xy']);point,tangent=sample(reference,max(0.,min(index.lengths[-1],s)))
            delta=np.asarray(t['center_xy'])-np.asarray(point[:2]);lateral=abs(float(delta@np.array((-tangent[1],tangent[0]))))
            gap=s-ego-t['vehicle_length_model_m']/2-self.body.wheelbase_m-self.body.front_overhang_m
            speed=float(np.asarray(t['velocity_xy_mps'])@np.asarray(tangent))
            if gap>0 and lateral<1. and speed>.3:candidates.append(dict(track=t,gap_m=gap,forward_speed_mps=speed))
        return min(candidates,key=lambda x:x['gap_m']) if candidates else None
    def _stationary_time_warmup_lead(self,value,reference,pose):
        """Current-position lead used only while motion time is unproved.

        A forward-moving lead's last current position with zero assumed speed
        is conservative for same-lane braking.  It prevents the D-only clock
        warmup from alternating a 5 km/h blind cap with the normal 20 km/h
        follow command, which otherwise destroys the very continuous Ego
        motion needed to measure the unchanged kinematic-time contract.  Raw
        track velocity is deliberately not consumed, and this result can
        never grant lateral preparation or ENTRY.
        """
        index=PolylineIndex(reference);ego=index.project(pose[:2]);candidates=[]
        for track in value.get('tracks',[]):
            if (not track.get('usable') or track.get('missed') or
                    track.get('motion') not in ('MOVING','UNKNOWN') or
                    not track.get('road_motion_conditioned',False)):
                continue
            center=track.get('center_xy');length=track.get('vehicle_length_model_m')
            if (not isinstance(center,(list,tuple)) or len(center)!=2 or
                    type(length)not in (int,float) or
                    not all(math.isfinite(float(x)) for x in (*center,length)) or
                    length<=0.):
                continue
            station=index.project(center);point,tangent=sample(
                reference,max(0.,min(index.lengths[-1],station)))
            delta=np.asarray(center,dtype=float)-np.asarray(point[:2],dtype=float)
            lateral=abs(float(delta@np.array((-tangent[1],tangent[0]))))
            gap=station-ego-length/2-self.body.wheelbase_m-self.body.front_overhang_m
            if gap>0. and lateral<1.:
                candidates.append(dict(track=track,gap_m=gap,
                    forward_speed_mps=0.))
        return min(candidates,key=lambda row:row['gap_m']) if candidates else None
    def _entry_speed(self):return min(self.config.avoid_speed_kmh,getattr(self,'entry_speed_kmh',18.))
    def _rear_proof(self,pair,pose,value,minimum_ego_speed_kmh=None):
        evidence=self.coverage_provider();stamp=value['source_stamp_ns'];now=time.time_ns()
        sensors=evidence.get('rear_sensors')
        if sensors is None:
            sensors=[dict(ray=evidence.get('ray'),ego_source_pose=evidence.get('ego_source_pose'),offset_x_m=1.19,offset_y_m=0.,minimum_belt_z=-.9,maximum_belt_z=-.4,name='original_main_lidar')]
        if evidence.get('auxiliary_ready') is False:return dict(proven=False,reason='D_AUXILIARY_REAR_SENSOR_UNPROVEN')
        sensors=[r for r in sensors if r.get('ray') is not None and r.get('ego_source_pose') is not None and abs(r['ray'].source_ns-stamp)<=200_000_000 and -.05<=(now-r['ray'].source_ns)/1e9<=.6]
        if not sensors:return dict(proven=False,reason='D_RAW_REAR_PAIR_UNAVAILABLE')
        station=pair.original_index.project(pose[:2]);p,tangent=sample(pair.original,station);adj=pair.adjacent_index.project(p[:2]);target=sample(pair.adjacent,adj)[0]
        # Posted-speed D ODD; F must select its own rear-speed bound.
        ego=self.config.avoid_speed_kmh/3.6 if minimum_ego_speed_kmh is None else min(self.config.avoid_speed_kmh,minimum_ego_speed_kmh)/3.6
        if ego<1.:return dict(proven=False,reason='D_REAR_SLOW_EGO_DURATION_UNPROVEN')
        ego=min(ego,self._entry_speed()/3.6)
        max_rear=30./3.6;duration=(PREPARED_APPROACH_M+transition_length(pair,pose,self.config.avoid_speed_kmh))/ego
        rear=math.ceil(max(12.,(max_rear-ego)*duration+12.)/2)*2;rows=[]
        for distance in np.arange(2.,rear+1.,2.):
            at=adj-distance
            if at<0:
                # Ray checks remain valid in sensor coordinates; native lane
                # existence behind its start is separately unproved.
                center=np.asarray(target[:2])-distance*np.asarray(tangent)
            else:center=np.asarray(sample(pair.adjacent,at)[0][:2])
            road=getattr(self.network,'road_corridor',None)
            if road is None or not road.covers(rectangle(center,math.atan2(tangent[1],tangent[0]),4.93,self.body.width_m)):
                return dict(proven=False,reason='D_REAR_SURVEYED_ROAD_UNPROVEN')
            for offset in (-self.body.width_m/2,0.,self.body.width_m/2):
                xy=center+offset*np.array((-tangent[1],tangent[0]));proof=[]
                for row in sensors:
                    epoch=row['ego_source_pose'];c=math.cos(epoch[2]);s=math.sin(epoch[2]);delta=xy-np.asarray(epoch[:2])
                    sensor=(delta[0]*c+delta[1]*s-row['offset_x_m'],-delta[0]*s+delta[1]*c-row['offset_y_m'])
                    hit=row['ray'].support(sensor,now_ns=now,minimum_belt_z=row['minimum_belt_z'],maximum_belt_z=row['maximum_belt_z']);hit['sensor']=row['name'];proof.append(hit)
                rows.append(dict(proven=any(x['proven'] for x in proof),sensors=proof))
        return dict(proven=bool(rows) and all(x['proven'] for x in rows),rear_distance_m=rear,targets=len(rows),supported=sum(x['proven'] for x in rows),unproven=sum(not x['proven'] for x in rows),sensor_names=[r['name'] for r in sensors],maximum_rear_speed_kmh=30.,assumption='D_POSTED_SPEED_LANE_KEEPING_TRAFFIC')
    def _build_entry(self,reference,groups,pose,lead,value,kwargs,geometry_only=False):
        self._refresh_normal_bank(kwargs);snapshot=self._lane_snapshot;checks=[];self.dynamic_debug['candidates']=checks
        if snapshot is None:return False
        source_stamp=value.get('source_stamp_ns')
        parallel_age=.6
        if isinstance(source_stamp,int) and not isinstance(source_stamp,bool):
            measured_age=(time.time_ns()-source_stamp)/1e9
            if -.05<=measured_age<=.6:parallel_age=max(0.,measured_age)
        jobs=[(option,offset,None) for option in sorted(
            snapshot.options,key=lambda option:option.hops)
            for offset in sorted(self.lane_clearance_offsets_m,reverse=True)]
        if geometry_only and getattr(self,'independent_warmup_geometry',False):
            # This transient value changes calculation order only.  It is not
            # retained as a clearance certificate: the owner still reruns the
            # unchanged .7/.4 m, freshness, rear and timed-traffic gates on
            # the current source before ENTRY.
            ranked=[]
            from .native_section import first_native_section
            for ordinal,(option,offset,_) in enumerate(jobs):
                hint=None
                if option.hops==1 and option.pair is not None and not option.exit_reason:
                    try:
                        native=first_native_section(option.pair,self.network)
                        candidate=clearance_pair(native,offset,
                            maximum_offset_m=getattr(
                                self,'maximum_clearance_offset_m',.6))
                        hint=parallel_clearance(
                            candidate,lead['track'],self.body,parallel_age)
                    except (KeyError,TypeError,ValueError,ShapelyError):
                        hint=None
                gap=(hint.get('minimum_gap_m') if isinstance(hint,dict)
                     else None)
                score=(float(gap) if isinstance(
                    gap,(int,float,np.integer,np.floating))
                    and not isinstance(gap,(bool,np.bool_))
                    and math.isfinite(float(gap)) else -math.inf)
                proven=isinstance(hint,dict) and hint.get('proven') is True
                selection_ready=False
                if isinstance(hint,dict):
                    # An explicit owner result may carry candidate-specific
                    # repeatability reserve.  The legacy score fallback is
                    # only for old/test providers that omit selection_ready;
                    # it must never override an explicit False.
                    if 'selection_ready' in hint:
                        selection_ready=hint.get('selection_ready') is True
                    else:
                        selection_ready=(score>=float(
                            hint.get('selection_required_gap_m',.85)))
                ranked.append((option,offset,hint,score,ordinal,proven,
                    selection_ready))
            # Prefer the smallest candidate that also carries the repeated-
            # view reserve.  A merely .7 m-proven smaller candidate cannot
            # displace it: r10 showed that its remaining gap can be consumed
            # while drawing alongside. Hints only order immutable geometry;
            # the owner repeats the current proof below before ENTRY.
            jobs=[(option,offset,hint) for option,offset,hint,_,_,_,_ in sorted(
                ranked,key=lambda row:((0,row[1],-row[3],row[4]) if row[6]
                    else ((1,row[1],-row[3],row[4]) if row[5]
                    else (2,-row[3],row[4],row[4]))))]
        for option,offset,priority_hint in jobs:
            if option.hops!=1 or option.pair is None or option.exit_reason:continue
            check=dict(lane=option.lane_id,clearance_offset_m=offset);checks.append(check)
            if priority_hint is not None:
                check['parallel_clearance_priority_only']=priority_hint
                check['parallel_clearance_priority_grants_no_permission']=True
            if reverse_crossing_reason(self.network,option.crossings):check['rejected']='D_RETURN_PERMISSION';continue
            from .native_section import first_native_section
            try:native=first_native_section(option.pair,self.network)
            except ValueError as error:
                check['rejected']=str(error);continue
            check['native_section']=dict(original_pair_length_m=option.pair.length,
                used_pair_length_m=native.length,used_native_ids=native.ids,
                later_sections_grant_no_lateral_permission=True)
            pair=clearance_pair(native,offset,maximum_offset_m=getattr(self,'maximum_clearance_offset_m',.6))
            if getattr(self,'native_global_handoff_m',0.)>0.:
                from .native_handoff import with_native_handoff
                try:pair=with_native_handoff(pair,kwargs.get('global_reference',reference),self.native_global_handoff_m)
                except ValueError as error:
                    check['rejected']=str(error);continue
            if geometry_only and getattr(self,'independent_warmup_geometry',False):
                # Immutable map preparation grants no traffic permission. A
                # transient forecast must not invalidate reusable geometry;
                # the owner proves the SAME reservation on its current input.
                check['parallel_clearance_deferred_to_owner']=True
            else:
                parallel=parallel_clearance(pair,lead['track'],self.body,parallel_age);check['parallel_reservation']=parallel
                if not parallel['proven']:check['rejected']='D_PARALLEL_CLEARANCE_RESERVATION_UNPROVEN';continue
                if not parallel['selection_ready']:check['rejected']='D_PARALLEL_SELECTION_RESERVE_UNPROVEN';continue
            if not geometry_only:
                rear=self._rear_proof(pair,pose,value,kwargs['speed_kmh']);check['rear']=rear
                if not rear['proven']:check['rejected']='D_REAR_UNPROVEN';continue
            else:check['rear_permission_not_evaluated']=True
            measured_speed=min(kwargs['speed_kmh'],self.config.avoid_speed_kmh)
            entry_speed_kmh=self._entry_speed()
            independent_geometry=geometry_only and getattr(self,'independent_warmup_geometry',False)
            approach_m=getattr(self,'approach_distance_m',APPROACH_M)
            if independent_geometry and measured_speed>=entry_speed_kmh:
                # Preserve usable native approach while the isolated worker
                # computes.  This geometry is nonexecutable until the owner
                # repeats every live gate, including the conservative rear
                # exposure above and the unchanged 2.5 m remaining approach.
                # The owner still requires 2.5 m of approach and live clearance.
                approach_m=PREPARED_APPROACH_M
            try:m=maneuver(pair,pose,kwargs['actual_curvature'],self.config.avoid_speed_kmh,lead['track'],self.body,minimum_handoff_tail_m=self._rollout_distance(self.config.avoid_speed_kmh)+3.,initial_speed_kmh=kwargs['speed_kmh'],entry_speed_kmh=entry_speed_kmh,approach_m=approach_m,geometry_only=independent_geometry)
            except ValueError as error:
                check['rejected']=str(error);check['infeasible_context']=getattr(error,'context',{});continue
            m['lane_clearance_offset_m']=offset
            # No mandatory route node may be skipped before this native return.
            ids=[a for a,b in pair.ids];ends=pair.section_ends
            if any(m['entry_end_s']<end<m['return_end_s'] for end in ends[:-1]):check['rejected']='D_INTERMEDIATE_MISSION_NODE';continue
            self.pair=pair;self._road_area=getattr(self.network,'road_corridor',None)
            self.selected=LatticeCandidate(pair.side,m['points'],m['entry_end_s'],m['return_start_s'],m['return_end_s'],m['transition_m'],0.,{},entry_path=m['entry'],return_path=m['back'],kinematic_points=m['points'],complete_return=True)
            self._boundary_check_mode='avoidance';self._observation_curvature_limit=None;self._min_clearance=math.inf
            # Moving vehicles occupy time-indexed space, not their present
            # position along the entire future return path. Geometry workers
            # grant no permission; the owner rechecks measured raw body safety,
            # fixed occupancy, PP rollout and timed traffic before admission.
            safe_raw=tuple(self._inflate(p,self.config.observation_padding_m) for p in future_fixed_pieces(obstacle_polygons(groups),value,now_ns=value['published_ns']))
            static=tuple(tuple(part.exterior.coords)[:-1] for record in self.normal_guard.occupancy.static.tracks for part in collision_parts(record['shape']) if part.geom_type=='Polygon')
            # Native HOLD/handoff polylines are PP references (as in the
            # preserved native-reference contract), not wheel trajectories.
            # All swept map/body/solid checks still cover the complete path.
            # Every generated C2 primitive separately retains the original
            # curvature and lateral-acceleration limits; live PP remains gated.
            reason=self._path_safety(m['points'],safe_raw+static,self.config.avoid_speed_kmh,native_reference=True)
            if not reason:
                for section in ('approach','entry','back'):
                    reason=self._path_safety(m[section],(),self.config.avoid_speed_kmh,geometry_check=False)
                    if reason:check['rejected_primitive']=section;break
            if not reason and not geometry_only:
                self._install_path_corridor(m['points'])
            if not reason:reason=self._dynamic_rollout(m['points'],pose,self.config.avoid_speed_kmh,kwargs['actual_curvature'],safe_raw)
            if not reason and hasattr(pair,'native_handoff_reference'):
                from edgenode_planning.lane_geometry import curvature_at
                point,tangent=sample(pair.original,m['return_end_s'])
                handoff_pose=(*point[:2],math.atan2(tangent[1],tangent[0]))
                reason=self._dynamic_rollout(m['points'],handoff_pose,self.config.avoid_speed_kmh,
                    curvature_at(pair.original,m['return_end_s']),safe_raw)
                check['native_handoff_controller_proof']=dict(ready=not reason,reason=reason,
                    all_original_gates_retained=True,no_current_motion_permission=True)
            if reason:check['rejected']=reason;self.selected=None;self.pair=None;self._road_area=None;self._d_path_corridor=None;continue
            if not geometry_only:
                risk=assess(m['points'],pose,max(kwargs['speed_kmh'],self.config.avoid_speed_kmh),[t for t in value['tracks'] if t.get('lane') is not None and t.get('heading_rad') is not None],self.body,now_ns=time.time_ns(),source_ns=value['source_stamp_ns'],minimum_speed_kmh=measured_speed,margin_m=self.config.obstacle_margin_m+self.config.tracking_limit_m)
                check['timed_prediction']=risk
                if not risk['ready']:check['rejected']=risk['reason'];self.selected=None;self.pair=None;self._road_area=None;self._d_path_corridor=None;continue
            else:check['timed_permission_not_evaluated']=True
            self.dynamic=dict(m,lead_id=lead['track']['id'],tracker_session=value['tracker_session_id'],original_ids=ids)
            self._original=pair.original;setattr(self,pair.side+'_lane',pair.adjacent);self.state='AVOID_ENTRY';self.reason='';self.entry_commits+=1;self.dynamic_pose=pose
            self.dynamic_debug.update(decision='ENTRY',plan={k:v for k,v in m.items() if k not in ['points','approach','entry','hold','back']},nominal_completion_is_not_live_permission=True)
            return True
        return False
    def _clear_proposed_selection(self):
        self.selected=None;self.pair=None;self._road_area=None;self._boundary_check_mode='diagnostic';self._d_path_corridor=None
    def _optional_source_budget(self,value,reserve_s):
        # Optional lateral work may yield, never publish a new command, when
        # the ORIGINAL source cannot cover the next measured work segment.
        # This preserves .5s admission and .6s safety; no clock is renewed.
        if (time.time_ns()-value['source_stamp_ns'])/1e9+reserve_s>.5:
            self._clear_proposed_selection()
            raise PlanningTransactionDeferred('D_OPTIONAL_NEXT_STAGE_SOURCE_BUDGET')
    def _admit_proposal(self,proposal,reference,groups,pose,lead,value,kwargs):
        if proposal['generation']!=self._proposal_generation or proposal['current_link']!=kwargs.get('current_link_id') or proposal['tracker_session']!=value['tracker_session_id'] or proposal['lead_id']!=lead['track']['id']:return False
        d=proposal['dynamic']
        if not proposal['accepted_geometry'] or d is None:return False
        index=PolylineIndex(d['points']);station=index.project(pose[:2]);nearest=sample(d['points'],max(0.,min(index.lengths[-1],station)),index.lengths)
        native_station=proposal['pair'].original_index.project(pose[:2])
        if d['approach_end_s']-native_station<2.5:
            self.dynamic_debug['proposal_rejected']='D_PREPARED_APPROACH_CONSUMED';return False
        if proposal.get('parallel_clearance_deferred_to_owner',False):
            source_stamp=value.get('source_stamp_ns')
            measured_age=((time.time_ns()-source_stamp)/1e9
                if isinstance(source_stamp,int) and not isinstance(source_stamp,bool)
                else .6)
            if not -.05<=measured_age<=.6:
                self.dynamic_debug['proposal_rejected']='D_TRAFFIC_SOURCE_STALE';return False
            parallel=parallel_clearance(proposal['pair'],lead['track'],self.body,
                max(0.,measured_age))
            self.dynamic_debug['current_parallel_reservation']=parallel
            if not parallel['proven']:
                self.dynamic_debug['proposal_rejected']='D_CURRENT_PARALLEL_CLEARANCE_UNPROVEN';return False
            if not parallel['selection_ready']:
                self.dynamic_debug['proposal_rejected']='D_CURRENT_PARALLEL_SELECTION_RESERVE_UNPROVEN';return False
        if getattr(self,'independent_warmup_geometry',False):
            from .completion_space import current_completion_space
            feasibility=current_completion_space(d,proposal['pair'],pose,lead['track'],self.body,
                kwargs['speed_kmh'],self.config.avoid_speed_kmh,self._entry_speed())
            self.dynamic_debug['current_completion_space']=feasibility
            if not feasibility['proven']:
                self.dynamic_debug['proposal_rejected']=feasibility['reason'];return False
        if math.dist(pose[:2],nearest[0][:2])>self.config.tracking_limit_m:
            self.dynamic_debug['proposal_rejected']='D_PREPARED_GEOMETRY_TRACKING_UNPROVEN';return False
        pair=proposal['pair']
        started=time.perf_counter();timing={};mark=started
        rear=self._rear_proof(pair,pose,value,kwargs['speed_kmh']);self.dynamic_debug['latest_rear']=rear
        timing['rear_ms']=(time.perf_counter()-mark)*1000;mark=time.perf_counter();self.dynamic_debug['admission_timing_ms']=timing
        if not rear['proven']:
            self.dynamic_debug['proposal_rejected']='D_CURRENT_REAR_COVERAGE_UNPROVEN'
            return False
        self._optional_source_budget(value,.16)
        self.selected=proposal['selected'];self.pair=pair;self._road_area=getattr(self.network,'road_corridor',None);self._boundary_check_mode='avoidance';self._observation_curvature_limit=None;self._min_clearance=math.inf
        if proposal['owner_map_context']!=self._map_identity() or proposal['config']!=self.config or proposal['body']!=self.body:
            self._clear_proposed_selection();return False
        context=self._geometry_context()
        self._map_sweep_cache.update(((context,first,second),result) for first,second,result in proposal['map_proofs'])
        self._fixed_sweep_cache.update(proposal['fixed_sweeps'])
        timing['map_proof_adoption_ms']=(time.perf_counter()-mark)*1000;mark=time.perf_counter()
        window=control_local_path(d['points'],pose,max(20.,kwargs['speed_kmh']/3.6*3.))
        # Prepared GEOS/map objects remain in ONE owner thread. The separate
        # geometry worker owns its process-local copies; no map is queried by
        # the old NORMAL/PP ThreadPool concurrently after D62's native crash.
        normal=self.normal_guard.plan(window,groups,pose,**kwargs)
        timing['normal_ms']=(time.perf_counter()-mark)*1000;mark=time.perf_counter()
        if normal['blocked']:
            self._clear_proposed_selection();self.stop('D_ADMISSION_'+normal['reason']);return False
        self._optional_source_budget(value,.12)
        all_raw=tuple(self._inflate(p,self.config.observation_padding_m) for p in obstacle_polygons(groups))
        measured_reason=self._body_safety(pose,pose,all_raw)
        if measured_reason:
            self.dynamic_debug['proposal_rejected']='D_MEASURED_'+measured_reason;self._clear_proposed_selection();return False
        raw=tuple(self._inflate(p,self.config.observation_padding_m) for p in future_fixed_pieces(obstacle_polygons(groups),value,now_ns=time.time_ns()))
        static=tuple(tuple(part.exterior.coords)[:-1] for record in self.normal_guard.occupancy.static.tracks for part in collision_parts(record['shape']) if part.geom_type=='Polygon')
        speed=max(kwargs['speed_kmh'],self.config.avoid_speed_kmh)
        reason=self._path_safety(d['points'],raw+static,speed,native_reference=True)
        timing['path_ms']=(time.perf_counter()-mark)*1000;mark=time.perf_counter()
        self._optional_source_budget(value,.085)
        if not reason:
            self._install_path_corridor(d['points'])
            reason=self._dynamic_rollout(d['points'],pose,speed,kwargs['actual_curvature'],raw)
        timing['rollout_ms']=(time.perf_counter()-mark)*1000;mark=time.perf_counter()
        self._optional_source_budget(value,.025)
        if reason:
            self.dynamic_debug['proposal_rejected']=reason;self._clear_proposed_selection();return False
        prediction_tracks=[t for t in value['tracks'] if t.get('lane') is not None and t.get('heading_rad') is not None]
        prediction_options=dict(now_ns=time.time_ns(),source_ns=value['source_stamp_ns'],minimum_speed_kmh=min(kwargs['speed_kmh'],self._entry_speed()),horizon_s=2.3,margin_m=self.config.obstacle_margin_m+self.config.tracking_limit_m)
        risk=assess(d['points'],pose,speed,prediction_tracks,self.body,**prediction_options)
        self.dynamic_debug['latest_admission_prediction']=risk
        timing['timed_ms']=(time.perf_counter()-mark)*1000;timing['total_ms']=(time.perf_counter()-started)*1000
        observer=getattr(self,'admission_prediction_observer',None)
        if observer is not None:observer(d['points'],pose,speed,prediction_tracks,self.body,prediction_options,risk)
        if reason or not risk['ready'] or (time.time_ns()-value['source_stamp_ns'])/1e9>.5:
            self.dynamic_debug['proposal_rejected']=reason or (risk['reason'] if not risk['ready'] else 'D_ADMISSION_SOURCE_AGE_MARGIN')
            self._clear_proposed_selection();return False
        self.dynamic=d;self.state='AVOID_ENTRY';self.reason='';self.entry_commits+=1;self.dynamic_pose=pose;self._last_pose=pose
        self._original=self.pair.original;setattr(self,self.pair.side+'_lane',self.pair.adjacent)
        self.dynamic_debug.update(decision='ENTRY',geometry_prepared_off_callback=True,latest_observations_revalidated=True,plan={k:v for k,v in d.items() if k not in ('points','approach','entry','hold','back')},nominal_completion_is_not_live_permission=True)
        return True
    def _map_identity(self):
        return (self.network,getattr(self.network,'boundaries',None),getattr(self.network,'road_corridor',None),self.config,self.body)
    def _try_entry(self,reference,groups,pose,lead,value,kwargs):
        if not self.lateral_admission_allowed:
            self.dynamic_debug['lateral_admission_deferred_for_safe_follow']=True
            if value is not None and lead is not None:
                if getattr(self,'refresh_prepared_geometry_during_follow',False):
                    # Geometry can expire while optional admission is deferred.
                    # Apply the existing identity/remaining-distance checks;
                    # every live admission gate still runs after this branch.
                    self._prepare_during_warmup(reference,groups,pose,lead,value,kwargs)
                    self.dynamic_debug['follow_geometry_grants_no_permission']=True
                else:
                    self._refresh_normal_bank(kwargs)
                    self._prepare_proposal_if_idle(reference,groups,pose,lead,value,kwargs)
            return False
        self._refresh_normal_bank(kwargs)
        pending=self._proposal_future
        if pending is not None and pending.done():
            proposal=pending.result();proposal['owner_map_context']=self._proposal_map_context;self._proposal_future=None
            self.dynamic_debug['prepared_geometry_checks']=proposal['checks']
            try:
                if self._admit_proposal(proposal,reference,groups,pose,lead,value,kwargs):return True
            except PlanningTransactionDeferred:
                # Immutable geometry grants no permission. Reuse it only by
                # re-running ALL owner admission gates on a new source/pose.
                self._proposal_future=pending
                self.dynamic_debug['prepared_geometry_retained_for_fresh_revalidation']=True
                raise
            if self.state=='BLOCKED':return False
            if self.dynamic_debug.get('proposal_rejected')=='D_CURRENT_PARALLEL_CLEARANCE_UNPROVEN':
                self._proposal_future=pending
                self.dynamic_debug['prepared_geometry_retained_for_current_parallel_proof']=True
                return False
            if self.dynamic_debug.get('proposal_rejected')=='D_CURRENT_PARALLEL_SELECTION_RESERVE_UNPROVEN':
                self._proposal_future=pending
                self.dynamic_debug['prepared_geometry_retained_for_current_parallel_selection_reserve']=True
                return False
            if self.dynamic_debug.get('proposal_rejected')=='D_FRESH_PASSING_SPACE_UNPROVEN':
                self._proposal_future=pending
                self.dynamic_debug['prepared_geometry_retained_for_current_kinematic_proof']=True
                return False
            if self.dynamic_debug.get('proposal_rejected')=='D_CURRENT_REAR_COVERAGE_UNPROVEN':
                # Rear occupancy is live evidence. Keep the nonexecutable
                # geometry and rerun all admission gates on the next frame.
                self._proposal_future=pending
                self.dynamic_debug['prepared_geometry_retained_for_current_rear_proof']=True
                return False
            if self.dynamic_debug.get('proposal_rejected')=='D_ADMISSION_SOURCE_AGE_MARGIN' or (value is not None and (time.time_ns()-value['source_stamp_ns'])/1e9>.5):
                self._proposal_future=pending
                self.dynamic_debug['prepared_geometry_retained_for_fresh_revalidation']=True
                raise PlanningTransactionDeferred('D_ADMISSION_SOURCE_AGE_MARGIN_NO_SECOND_FOLLOW_COMPUTATION')
        self._prepare_proposal_if_idle(reference,groups,pose,lead,value,kwargs)
        return False
    def _prepare_proposal_if_idle(self,reference,groups,pose,lead,value,kwargs):
        # Preparation owns process-local geometry and grants no permission.
        # Safe following must not prevent future geometry from being ready.
        if self._proposal_future is None and self._lane_snapshot is not None:
            records=tuple(dict(v) for v in self.normal_guard.occupancy.static.tracks)
            self._proposal_map_context=self._map_identity()
            # Node-bound asynchronous search helpers are not geometry inputs.
            arguments={k:v for k,v in kwargs.items() if k not in ('entry_search','return_search')}
            self._proposal_future=self._proposal_executor.submit(prepare_current,self._lane_snapshot,self.config,records,reference,groups,pose,lead,value,arguments,self._proposal_generation)
        self.dynamic_debug['geometry_preparation_pending']=self._proposal_future is not None
    def _prepare_during_warmup(self,reference,groups,pose,lead,value,kwargs):
        self._refresh_normal_bank(kwargs)
        pending=self._proposal_future
        if pending is not None and pending.done():
            proposal=pending.result();plan=proposal.get('dynamic');pair=proposal.get('pair')
            keep=(proposal.get('accepted_geometry') and plan is not None and pair is not None
                and proposal.get('generation')==self._proposal_generation
                and proposal.get('tracker_session')==value['tracker_session_id']
                and proposal.get('lead_id')==lead['track']['id']
                and plan['approach_end_s']-pair.original_index.project(pose[:2])>=2.5)
            if not keep:self._proposal_future=None
        self._prepare_proposal_if_idle(reference,groups,pose,lead,value,kwargs)
        self.dynamic_debug['warmup_geometry_grants_no_permission']=True
    def plan(self,reference,groups,pose,*,route_waypoints=(),**kwargs):
        try:return self._plan(reference,groups,pose,route_waypoints=route_waypoints,**kwargs)
        except Exception:
            import traceback
            traceback.print_exc()
            raise
    def _plan(self,reference,groups,pose,*,route_waypoints=(),**kwargs):
        if self.state=='BLOCKED':return self._result()
        if getattr(self,'input_admitter',None) is not None:self.input_admitter()
        coverage=self.coverage_provider()
        if coverage.get('fixed_sensor_faults'):return self.stop('D_FIXED_SENSOR_INSTALLATION_CONTRACT_FAILED')
        if self.dynamic is not None and coverage.get('auxiliary_ready') is False:
            self.dynamic_debug=dict(getattr(self,'dynamic_debug',{}))
            self.dynamic_debug['auxiliary_failure']={k:v for k,v in coverage.items() if k not in ('rear_sensors','auxiliary_groups')}|dict(now_ns=time.time_ns(),sensor_sources=[(row['name'],row['ray'].source_ns) for row in coverage.get('rear_sensors',[])])
            return self.stop('D_AUXILIARY_REAR_SENSOR_STALE')
        groups=tuple(groups)+tuple(coverage.get('auxiliary_groups',[]))
        rear_sources=[dict(name=row['name'],source_ns=row['ray'].source_ns,sha256=row.get('ray_content_sha256')) for row in coverage.get('rear_sensors',[])]
        value=self.traffic_provider();now=time.time_ns();source=value.get('source_stamp_ns');age=(now-source)/1e9 if type(source)is int else math.inf
        valid=bool(value.get('ready') and -.05<=age<=.6 and kwargs.get('observation_valid',False))
        if not valid:
            self.dynamic_debug=dict(decision='WAIT_TRACKING_SOURCE',source_age_s=age if math.isfinite(age) else None)
            path=self.dynamic['points'] if self.dynamic is not None else reference
            result=self._result(path,speed_cap=0.);result['active']=self.dynamic is not None;return result
        if self.dynamic is not None:self.dynamic_debug['admitted_rear_sources']=rear_sources
        # A missing/expired moving track is uncertainty, never a static target.
        # Phase E additionally prevents a one-frame far-face fragment of one
        # already stable static vehicle from cancelling B's static maneuver.
        # The association grants no free space: all original LiDAR polygons
        # continue through the unchanged static collision validation.
        tracks=value.get('tracks',[])
        fragment_partition=stationary_fragment_partition(tracks,
            phase_e_fragment_bridge=self.stationary_body_envelope_enabled)
        continuity_unknown=self._stationary_continuity(
            value,tracks,set(fragment_partition['stable_ids']))
        if continuity_unknown:
            continuity_ids={row['id'] for row in continuity_unknown}
            fragment_partition=dict(fragment_partition,
                continuity_unknown=continuity_unknown,
                unresolved_unknown=[row for row in fragment_partition['unresolved_unknown']
                    if row['id'] not in continuity_ids])
        current_moving=any(t.get('motion')=='MOVING' for t in tracks)
        current_unknown=bool(fragment_partition['unresolved_unknown'])
        traffic_risk=current_moving or current_unknown
        memory=getattr(getattr(self,'normal_guard',None),'occupancy',None)
        retained_values=getattr(memory,'vehicles',{}).values()
        retained_moving=any(v.get('motion')=='MOVING' for v in retained_values)
        retained_values=getattr(memory,'vehicles',{}).values()
        retained_unknown=any(v.get('motion')=='UNKNOWN' for v in retained_values)
        stable_static_dispatch=bool(fragment_partition['stable_ids'] or
            fragment_partition['recent_missed_static_owner_ids'] or
            fragment_partition['stationary_hypothesis_ids'] or
            continuity_unknown) and not traffic_risk
        if self.stationary_body_envelope_enabled and stable_static_dispatch:
            admitted_ids=(set(fragment_partition['stable_ids'])|
                set(fragment_partition['recent_missed_static_owner_ids'])|
                set(fragment_partition['stationary_hypothesis_ids'])|
                {row['id'] for row in continuity_unknown})
            envelopes=stationary_body_envelopes(tracks,admitted_ids)
            if envelopes:
                groups=groups+tuple(row['polygon'] for row in envelopes)
                fragment_partition=dict(fragment_partition,
                    conservative_body_envelope_ids=[row['id'] for row in envelopes],
                    body_envelope_support_tolerance_m=.6,
                    raw_obstacle_geometry_preserved=True)
        retained_mover=(retained_moving or
            (retained_unknown and not stable_static_dispatch))
        if fragment_partition['shadowed_unknown'] or continuity_unknown:
            self.dynamic_debug=dict(getattr(self,'dynamic_debug',{}))
            self.dynamic_debug['stationary_fragment_dispatch']=fragment_partition
        if self.dynamic is None and self.state!='NORMAL':
            if not (traffic_risk or retained_mover):
                return super().plan(reference,groups,pose,route_waypoints=route_waypoints,**kwargs)
            if self.state!='DETECT':return self.stop('D_TRAFFIC_DURING_COMMITTED_STATIC_MANEUVER')
            # Cancel only uncommitted static search; retain the normal guard,
            # its exact static history and last observed vehicle solids.
            completed=self.dynamic_completed;LaneCandidatePlanner.reset(self);self.dynamic_completed=completed
        if getattr(self,'reported_time_enabled',False) and (traffic_risk or retained_mover or self.dynamic is not None):
            from .reported_time import reported_time_view
            converted=reported_time_view(value)
            if converted is None:
                if self.dynamic is not None:
                    reason='D_KINEMATIC_TIME_UNPROVEN_DURING_MANEUVER'
                    self.begin_time_uncertainty_hold(reason,value.get('source_stamp_ns'),
                        value.get('tracker_session_id'))
                    return self._time_uncertainty_hold_result(reason)
                self.dynamic_debug=dict(kinematic_time_ready=False)
                lead=(self._stationary_time_warmup_lead(value,reference,pose)
                      if kwargs.get('motion_authorized',False) else None)
                if lead is not None:
                    self.dynamic_debug['time_warmup_longitudinal_proof']=dict(
                        basis='CURRENT_POSITION_STATIONARY_LEAD_BRAKING_V1',
                        lead_id=lead['track'].get('id'),gap_m=lead['gap_m'],
                        assumed_lead_speed_kmh=0.,raw_velocity_not_used=True,
                        current_source_only=True,lateral_permission=False,
                        entry_permission=False)
                return self._follow(reference,groups,pose,kwargs,lead,
                    reason='D_KINEMATIC_TIME_WARMUP')
            value=select_basis(converted,getattr(self,'prediction_time_basis',SOURCE_CLOCK))
            if self.dynamic is not None and self._time_uncertainty_hold_active:
                return self._time_uncertainty_hold_result(
                    'D_KINEMATIC_TIME_RECOVERY_VALIDATION')
        lead=self._lead(value,reference,pose)
        if self.dynamic is None and not kwargs.get('motion_authorized',False):
            self._refresh_normal_bank(kwargs)
            return self._follow(reference,groups,pose,kwargs,lead,'D_DISARMED_NO_LATERAL_PREPARATION')
        if self.dynamic is None:
            if lead is None:
                if traffic_risk or retained_mover:
                    ahead=self._forward_uncertainty(value,memory,pose)
                    return self._follow(reference,groups,pose,kwargs,reason='D_MOVING_OR_UNKNOWN_OBSERVATION_UNCERTAIN' if ahead else 'D_TRAFFIC_BEHIND_KEEP_NATIVE',native_clear=not ahead)
                return super().plan(reference,groups,pose,route_waypoints=route_waypoints,**kwargs)
            self.dynamic_debug=dict(lead_id=lead['track']['id'],gap_m=lead['gap_m'],lead_speed_kmh=lead['forward_speed_mps']*3.6,relative_speed_mps=kwargs['speed_kmh']/3.6-lead['forward_speed_mps'])
            if not kwargs.get('motion_authorized',False):return self._follow(reference,groups,pose,kwargs,lead,'D_DRIVE_DISABLED')
            if lead['track']['frames']<25 or lead['track'].get('motion_sigma_mps',1.)>.3:
                if getattr(self,'independent_warmup_geometry',False):
                    self._prepare_during_warmup(reference,groups,pose,lead,value,kwargs)
                return self._follow(reference,groups,pose,kwargs,lead,'D_VELOCITY_WARMUP')
            if not self._try_entry(reference,groups,pose,lead,value,kwargs):
                if self.state=='BLOCKED':return self._result()
                return self._follow(reference,groups,pose,kwargs,lead,'D_PASSING_UNPROVEN')
            self.dynamic_debug['admitted_rear_sources']=rear_sources
            return self._result(self.dynamic['points'],speed_cap=self._entry_speed()) # Admission already checked every live gate at this pose.
        d=self.dynamic
        if value['tracker_session_id']!=d['tracker_session']:return self.stop('D_TRACKER_SESSION_CHANGED')
        target=next((t for t in value['tracks'] if t['id']==d['lead_id'] and t['usable']),None)
        if target is None or target['missed']:return self.stop('D_LEAD_TRACK_UNAVAILABLE')
        observed=obstacle_polygons(groups)
        raw=tuple(self._inflate(p,self.config.observation_padding_m) for p in observed);self._detected_count=len(raw);self._last_pose=pose;self._min_clearance=math.inf
        reason=self._body_safety(self.dynamic_pose or pose,pose,raw);self.dynamic_pose=pose
        if reason:return self.stop('D_MEASURED_'+reason)
        raw=tuple(self._inflate(p,self.config.observation_padding_m) for p in future_fixed_pieces(observed,value,now_ns=now))
        station=self.pair.original_index.project(pose[:2]);self._last_progress=station
        if self.state=='AVOID_ENTRY' and station>=d['entry_end_s']-.4:self.state='AVOID_HOLD'
        if self.state=='AVOID_HOLD' and station>=d['return_start_s']-.5:
            proof=return_clearance(self.pair.original_index,station,self.body,target,time.time_ns())
            self.dynamic_debug['return_gap_proof']=proof;gap=proof.get('conservative_gap_m')
            self.dynamic_debug['actual_estimated_front_gap_m']=gap
            if not proof['ready'] or gap<d['required_return_gap_m']:return self.stop('D_RETURN_FRONT_GAP_UNPROVEN')
            self.state='RETURN';self.return_commits+=1
        path=d['points'];index=polyline_index(path);progress=index.project(pose[:2]);row=sample(path,max(0.,min(index.lengths[-1],progress)))
        if math.dist(pose[:2],row[0][:2])>self.config.tracking_limit_m:return self.stop('D_TRACKING_ERROR')
        window=control_local_path(path,pose,max(20.,kwargs['speed_kmh']/3.6*3.))
        mark=time.perf_counter();timing={};self.dynamic_debug['live_validation_timing_ms']=timing
        # ``observed`` was validated from these exact raw groups above.  The
        # preserved NORMAL safety function consumes the same tuple without
        # rebuilding every convex hull; all memory/body/path/visibility gates
        # still execute in their original order in this owner thread.
        retained=self.normal_guard.plan(
            window,prepared_obstacle_groups(observed),pose,**kwargs)
        self.dynamic_debug['retained_normal_safety']=retained.get('phase_a_normal_safety',{})
        timing['retained_normal_ms']=(time.perf_counter()-mark)*1000;mark=time.perf_counter()
        if retained['blocked']:return self.stop('D_RETAINED_'+retained['reason'])
        reason=self._path_safety(window,raw,kwargs['speed_kmh'],native_reference=True)
        timing['path_ms']=(time.perf_counter()-mark)*1000;mark=time.perf_counter()
        reacquisition_cap=None
        if not reason:
            time_evidence=value.get('kinematic_time') or {}
            force_reacquisition_cap=bool(
                self._time_uncertainty_reacquisition_active and
                (time_evidence.get('low_speed_continuation') is not None or
                 kwargs['speed_kmh']<
                    TIME_HOLD_REACQUISITION_RELEASE_SPEED_KMH))
            reason,reacquisition_cap=self._validate_live_rollout(
                path,pose,kwargs['speed_kmh'],kwargs['actual_curvature'],raw,
                force_reacquisition_cap=force_reacquisition_cap)
        timing['pp_rollout_ms']=(time.perf_counter()-mark)*1000;mark=time.perf_counter()
        prediction_speed=max(kwargs['speed_kmh'],self.config.avoid_speed_kmh)
        prediction_tracks=[t for t in value['tracks'] if t.get('lane') is not None and t.get('heading_rad') is not None]
        prediction_options=dict(now_ns=now,source_ns=value['source_stamp_ns'],minimum_speed_kmh=min(kwargs['speed_kmh'],self._entry_speed() if self.state=='AVOID_ENTRY' else self.config.avoid_speed_kmh),margin_m=self.config.obstacle_margin_m+self.config.tracking_limit_m)
        risk=assess(path,pose,prediction_speed,prediction_tracks,self.body,**prediction_options);self.dynamic_debug['live_prediction']=risk
        timing['timed_traffic_ms']=(time.perf_counter()-mark)*1000
        if not risk['ready']:
            observer=getattr(self,'live_prediction_failure_observer',None)
            if observer is not None:observer(path,pose,prediction_speed,prediction_tracks,self.body,prediction_options,risk)
        if reason:return self.stop('D_LIVE_'+reason)
        if not risk['ready']:
            if self._time_uncertainty_reacquisition_active:
                return self._live_traffic_reacquisition_hold_result(path,risk)
            return self.stop('D_LIVE_'+risk['reason'])
        if (self._time_uncertainty_reacquisition_active and
                reacquisition_cap is None):
            self._complete_time_uncertainty_reacquisition()
        if self.state=='RETURN' and station>=d['return_end_s']:
            original=sample(self.pair.original,station);lateral=math.dist(pose[:2],original[0][:2]);heading=abs(heading_error(pose[2],math.atan2(original[1][1],original[1][0])))
            if lateral<=.15 and heading<=math.radians(8):
                self.dynamic=None;self.dynamic_completed+=1;self.state='NORMAL';self.selected=None;self.pair=None;self._road_area=None;self._d_path_corridor=None;self.normal_guard.previous_pose=pose
                self.dynamic_debug.update(decision='COMPLETED',actual_return_lateral_m=lateral)
                return self._result(reference)
        self.dynamic_debug['decision']=self.state
        cap=stage_speed_cap(self.state,self.config.avoid_speed_kmh,self._entry_speed(),retained.get('speed_cap_kmh'))
        if reacquisition_cap is not None:
            cap=min(cap,reacquisition_cap)
            self.dynamic_debug['decision']='D_TRACKING_REACQUISITION'
            self.dynamic_debug['tracking_reacquisition']['commanded_speed_cap_kmh']=cap
        return self._result(path,speed_cap=cap)

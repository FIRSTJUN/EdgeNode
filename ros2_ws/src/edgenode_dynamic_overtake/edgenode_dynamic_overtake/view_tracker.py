"""D observation adapter; unchanged C association/static-memory/row contracts.

The update body is preserved from completed C, using only D's physically
view-consistent observation factory. No truth or control interface is added.
"""
import math
import numpy as np
from edgenode_dynamic_tracking.tracker import TrafficTracker
from edgenode_dynamic_tracking.kinematics import Observation,observations_from_frame
from edgenode_dynamic_tracking.stationary_hypothesis import (
    StationaryHypothesis,StationaryCandidate)
from .vehicle_observation import vehicle_observation
from .exact_native_projection import nearest_native
from .surface_owner import bounded_surface_owner

def joint_surface_support(first,second,matcher,length,width):
    # Association to the SAME prior ID is checked by the caller. Raw support
    # must also fit one passenger body, so adjacent/nose-to-tail cars stay apart.
    center=(np.asarray(first.center_xy)+np.asarray(second.center_xy))/2
    native=nearest_native(matcher,center)
    if native is None:return False
    yaw=math.radians(native[1]);forward=np.array((math.cos(yaw),math.sin(yaw)));left=np.array((-forward[1],forward[0]))
    vertices=np.asarray([p for piece in first.footprints+second.footprints for p in piece])
    return float(np.ptp(vertices@forward))<=length+.6 and float(np.ptp(vertices@left))<=width+.6

class ViewConsistentTracker(TrafficTracker):
    @classmethod
    def from_existing(cls,tracker):
        result=cls.__new__(cls);result.__dict__.update(tracker.__dict__)
        result.stationary_candidates={}
        return result
    def reset(self):
        super().reset();self.stationary_candidates={}
    def update(self,envelope,ego=None):
        if not hasattr(self,'stationary_candidates'):
            self.stationary_candidates={}
        component_sidecars=None
        if getattr(self,'source_support_association',False):
            from .component_provenance import observations_from_frame_with_provenance
            self.observations,component_sidecars=observations_from_frame_with_provenance(
                envelope,'main')
        else:self.observations=observations_from_frame(envelope)
        roof=envelope.get('d_roof_source_frame')
        if roof is not None:
            from .surface_join import join_shared_surfaces
            if component_sidecars is None:
                self.observations=join_shared_surfaces(self.observations,observations_from_frame(roof),self.matcher,self.length_prior,self.width_prior)
            else:
                roof_observations,roof_sidecars=observations_from_frame_with_provenance(
                    roof,'roof_front')
                self.observations,component_sidecars=join_shared_surfaces(
                    self.observations,roof_observations,self.matcher,
                    self.length_prior,self.width_prior,
                    main_provenance=component_sidecars,
                    roof_provenance=roof_sidecars,return_provenance=True)
        rear=envelope.get('d_rear_source_frame')
        if rear is not None:
            from .surface_join import join_shared_surfaces
            from .rear_tracking import complete_rear_surfaces
            from .fixed_sensor_calibration import sensor_profiles
            offset=getattr(self,'rear_sensor_offset_x_m',None)
            if offset is None:offset=sensor_profiles()['roof']['offset_x_m']
            if component_sidecars is None:rear_observations=observations_from_frame(rear)
            else:rear_observations,rear_sidecars=observations_from_frame_with_provenance(
                rear,'roof_rear')
            accepted,clipped=complete_rear_surfaces(rear_observations,ego,offset,
                getattr(self,'rear_roi_max_x_m',-3.),getattr(self,'rear_edge_margin_m',.25))
            self.rear_tracking_evidence=dict(accepted_components=len(accepted),roi_clipped_components=len(clipped),
                clipped_raw_points_preserved_for_collision=True,source_ns=rear['status']['source_stamp_ns'])
            if component_sidecars is None:
                self.observations=join_shared_surfaces(self.observations,accepted,self.matcher,self.length_prior,self.width_prior)
            else:
                accepted_ids={id(observation) for observation in accepted}
                accepted_sidecars=[sidecar for observation,sidecar in
                    zip(rear_observations,rear_sidecars) if id(observation) in accepted_ids]
                self.observations,component_sidecars=join_shared_surfaces(
                    self.observations,accepted,self.matcher,
                    self.length_prior,self.width_prior,
                    main_provenance=component_sidecars,
                    roof_provenance=accepted_sidecars,return_provenance=True)
        self.source_component_provenance=component_sidecars
        observations=self.observations;self.observation_models=[];self.nontraffic=[]
        if ego is not None:
            stamp=envelope['status']['source_stamp_ns'];dt=0. if self.filter.source_ns is None else (stamp-self.filter.source_ns)/1e9
            predicted=[t.state[:2]+dt*t.state[2:] for t in self.filter.tracks.values() if stamp-t.observed_ns<=self.filter.max_missed_ns]
            observations=[];owner_ids=[];observation_sidecars=[]
            for track in self.filter.tracks.values():
                if track.identifier not in self.stationary and track.motion=='STATIC' and track.observation.model_length_m is not None:
                    matched,yaw,source=self.lane(track)
                    if yaw is not None:self.stationary[track.identifier]=StationaryHypothesis(track,ego,yaw)
            for raw_index,raw in enumerate(self.observations):
                raw_sidecar=(component_sidecars[raw_index]
                             if component_sidecars is not None else None)
                fitted,model=vehicle_observation(raw,ego,self.matcher,
                    length_m=self.length_prior,width_m=self.width_prior,
                    predicted_centers=predicted,
                    maximum_fitted_native_distance_m=getattr(self,
                        'maximum_fitted_native_distance_m',2.2))
                if fitted is None:self.nontraffic.append(model)
                else:
                    nearest=bounded_surface_owner(raw,self.filter.tracks.values(),dt,stamp,model['native_heading_rad'],self.length_prior,self.width_prior)
                    owner=None
                    model['raw_support_owner']=nearest.identifier if nearest is not None else None
                    if nearest is not None:
                        owner=nearest.identifier;hypothesis=self.stationary.get(owner)
                        if hypothesis is not None:
                            if hypothesis.consistent(raw,ego,fitted):
                                fitted=Observation(tuple(hypothesis.center),raw.footprints,raw.center_xy,hypothesis.length,hypothesis.width)
                                model.update(stationary_hypothesis=True,stationary_anchor_xy=hypothesis.center.tolist(),fitted_center_xy=fitted.center_xy)
                            else:
                                self.stationary.pop(owner,None);model['stationary_hypothesis_rejected']=True
                    # Multiple disconnected surfaces associated to one prior
                    # vehicle are one measurement, not two persistent IDs.
                    # Two fully measured centres of one bounded passenger
                    # body must not create duplicate IDs in the first frame,
                    # before either surface has a prior owner. Unobserved
                    # midpoint hypotheses cannot authorize this merge.
                    initial_matches=[i for i,old in enumerate(observations)
                        if owner is None and owner_ids[i] is None
                        and len(getattr(old,'point_axes',()))==2 and len(getattr(fitted,'point_axes',()))==2
                        and np.linalg.norm(np.asarray(old.center_xy)-np.asarray(fitted.center_xy))<=.75
                        and joint_surface_support(old,fitted,self.matcher,self.length_prior,self.width_prior)]
                    merge=next((i for i,old in enumerate(observations) if owner is not None and owner_ids[i]==owner and joint_surface_support(old,fitted,self.matcher,self.length_prior,self.width_prior)),None)
                    if merge is None and len(initial_matches)==1:merge=initial_matches[0]
                    if merge is None:
                        observations.append(fitted);owner_ids.append(owner)
                        if component_sidecars is not None:observation_sidecars.append(raw_sidecar)
                    else:
                        old=observations[merge];n=len(old.footprints);m=len(fitted.footprints)
                        surface=(n*np.asarray(old.surface_center_xy)+m*np.asarray(fitted.surface_center_xy))/(n+m)
                        combined=Observation(tuple(surface),old.footprints+fitted.footprints)
                        joint,joint_model=vehicle_observation(combined,ego,
                            self.matcher,length_m=self.length_prior,
                            width_m=self.width_prior,
                            predicted_centers=predicted,
                            maximum_fitted_native_distance_m=getattr(self,
                                'maximum_fitted_native_distance_m',2.2))
                        if joint is None:
                            observations.append(fitted);owner_ids.append(owner)
                            if component_sidecars is not None:observation_sidecars.append(raw_sidecar)
                            model['joint_refit_rejected']=joint_model['reason'];self.observation_models.append(model)
                            continue
                        hypothesis=self.stationary.get(owner)
                        if hypothesis is not None:
                            if hypothesis.consistent(combined,ego,joint):joint=Observation(tuple(hypothesis.center),joint.footprints,joint.surface_center_xy,hypothesis.length,hypothesis.width)
                            else:self.stationary.pop(owner,None)
                        observations[merge]=joint
                        if component_sidecars is not None:
                            from .component_provenance import merge_component_provenance
                            observation_sidecars[merge]=merge_component_provenance(
                                observation_sidecars[merge],raw_sidecar)
                        model.update(joint_model,merged_disconnected_surfaces_of_prior_track=owner,joint_surface_bounded_by_one_passenger_body=True)
                    self.observation_models.append(model)
        self.source_association_evidence=[]
        if ego is not None and getattr(self,'source_support_association',False):
            # R8 exposed two nearly identical, unowned one-axis surfaces at
            # one source epoch. Collapse only that isolated duplicate before
            # any KF update; the ordinary joint-body limits above stay
            # unchanged and the primary measurement is retained exactly once.
            from .duplicate_partial_surface import merge_unowned_duplicate_partials
            identity_hold_enabled=(getattr(
                self,'identity_ambiguity_hold_enabled',False) is True)
            hold_only_state=(getattr(
                self,'_d_hold_only_pair_normalization_state',None)
                if identity_hold_enabled else None)
            (observations,owner_ids,duplicate_evidence,
             next_hold_only_state)=merge_unowned_duplicate_partials(
                observations,owner_ids,self.observation_models,self.filter.tracks,
                envelope['status']['source_stamp_ns'],self.filter.process_modes,
                self.filter.source_ns,self.filter,
                self.length_prior,self.width_prior,
                source_provenance=observation_sidecars,
                identity_hold_enabled=identity_hold_enabled,
                hold_only_state=hold_only_state,
                return_hold_only_state=True)
            self._d_hold_only_pair_normalization_state=next_hold_only_state
            from .source_association import merge_overlapping_views
            observations,overlap_evidence,owner_ids=merge_overlapping_views(
                observations,owner_ids,ego,self.matcher,predicted,self.length_prior,self.width_prior,
                return_owners=True)
            self.source_association_evidence=duplicate_evidence+overlap_evidence
            from .contained_partial_support import merge_contained_partial_support
            observations,owner_ids,contained_evidence=merge_contained_partial_support(
                observations,owner_ids,self.observation_models,self.filter.tracks,
                envelope['status']['source_stamp_ns'],self.filter.process_modes)
            self.source_association_evidence=contained_evidence+self.source_association_evidence
            from .source_body_measurement import merge_owned_intervals
            observations,owner_ids,interval_evidence=merge_owned_intervals(
                observations,owner_ids,self.observation_models,self.filter.tracks,
                envelope['status']['source_stamp_ns'],self.filter.process_modes,
                self.filter.source_ns,self.filter)
            self.source_association_evidence=interval_evidence+self.source_association_evidence
        if (ego is not None and getattr(self,'source_support_association',False)
                and getattr(self.filter,'source_support_association',False)):
            tracks=self.filter.update(envelope['status']['source_stamp_ns'],observations,source_owners=owner_ids)
        else:tracks=self.filter.update(envelope['status']['source_stamp_ns'],observations)
        if ego is not None:
            stamp=envelope['status']['source_stamp_ns']
            for track in tracks:
                identity=track.identifier
                if identity in self.stationary or track.motion=='MOVING':
                    self.stationary_candidates.pop(identity,None);continue
                if track.observed_ns!=stamp:
                    self.stationary_candidates.pop(identity,None);continue
                candidate=self.stationary_candidates.get(identity)
                if candidate is None:
                    if (track.motion=='UNKNOWN' and track.frames>=5 and
                            track.observation.model_length_m is not None):
                        matched,yaw,source=self.lane(track)
                        if yaw is not None:
                            candidate=StationaryCandidate(track,ego,yaw)
                            if candidate.admissible:
                                self.stationary_candidates[identity]=candidate
                    continue
                if not candidate.support(stamp,track.observation,ego,
                        track.observation):
                    self.stationary_candidates.pop(identity,None)
                elif candidate.ready(stamp):
                    self.stationary[identity]=candidate.hypothesis
                    self.stationary_candidates.pop(identity,None)
        # A reused static anchor is a correlated position hypothesis. New
        # partial surfaces must not collapse its position covariance below
        # the underlying observation variance by repetition alone.
        for track in tracks:
            if track.identifier in self.stationary:
                minimum=float(np.linalg.eigvalsh(track.covariance[:2,:2]).min())
                if minimum<self.filter.measurement_var:
                    track.covariance[:2,:2]+=np.eye(2)*(self.filter.measurement_var-minimum)
        self.stationary={k:v for k,v in self.stationary.items() if k in self.filter.tracks}
        self.stationary_candidates={k:v for k,v in
            self.stationary_candidates.items() if k in self.filter.tracks}
        self.lanes={k:v for k,v in self.lanes.items() if k in self.filter.tracks}
        return tracks

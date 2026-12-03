"""Bounded static-object hypothesis under changing partial visibility.

A fixed template may explain newly exposed body surfaces. This hypothesis is
never a collision-space exemption. Raw obstacle solids remain authoritative.
Translation of the same visible face or support outside the fixed template
invalidates the hypothesis; it cannot follow a moving object indefinitely.
"""
import math
import numpy as np

class StationaryHypothesis:
    def __init__(self,track,ego,heading):
        self.center=np.asarray(track.state[:2]).copy();self.heading=heading
        self.forward=np.array((math.cos(heading),math.sin(heading)));self.left=np.array((-self.forward[1],self.forward[0]))
        self.length=track.observation.model_length_m;self.width=track.observation.model_width_m
        self.bounds=self.project(track.observation);self.sector=self.view(ego)
        self.longitudinal_position_observed=self.observes_longitudinal_position(
            track.observation)
    def observes_longitudinal_position(self,observation):
        axes=getattr(observation,'point_axes',None)
        # Legacy C observations do not expose point/interval axes. Preserve
        # their completed behaviour; D/E explicitly supply this contract.
        if axes is None:return True
        return any(abs(float(np.asarray(axis,dtype=float)@self.forward))>=.9
            for axis in axes)
    def project(self,observation):
        vertices=np.array([p for part in observation.footprints for p in part])-self.center
        a=vertices@self.forward;b=vertices@self.left
        return np.array((a.min(),a.max(),b.min(),b.max()))
    def view(self,ego):
        eye=np.asarray(ego[:2])-self.center;a=eye@self.forward;b=eye@self.left
        return (-1 if a<-self.length/2-1 else 1 if a>self.length/2+1 else 0,
                -1 if b<-self.width/2-1 else 1 if b>self.width/2+1 else 0)
    def consistent(self,observation,ego,position_observation=None):
        bounds=self.project(observation);half=np.array((self.length/2,self.length/2,self.width/2,self.width/2))
        # Two-sigma observation tolerance belongs to this partial-body model,
        # not the vehicle/road/collision safety margins.
        if np.any(np.abs(bounds)>half+.6):return False
        sector=self.view(ego)
        # Compare the same exposed end when the longitudinal view remains
        # the same. The current endpoint changing inside a side view alone
        # is not evidence of world translation.
        position_observation=(observation if position_observation is None
            else position_observation)
        if (sector[0] and sector[0]==self.sector[0] and
                self.longitudinal_position_observed and
                self.observes_longitudinal_position(position_observation)):
            index=0 if sector[0]<0 else 1
            if abs(bounds[index]-self.bounds[index])>.45:return False
        return True


class StationaryCandidate:
    """Prove a fixed partial body before exposing a stationary hypothesis.

    A candidate never changes the filter state and is not reported as STATIC.
    Promotion requires either a continuously positioned longitudinal end or a
    fixed raw support box.  The proof lasts longer than the 0.3 m/s motion
    threshold can traverse the 0.45 m same-support tolerance.
    """
    MINIMUM_SPAN_NS=1_600_000_000
    MINIMUM_SOURCES=15
    MAXIMUM_SOURCE_GAP_NS=600_000_000
    SAME_SUPPORT_TOLERANCE_M=.45

    def __init__(self,track,ego,heading):
        self.hypothesis=StationaryHypothesis(track,ego,heading)
        self.first_source_ns=track.observed_ns
        self.last_source_ns=track.observed_ns
        self.last_longitudinal_source_ns=track.observed_ns
        self.sources=1
        self.initial_bounds=self.hypothesis.bounds.copy()
        half=np.array((self.hypothesis.length/2,self.hypothesis.length/2,
                       self.hypothesis.width/2,self.hypothesis.width/2))
        axes=getattr(track.observation,'point_axes',None)
        intervals=getattr(track.observation,'interval_axes',())
        self.interval_support_proof=bool(axes is not None and
            not self.hypothesis.longitudinal_position_observed and
            any(abs(float(np.asarray(axis,dtype=float)@
                self.hypothesis.forward))>=.9 for axis,low,high in intervals))
        self.admissible=bool(
            type(track.observed_ns) is int and track.observed_ns>0 and
            axes is not None and
            self.hypothesis.sector[0] in (-1,1) and
            (self.hypothesis.longitudinal_position_observed or
             self.interval_support_proof) and
            np.isfinite(half).all() and np.all(half>0.) and
            np.all(np.abs(self.hypothesis.bounds)<=half+.6))

    def support(self,source_ns,observation,ego,position_observation):
        intervals=getattr(position_observation,'interval_axes',())
        interval_positioned=bool(self.interval_support_proof and
            any(abs(float(np.asarray(axis,dtype=float)@
                self.hypothesis.forward))>=.9 for axis,low,high in intervals))
        fixed_interval_support=(not self.interval_support_proof or
            interval_positioned and np.all(np.abs(
                self.hypothesis.project(observation)-self.initial_bounds)
                <=self.SAME_SUPPORT_TOLERANCE_M))
        if (not self.admissible or type(source_ns) is not int or
                source_ns<self.last_source_ns or
                source_ns-self.last_source_ns>self.MAXIMUM_SOURCE_GAP_NS or
                self.hypothesis.view(ego)[0]!=self.hypothesis.sector[0] or
                not fixed_interval_support or
                not self.hypothesis.consistent(
                    observation,ego,position_observation)):
            return False
        if source_ns>self.last_source_ns:
            self.last_source_ns=source_ns;self.sources+=1
        if (self.hypothesis.observes_longitudinal_position(
                position_observation) or interval_positioned):
            self.last_longitudinal_source_ns=source_ns
        return True

    def ready(self,source_ns):
        return bool(self.admissible and source_ns==self.last_source_ns and
            self.last_longitudinal_source_ns==source_ns and
            self.sources>=self.MINIMUM_SOURCES and
            source_ns-self.first_source_ns>=self.MINIMUM_SPAN_NS)

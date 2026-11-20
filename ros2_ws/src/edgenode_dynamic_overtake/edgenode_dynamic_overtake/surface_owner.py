"""Associate measured support to one fresh bounded passenger prior.

A partial patch's inferred opposite face can be several metres from its
measured surface. It cannot be used as a distance-only identity gate. Every
raw vertex must fit one uniquely supported body; ambiguous support stays
unassigned. Raw collision solids and KF covariance gates are unchanged.
"""
import math
import numpy as np


def bounded_surface_owner(raw,tracks,dt,stamp,yaw,length_prior,width_prior):
    forward=np.array((math.cos(yaw),math.sin(yaw)));left=np.array((-forward[1],forward[0]))
    vertices=np.asarray([p for piece in raw.footprints for p in piece]);owners=[]
    for track in tracks:
        if not 0<=stamp-track.observed_ns<=600_000_000:continue
        delta=vertices-(track.state[:2]+dt*track.state[2:])
        length=track.observation.model_length_m or length_prior
        width=track.observation.model_width_m or width_prior
        # Same .3m per-side support bounds as the existing view model,
        # and the same total .6m one-passenger union bounds at merge.
        if (np.max(np.abs(delta@forward))<=length/2+.3
                and np.max(np.abs(delta@left))<=width/2+.3):owners.append(track)
    return owners[0] if len(owners)==1 else None

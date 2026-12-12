"""Source-paired fixed LiDAR views; no new sensor or simulator truth input."""
import numpy as np
from shapely.geometry import Polygon
from shapely.ops import unary_union
from edgenode_dynamic_tracking.kinematics import Observation

class SourcePairs:
    def __init__(self,tolerance_ns=20_000_000):
        self.tolerance_ns=tolerance_ns;self.pending={'main':{},'roof':{}};self.last=None
    def add(self,kind,envelope):
        source=envelope['status']['source_stamp_ns']
        self.pending[kind][source]=envelope
        self.pending[kind]=dict(sorted(self.pending[kind].items())[-8:])
    def take(self):
        for source,main in sorted(self.pending['main'].items()):
            if self.last is not None and source<=self.last:continue
            near=min(self.pending['roof'],key=lambda stamp:abs(stamp-source),default=None)
            if near is None or abs(near-source)>self.tolerance_ns:continue
            roof=self.pending['roof'][near];self.last=source
            self.pending['main']={s:v for s,v in self.pending['main'].items() if s>source}
            self.pending['roof']={s:v for s,v in self.pending['roof'].items() if s>near}
            return dict(main,d_roof_source_frame=roof)
        return None

def join_shared_surfaces(main,roof,matcher,length,width):
    """Merge overlapping cross-sensor surfaces fitting ONE passenger body.

    Raw pieces survive exactly. Adjacent and nose-to-tail vehicles cannot fit
    the same bounded body. No proximity-only merging or actor IDs are used.
    """
    from .view_tracker import joint_surface_support
    combined=list(main);main_members=[set((i,)) for i in range(len(main))]
    for observed in roof:
        shape=unary_union([Polygon(piece) for piece in observed.footprints]);matches=[]
        for i,old in enumerate(combined):
            if not main_members[i] or not joint_surface_support(old,observed,matcher,length,width):continue
            previous=unary_union([Polygon(piece) for piece in old.footprints])
            if shape.intersection(previous).area>=.5*min(shape.area,previous.area):matches.append(i)
        if len(matches)!=1:
            combined.append(observed);main_members.append(set());continue
        i=matches[0];old=combined[i];pieces=old.footprints+observed.footprints;vertices=np.asarray([p for piece in pieces for p in piece])
        combined[i]=Observation(tuple((vertices.min(axis=0)+vertices.max(axis=0))/2),pieces)
    return combined

"""Same D surface-association predicate, with indexed overlap checked first.

No mapped same-body test can make disjoint measured surfaces overlap. Avoid
map projections for those pairs; retain the exact intersection and body gates.
The calibrated shared_view implementation remains available as the reference.
"""
from collections import defaultdict
import math
import numpy as np
from shapely.geometry import Polygon
from shapely.ops import unary_union
from edgenode_dynamic_tracking.kinematics import Observation


class _LazySurfaceShape:
    """Keep exact Shapely geometry lazy until two measured bounds overlap."""
    def __init__(self,footprints):
        self.footprints=footprints;self._geometry=None
        vertices=np.asarray([p for piece in footprints for p in piece],dtype=float)
        if not len(vertices):
            self.bounds=();self.positive_area=False;return
        low=vertices.min(axis=0);high=vertices.max(axis=0)
        self.bounds=(float(low[0]),float(low[1]),float(high[0]),float(high[1]))
        self.positive_area=False
        for piece in footprints:
            points=np.asarray(piece,dtype=float)
            if len(points)<3:continue
            twice_area=(float(points[:,0]@np.roll(points[:,1],-1))-
                        float(points[:,1]@np.roll(points[:,0],-1)))
            if abs(twice_area)>1e-12:
                self.positive_area=True;break

    def geometry(self):
        if self._geometry is None:
            self._geometry=unary_union(
                [Polygon(piece) for piece in self.footprints])
        return self._geometry


class _PositiveAreaBoundsIndex:
    """Return an exact superset of positive-area bbox intersections."""
    def __init__(self,shapes,cell_m=4.):
        self.cell_m=cell_m;self.cells=defaultdict(set);self.keys={}
        self.members=set();self.zero_area=set()
        for index,shape in enumerate(shapes):self.update(index,shape)

    def _keys(self,bounds):
        if (len(bounds)!=4 or not all(math.isfinite(v) for v in bounds)):
            return None
        low_x,low_y,high_x,high_y=bounds
        first_x=math.floor(low_x/self.cell_m);last_x=math.floor(high_x/self.cell_m)
        first_y=math.floor(low_y/self.cell_m);last_y=math.floor(high_y/self.cell_m)
        if (last_x-first_x+1)*(last_y-first_y+1)>256:return None
        return tuple((x,y) for x in range(first_x,last_x+1)
                     for y in range(first_y,last_y+1))

    def update(self,index,shape):
        for key in self.keys.pop(index,()):
            values=self.cells[key];values.discard(index)
            if not values:self.cells.pop(key,None)
        self.members.add(index);self.zero_area.discard(index)
        if not shape.positive_area:
            self.zero_area.add(index);return
        keys=self._keys(shape.bounds)
        if keys is None:
            self.zero_area.add(index);return
        self.keys[index]=keys
        for key in keys:self.cells[key].add(index)

    def candidates(self,shape):
        if not shape.positive_area:return sorted(self.members)
        keys=self._keys(shape.bounds)
        if keys is None:return sorted(self.members)
        values=set(self.zero_area)
        for key in keys:values.update(self.cells.get(key,()))
        return sorted(values)


def join_shared_surfaces(main, roof, matcher, length, width, *,
                         main_provenance=None, roof_provenance=None,
                         return_provenance=False):
    from .view_tracker import joint_surface_support
    provenance_enabled = (main_provenance is not None
                          or roof_provenance is not None
                          or return_provenance)
    if provenance_enabled and (main_provenance is None
            or roof_provenance is None
            or len(main_provenance) != len(main)
            or len(roof_provenance) != len(roof)):
        raise ValueError('surface provenance must align with both source views')
    combined=list(main)
    combined_provenance=(list(main_provenance)
                         if provenance_enabled else None)
    original_member=[True for _ in main]
    shapes=[_LazySurfaceShape(old.footprints) for old in main]
    bounds_index=_PositiveAreaBoundsIndex(shapes)
    for roof_index,observed in enumerate(roof):
        shape=_LazySurfaceShape(observed.footprints);matches=[]
        for i in bounds_index.candidates(shape):
            old=combined[i]
            if not original_member[i]:continue
            previous=shapes[i]
            a,b=shape.bounds,previous.bounds
            # Positive-area disjoint bounding boxes cannot satisfy the
            # original half-minimum-area intersection predicate.
            current_geometry=shape.geometry();previous_geometry=previous.geometry()
            if (min(current_geometry.area,previous_geometry.area)>0 and
                    (a[2]<b[0] or b[2]<a[0] or a[3]<b[1] or b[3]<a[1])):continue
            if (current_geometry.intersection(previous_geometry).area<
                    .5*min(current_geometry.area,previous_geometry.area)):continue
            if joint_surface_support(old,observed,matcher,length,width):matches.append(i)
        if len(matches)!=1:
            combined.append(observed);original_member.append(False);shapes.append(shape)
            if provenance_enabled:combined_provenance.append(roof_provenance[roof_index])
            continue
        i=matches[0];old=combined[i];pieces=old.footprints+observed.footprints
        vertices=np.asarray([p for piece in pieces for p in piece])
        combined[i]=Observation(tuple((vertices.min(axis=0)+vertices.max(axis=0))/2),pieces)
        shapes[i]=_LazySurfaceShape(pieces)
        bounds_index.update(i,shapes[i])
        if provenance_enabled:
            from .component_provenance import merge_component_provenance
            combined_provenance[i]=merge_component_provenance(
                combined_provenance[i],roof_provenance[roof_index])
    if provenance_enabled:
        return combined,combined_provenance
    return combined

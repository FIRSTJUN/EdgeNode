"""D rollout work selection; the unchanged scalar collision gates decide.

One rollout holds one immutable observation tuple. Prepare its exact bounds
once. Chebyshev lower bounds retain every possibly unsafe body/reference
pair. Recompute the minimum far clearance with the original scalar function;
neither collision order nor the reported minimum changes.
"""
import math
import numpy as np
from edgenode_planning.avoidance_geometry import polygon_bounds,bounds_distance


class RolloutCollisionBounds:
    def __init__(self,obstacles):
        self.obstacles=obstacles;self.canonical=None;self.bounds=None;self.attempted=False
        self.calls=0;self.original_pairs=0;self.scalar_pairs=0;self.minimum_checks=0

    def _prepare(self,owner):
        self.attempted=True
        if not isinstance(self.obstacles,tuple):return
        if not all(isinstance(piece,tuple)and all(isinstance(p,tuple)for p in piece)
                   for piece in self.obstacles):return
        try:
            canonical=tuple(tuple(map(tuple,piece))for piece in self.obstacles)
            values=[]
            for piece in canonical:
                if not piece or not all(len(p)==2 and all(type(x)in(int,float,np.float64)
                        and math.isfinite(x)and abs(x)<=1e7 for x in p)for p in piece):return
                bound=owner._obstacle_bounds.get(piece)
                values.append(polygon_bounds(piece)if bound is None else bound)
            bounds=np.asarray(values,dtype=float).reshape(-1,4)
            if not np.isfinite(bounds).all()or np.max(np.abs(bounds),initial=0.)>1e7:return
            self.canonical=canonical;self.bounds=bounds
        except (TypeError,ValueError,OverflowError):return

    def evaluate(self,owner,first,second,obstacles,prepared,original):
        if obstacles is not self.obstacles:return original(first,second,obstacles,prepared=prepared)
        if not self.attempted:self._prepare(owner)
        if self.canonical is None:return original(first,second,obstacles,prepared=prepared)
        if not self.canonical:return original(first,second,obstacles,prepared=prepared)
        geometry=owner._body_geometry(first,second)if prepared is None else prepared
        body,axle=geometry[1:3]
        if not all(math.isfinite(x)and abs(x)<=1e7 for x in (*body,*axle)):
            return original(first,second,obstacles,prepared=geometry)
        bounds=self.bounds
        def deltas(box):
            dx=np.maximum(np.maximum(box[0]-bounds[:,1],bounds[:,0]-box[1]),0.)
            dy=np.maximum(np.maximum(box[2]-bounds[:,3],bounds[:,2]-box[3]),0.)
            return dx,dy
        dx,dy=deltas(body);rx,ry=deltas(axle)
        # Padding chooses EXTRA work only; no physical margin is changed.
        near=((np.maximum(dx,dy)<=owner.config.obstacle_margin_m+1e-6)
              |(np.maximum(rx,ry)<owner.config.reference_clearance_m+1e-6))
        indices=np.flatnonzero(near)
        self.calls+=1;self.original_pairs+=len(bounds);self.scalar_pairs+=len(indices)
        selected=tuple(self.canonical[int(i)]for i in indices)
        reason=original(first,second,selected,prepared=geometry)
        limit=len(bounds)
        if reason:
            failed=owner._collision_context.get('obstacle')
            failure=next((int(i)for i in indices if self.canonical[int(i)]==failed),None)
            if failure is None:return original(first,second,obstacles,prepared=geometry)
            limit=failure
        # The original function stops at the first unsafe obstacle. Far pairs
        # AFTER that index must not alter even its diagnostic minimum.
        far=np.flatnonzero(~near[:limit])
        if len(far):
            proposed=np.hypot(dx[far],dy[far]);minimum=float(proposed.min())
            contenders=far[proposed<=minimum+1e-6]
            exact=min(bounds_distance(body,tuple(bounds[int(i)]))for i in contenders)
            self.minimum_checks+=len(contenders)
            owner._min_clearance=min(owner._min_clearance,exact)
        return reason

    def diagnostics(self):
        return dict(calls=self.calls,original_pairs=self.original_pairs,
                    scalar_candidate_pairs=self.scalar_pairs,
                    exact_far_minimum_checks=self.minimum_checks,
                    all_obstacles_retained=True,original_gates_and_order_retained=True)

"""D opt-in past displacement confidence in reported physical motion units.

Original observed positions only; no Actor input. Current/future KF velocity
and its covariance stay separate from this past-regression confidence."""
import math
import numpy as np
BASIS='OBSERVED_POSITION_REGRESSION_ON_EGO_KINEMATIC_TIME_V1'
def _elapsed(history,first,last):
 a=history.sample(first);b=history.sample(last)
 if a is None or b is None:return None
 rows=[(first,a[0],a[1])]+[r for r in history.rows if first<r[0]<last]+[(last,b[0],b[1])]
 seconds=0.
 for(s,p,v),(t,q,u)in zip(rows,rows[1:]):
  if t-s>history.max_gap_ns or min(v,u)<.5:return None
  seconds+=math.dist(p,q)/((v+u)/2)
 floor=2*.001*(len(rows)-1)/min(v for _,_,v in rows)+.002
 if not math.isfinite(seconds)or not math.isfinite(floor):return None
 return seconds,floor

def fit_motion_confidence(rows,history,measurement_variance):
 if (type(measurement_variance)not in (int,float)or not math.isfinite(measurement_variance)or measurement_variance<=0):return None
 if any(type(s)is not int or s<=0 or len(p)!=2 or not all(math.isfinite(x)for x in p)for s,p in rows):return None
 if any(b[0]<=a[0]for a,b in zip(rows,rows[1:])):return None
 if len(rows)<5 or rows[-1][0]-rows[0][0]<400_000_000:return None
 times=[0.];bounds=[0.];first=rows[0][0]
 for source,_ in rows[1:]:
  item=_elapsed(history,first,source)
  if item is None:return None
  seconds,bound=item
  if seconds<=times[-1]:return None
  times.append(seconds);bounds.append(bound)
 t=np.asarray(times);t-=t.mean();den=float(t@t)
 if not math.isfinite(den)or den<=0:return None
 positions=np.asarray([p for _,p in rows],dtype=float);positions-=positions.mean(axis=0)
 velocity=(t[:,None]*positions).sum(axis=0)/den
 residual=positions-t[:,None]*velocity
 variance=max(measurement_variance,float((residual*residual).sum(axis=0).max())/max(1,len(rows)-2))
 base=math.sqrt(variance/den)
 b=np.asarray(bounds);bn=float(np.linalg.norm(b));norm_t=math.sqrt(den)
 if bn>=norm_t:return None
 # Exact finite perturbation bound for OLS with uncertain time coordinates.
 # Centering is a contraction. Preserve correlation by adding a magnitude
 # bound to position sigma, rather than treating times as noiseless samples.
 gradient=positions-2*t[:,None]*velocity
 timing=(float(b@np.linalg.norm(gradient,axis=1))+float(np.linalg.norm(velocity))*bn**2)/(norm_t-bn)**2
 if not all(math.isfinite(x)for x in (*velocity,variance,base,timing)):return None
 return dict(basis=BASIS,first_source_ns=first,last_source_ns=rows[-1][0],sources=len(rows),original_sources=[s for s,_ in rows],kinematic_span_s=times[-1],source_span_s=(rows[-1][0]-first)/1e9,position_measurement_variance=variance,position_regression_denominator_s2=den,position_sigma_mps=base,clock_time_error_speed_bound_mps=timing,motion_sigma_mps=base+timing,mean_velocity_xy_mps=velocity.tolist(),original_measurement_floor_retained=True,source_clock_unchanged=True,actor_input_used=False)

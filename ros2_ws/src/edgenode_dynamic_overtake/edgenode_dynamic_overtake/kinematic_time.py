"""Experimental ROS-only conversion between observed and reported motion time.

Raw source timestamps are never changed. Position arc and reported velocity
are integrated over the SAME original source interval. No Actor data, receipt
time or simulator setting is used. Unpaired/stationary data grants no estimate.
"""
from bisect import bisect_left
from collections import deque
import math

BASIS='ROS_EGO_POSITION_REPORTED_SPEED_INTEGRAL_V1'
INDEPENDENT_INCREMENTS='INDEPENDENT_SOURCE_INCREMENT_SCATTER_V1'
SHARED_ENDPOINTS='SHARED_POSITION_ENDPOINT_LAG1_WITH_FORECAST_FLOOR_V1'
LONG_WINDOW='FIXED_1_8S_PRECISION_WITH_ORIGINAL_0_9S_FORECAST_ENVELOPE_V1'


class KinematicTimeHistory:
    def __init__(self,max_gap_s=.25,uncertainty_model=INDEPENDENT_INCREMENTS):
        if uncertainty_model not in (INDEPENDENT_INCREMENTS,SHARED_ENDPOINTS,LONG_WINDOW):
            raise ValueError('Unsupported D kinematic uncertainty model')
        self.uncertainty_model=uncertainty_model
        self.rows=deque(maxlen=500)
        self.max_gap_ns=round(max_gap_s*1e9)

    def add(self,stamp,position,reported_speed_mps):
        if (type(stamp) is not int or stamp<=0 or len(position) not in (2,3) or
                not all(math.isfinite(x)for x in (*position,reported_speed_mps)) or
                reported_speed_mps<0 or reported_speed_mps>40.):
            return False
        if self.rows and stamp<=self.rows[-1][0]:return False
        relocated=False
        if self.rows:
            dt=(stamp-self.rows[-1][0])/1e9
            if math.dist(position,self.rows[-1][1])>5.+80.*dt:
                self.rows.clear();relocated=True
        self.rows.append((stamp,tuple(position),reported_speed_mps))
        return relocated

    def sample(self,stamp):
        rows=list(self.rows);i=bisect_left([r[0]for r in rows],stamp)
        if i<len(rows)and rows[i][0]==stamp:return rows[i][1],rows[i][2],[stamp,stamp]
        if i==0 or i==len(rows):return None
        a,p,v=rows[i-1];b,q,u=rows[i]
        if b-a>self.max_gap_ns:return None
        f=(stamp-a)/(b-a)
        return tuple((1-f)*x+f*y for x,y in zip(p,q)),(1-f)*v+f*u,[a,b]

    def measure(self,first,last):
        if self.uncertainty_model in (SHARED_ENDPOINTS,LONG_WINDOW):
            return self._measure_shared_endpoints(first,last)
        return self._measure_independent_increments(first,last)

    def _measure_independent_increments(self,first,last):
        if type(first) is not int or type(last) is not int or not first<last:return None
        a=self.sample(first);b=self.sample(last)
        if a is None or b is None:return None
        rows=[(first,a[0],a[1])]+[r for r in self.rows if first<r[0]<last]+[(last,b[0],b[1])]
        parts=[]
        for (s,p,v),(t,q,u) in zip(rows,rows[1:]):
            if t-s>self.max_gap_ns or min(v,u)<.5:return None
            duration=(t-s)/1e9;integral=(v+u)/2*duration
            if integral<=0:return None
            parts.append((math.dist(p,q),integral))
        arc=sum(d for d,_ in parts);integral=sum(w for _,w in parts)
        if integral<.05:return None
        rate=arc/integral
        if not .2<=rate<=2.:return None
        variance=sum(w*(d/w-rate)**2 for d,w in parts)/integral
        effective=integral**2/sum(w*w for _,w in parts)
        duration=(last-first)/1e9
        # Millisecond source quantization and a conservative millimetre input
        # position floor supplement the observed interval-to-interval scatter.
        quantization=(2*.001*len(parts)/integral)**2+(2*.001*rate/duration)**2
        std=math.sqrt(variance/max(1.,effective)+quantization)
        return dict(basis=BASIS,first_source_ns=first,last_source_ns=last,
                    first_source_bracket_ns=a[2],last_source_bracket_ns=b[2],
                    source_duration_s=duration,position_arc_m=arc,
                    reported_speed_source_integral_m=integral,rate=rate,
                    reported_ego_speed_mps_at_source=b[1],
                    rate_std=std,kinematic_duration_s=rate*duration,
                    source_segments=len(parts),source_timestamps_unchanged=True)

    def _measure_shared_endpoints(self,first,last):
        original=self._measure_independent_increments(first,last)
        if original is None or last-first<600_000_000:return None
        middle=(first+last)//2
        early=self._measure_independent_increments(first,middle)
        late=self._measure_independent_increments(middle,last)
        if early is None or late is None:return None
        a=self.sample(first);b=self.sample(last)
        rows=[(first,a[0],a[1])]+[r for r in self.rows if first<r[0]<last]+[(last,b[0],b[1])]
        residual=[];cumulative=[0.]
        integral=original['reported_speed_source_integral_m']
        for (s,p,v),(t,q,u) in zip(rows,rows[1:]):
            weight=(v+u)/2*(t-s)/1e9
            error=math.dist(p,q)-original['rate']*weight
            residual.append(error);cumulative.append(cumulative[-1]+error)
        n=len(residual)
        if n<3:return None
        # A lag-one Bartlett covariance, written as positive squares. The
        # neighboring displacement increments share an original endpoint.
        # Endpoint terms and the finite-window degrees-of-freedom penalty
        # remain explicit; negative estimated variances are never clipped.
        variance=.5*(residual[0]**2+residual[-1]**2)
        variance+=.5*sum((x+y)**2 for x,y in zip(residual,residual[1:]))
        sampling_std=math.sqrt(variance*n/(n-2))/integral
        contrast=abs(early['rate']-late['rate'])/2
        duration=original['source_duration_s']
        quantization=math.hypot(2*.001*n/integral,2*.001*original['rate']/duration)
        std=sampling_std+contrast+quantization
        phase=(max(cumulative)-min(cumulative))/min(v for _,_,v in rows)
        # These positively ADD uncertainty to future motion. The old scatter
        # is retained as a forecast floor even when endpoint correlation
        # explains part of the uncertainty of the present window mean.
        return dict(original,rate_std=std,uncertainty_model=SHARED_ENDPOINTS,
                    legacy_increment_scatter_std=original['rate_std'],
                    future_rate_std=max(std,original['rate_std']),
                    shared_endpoint_sampling_std=sampling_std,
                    half_window_rate_contrast=contrast,
                    quantization_rate_bound=quantization,
                    phase_time_bound_s=phase,
                    observed_rate_change_per_source_s=4*contrast/duration,
                    original_increment_sources_preserved=True)

    def estimate(self,last):
        if type(last)is not int or last<=0:return None
        if self.uncertainty_model==LONG_WINDOW:
            # Fixed spans are selected before evaluation, never by searching
            # for a passing uncertainty. All original interpolation gates and
            # the .15 precision limit apply to the current original source.
            value=self._longest_measurement(last,1_500_000_000,1_800_000_000)
            if value is None or value['rate_std']>.15:return None
            short=self._longest_measurement(last,600_000_000,900_000_000)
            if short is None:return None
            # A failed short-window precision gate still contributes its FULL
            # forecast, including scatter, phase and drift. It grants no
            # separate admission. Reported-time prediction encloses it too.
            value=dict(value,uncertainty_model=LONG_WINDOW,
                       short_window_forecast_floor=short,
                       future_rate_std=max(value['future_rate_std'],
                           short['future_rate_std']*(value['rate']/short['rate'])**2))
            return value
        if self.uncertainty_model==SHARED_ENDPOINTS:
            # Prespecified longest available window, never a search for a
            # shorter window whose uncertainty happens to pass the gate.
            candidates=sorted(r[0]for r in self.rows if 600_000_000<=last-r[0]<=900_000_000)
            for first in candidates:
                value=self.measure(first,last)
                if (value is None or value['source_segments']<3 or
                        value['reported_speed_source_integral_m']<.3):continue
                return value if value['rate_std']<=.15 else None
            return None
        candidates=sorted((r[0]for r in self.rows if 300_000_000<=last-r[0]<=900_000_000),
                          key=lambda ns:(abs(last-ns-600_000_000),ns))
        for first in candidates:
            value=self.measure(first,last)
            if (value is not None and value['source_segments']>=3 and
                    value['reported_speed_source_integral_m']>=.3 and value['rate_std']<=.15):
                return value
        return None

    def _longest_measurement(self,last,minimum,maximum):
        for first,_,_ in self.rows:
            if not minimum<=last-first<=maximum:continue
            value=self.measure(first,last)
            if (value is not None and value['source_segments']>=3 and
                    value['reported_speed_source_integral_m']>=.3):return value
        return None

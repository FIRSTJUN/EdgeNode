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
LEGACY_LONG_WINDOW='FIXED_1_8S_PRECISION_WITH_ORIGINAL_0_9S_FORECAST_ENVELOPE_V1'
LONG_WINDOW='FIXED_2_4S_PRECISION_WITH_ORIGINAL_1_8S_AND_0_9S_FORECAST_ENVELOPES_V2'
LONG_PRECISION_MIN_NS=2_000_000_000
LONG_PRECISION_MAX_NS=2_400_000_000
ORIGINAL_LONG_FORECAST_MIN_NS=1_500_000_000
ORIGINAL_LONG_FORECAST_MAX_NS=1_800_000_000
SHORT_FORECAST_MIN_NS=600_000_000
SHORT_FORECAST_MAX_NS=900_000_000
RECOVERY_VALIDATION_SOURCE_COUNT=3
RECOVERY_VALIDATION_MAX_AGE_NS=600_000_000
LOW_SPEED_CONTINUATION='BOUNDED_LOW_SPEED_LAST_VALID_RATE_V1'
# The lease must include fail-closed deceleration, a live-conflict retry,
# closed-loop acceleration back above the 0.5 m/s observability floor, and the
# unchanged 2.4 s native measurement window.  A301 r231 reached that floor
# 5.46 s after the anchor, so the complete fixed window needs 7.86 s.  Keep a
# bounded 1.14 s scheduling margin.  Age-derived phase/future uncertainty
# still grows for every fresh source; this changes neither the 0.15 precision
# nor 0.6 s source-freshness gate and cannot become an unbounded estimate.
LOW_SPEED_CONTINUATION_MAX_AGE_NS=9_000_000_000
LOW_SPEED_CONTINUATION_MAX_SPEED_MPS=1.7


class KinematicTimeHistory:
    def __init__(self,max_gap_s=.25,uncertainty_model=INDEPENDENT_INCREMENTS):
        if uncertainty_model not in (
                INDEPENDENT_INCREMENTS,SHARED_ENDPOINTS,LEGACY_LONG_WINDOW,
                LONG_WINDOW):
            raise ValueError('Unsupported D kinematic uncertainty model')
        self.uncertainty_model=uncertainty_model
        self.rows=deque(maxlen=500)
        self.max_gap_ns=round(max_gap_s*1e9)
        self._last_native_estimate=None
        self._recovery_estimate_cache={}
        self._recovery_cache_hits=0
        self._recovery_cache_misses=0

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
                self.rows.clear();self._last_native_estimate=None
                self._recovery_estimate_cache.clear();relocated=True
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
        if self.uncertainty_model in (
                SHARED_ENDPOINTS,LEGACY_LONG_WINDOW,LONG_WINDOW):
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
        if self.uncertainty_model==LEGACY_LONG_WINDOW:
            value=self._longest_measurement(
                last,ORIGINAL_LONG_FORECAST_MIN_NS,
                ORIGINAL_LONG_FORECAST_MAX_NS)
            if value is None or value['rate_std']>.15:return None
            short=self._longest_measurement(
                last,SHORT_FORECAST_MIN_NS,SHORT_FORECAST_MAX_NS)
            if short is None:return None
            return dict(value,uncertainty_model=LEGACY_LONG_WINDOW,
                short_window_forecast_floor=short,
                future_rate_std=max(value['future_rate_std'],
                    short['future_rate_std']*(value['rate']/short['rate'])**2))
        if self.uncertainty_model==LONG_WINDOW:
            # Fixed spans are selected before evaluation, never by searching
            # for a passing uncertainty.  The longer present-rate window
            # removes MORAI position sample-and-hold phase noise, while the
            # complete former 1.8 s and 0.9 s forecasts remain mandatory
            # occupancy floors below.  The unchanged .15 precision limit
            # still applies to the current exact original source.
            value=self._longest_measurement(
                last,LONG_PRECISION_MIN_NS,LONG_PRECISION_MAX_NS)
            if value is None or value['rate_std']>.15:return None
            original_long=self._longest_measurement(
                last,ORIGINAL_LONG_FORECAST_MIN_NS,
                ORIGINAL_LONG_FORECAST_MAX_NS)
            short=self._longest_measurement(
                last,SHORT_FORECAST_MIN_NS,SHORT_FORECAST_MAX_NS)
            if original_long is None or short is None:return None
            # Failed former precision windows still contribute their FULL
            # forecasts, including scatter, phase, drift and mean shift. They
            # grant no separate admission; reported-time prediction encloses
            # both previous production forecasts.
            value=dict(value,uncertainty_model=LONG_WINDOW,
                       original_long_window_forecast_floor=original_long,
                       short_window_forecast_floor=short,
                       future_rate_std=max(value['future_rate_std'],
                           original_long['future_rate_std']*
                           (value['rate']/original_long['rate'])**2,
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

    @staticmethod
    def _recovery_validation_row(value,source):
        if (not isinstance(value,dict) or value.get('basis')!=BASIS or
                value.get('uncertainty_model')!=LONG_WINDOW or
                value.get('last_source_ns')!=source or
                value.get('source_timestamps_unchanged') is not True):
            return None
        rate=value.get('rate');std=value.get('rate_std')
        if (type(rate)not in (int,float) or type(std)not in (int,float) or
                not math.isfinite(rate) or not math.isfinite(std) or
                not .2<=rate<=2. or not 0.<=std<=.15):
            return None
        return dict(source_ns=source,basis=BASIS,
                    uncertainty_model=LONG_WINDOW,rate=rate,rate_std=std)

    def estimate_with_recovery_sources(self,last):
        """Attach three recent exact-source validations without changing time.

        The ordinary current estimate remains the sole motion-time evidence.
        This proof only records that the fixed LONG_WINDOW estimator also
        accepted the three most recent exact original Ego sources.  It never
        searches past a failing recent source and never rewrites a timestamp.
        """
        current=self.estimate(last)
        if self.uncertainty_model!=LONG_WINDOW:
            return current
        if current is None:
            return self._low_speed_continuation(last)
        # Only an independently measured fixed-window estimate may replace
        # the continuation anchor.  Retrospective recovery-source estimates
        # below remain pure and cannot move this watermark backwards.
        anchor=dict(current)
        anchor.pop('recovery_validation_sources',None)
        anchor.pop('low_speed_continuation',None)
        anchor.pop('continuation_anchor_evidence',None)
        self._last_native_estimate=(last,anchor)
        if self._recovery_validation_row(current,last) is None:
            return current
        sources=[source for source,_,_ in self.rows if source<=last]
        sources=sources[-RECOVERY_VALIDATION_SOURCE_COUNT:]
        if (len(sources)!=RECOVERY_VALIDATION_SOURCE_COUNT or
                any(b<=a for a,b in zip(sources,sources[1:])) or
                any(not 0<=last-source<=RECOVERY_VALIDATION_MAX_AGE_NS
                    for source in sources)):
            return current
        proof=[]
        for source in sources:
            if source==last:value=current
            elif source in self._recovery_estimate_cache:
                value=self._recovery_estimate_cache[source]
                self._recovery_cache_hits+=1
            else:
                # A recovery source comes directly from ``self.rows`` and is
                # therefore an exact past source.  Its fixed-window estimate
                # cannot change when newer rows arrive; cache the result
                # instead of rebuilding the 2.4 s, former 1.8 s and 0.9 s
                # windows on every publication.
                value=self.estimate(source)
                self._recovery_estimate_cache[source]=value
                self._recovery_cache_misses+=1
                if len(self._recovery_estimate_cache)>64:
                    del self._recovery_estimate_cache[
                        min(self._recovery_estimate_cache)]
            row=self._recovery_validation_row(value,source)
            if row is None:return current
            proof.append(row)
        return dict(current,recovery_validation_sources=tuple(proof))

    def _low_speed_continuation(self,last):
        """Carry one measured clock rate only through a bounded low-speed gap.

        Ego motion below the estimator's 0.5 m/s observability floor cannot
        measure a new rate.  This does not invent a measurement: it retains
        the last native fixed-window estimate, raises present precision to the
        unchanged 0.15 limit, expands future timing uncertainty, and expires
        after the bounded continuation lease. It can never count as recovery
        evidence.
        """
        anchor=self._last_native_estimate
        if anchor is None or type(last)is not int:return None
        anchor_source,evidence=anchor;age_ns=last-anchor_source
        if not 0<age_ns<=LOW_SPEED_CONTINUATION_MAX_AGE_NS:return None
        sample=self.sample(last)
        if sample is None:return None
        position,speed,bracket=sample
        if (not math.isfinite(speed) or
                speed>LOW_SPEED_CONTINUATION_MAX_SPEED_MPS):return None
        rate=evidence.get('rate');future=evidence.get('future_rate_std')
        if (type(rate)not in (int,float) or not math.isfinite(rate) or
                type(future)not in (int,float) or not math.isfinite(future)):
            return None
        age_s=age_ns/1e9
        result=dict(evidence)
        result.pop('recovery_validation_sources',None)
        result.update(
            last_source_ns=last,
            last_source_bracket_ns=bracket,
            reported_ego_speed_mps_at_source=speed,
            rate_std=.15,
            future_rate_std=max(future,.15),
            phase_time_bound_s=(evidence['phase_time_bound_s']+
                age_s*max(future,.15)/max(.2,rate)),
            observed_rate_change_per_source_s=max(
                evidence['observed_rate_change_per_source_s'],
                max(future,.15)/max(age_s,.05)),
            low_speed_continuation=dict(
                basis=LOW_SPEED_CONTINUATION,
                anchor_source_ns=anchor_source,
                current_source_ns=last,
                age_s=age_s,
                maximum_age_s=LOW_SPEED_CONTINUATION_MAX_AGE_NS/1e9,
                reported_speed_mps=speed,
                maximum_reported_speed_mps=
                    LOW_SPEED_CONTINUATION_MAX_SPEED_MPS,
                current_source_bracket_ns=bracket,
                native_measurement_reused=False,
                rate_carried_without_reestimation=True,
                present_rate_std_raised_to_original_limit=True,
                original_source_timestamps_unchanged=True),
            continuation_anchor_evidence=evidence)
        return result

    def _longest_measurement(self,last,minimum,maximum):
        for first,_,_ in self.rows:
            if not minimum<=last-first<=maximum:continue
            value=self.measure(first,last)
            if (value is not None and value['source_segments']>=3 and
                    value['reported_speed_source_integral_m']>=.3):return value
        return None

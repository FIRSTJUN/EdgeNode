"""Qualify original serialized sensor receipts before any D launch or ACK test."""
from collections import defaultdict
import math

TOPICS=('/lidar/points','/lidar_rear/points','/gps','/Imu',
        '/ego_vehicle_status','/camera/image/compressed')


def qualify(value):
    """Empty or stale observations must never return successful admission."""
    ended=value['measurement_ended_ns'];received=defaultdict(list)
    for row in value.get('rows',[]):
        received[row['topic']].append((row['source_ns'],row['received_ns']))
    failures=[];topics={}
    if value.get('ctrl_publishers')!=0:failures.append('EXISTING_CONTROL_PUBLISHER')
    for topic in TOPICS:
        rows=received[topic];sources=[s for s,_ in rows];ordered=sorted(set(sources))
        gaps=[(b-a)/1e9 for a,b in zip(ordered,ordered[1:])]
        ordered_gaps=sorted(gaps)
        gap_p99=(ordered_gaps[max(0,math.ceil(.99*len(ordered_gaps))-1)]
            if ordered_gaps else None)
        maximum_gap=max(gaps,default=0.)
        ages=[(now-source)/1e9 for source,now in rows]
        span=(ordered[-1]-ordered[0])/1e9 if ordered else 0.
        final_age=(ended-ordered[-1])/1e9 if ordered else None
        # 350 ms is a performance SLO, not the production freshness guard.
        # A single scheduling outlier must not replace the unchanged 600 ms
        # fail-closed limit, while sustained degradation still fails p99.
        ready=bool(len(ordered)>=10 and span>=20. and gap_p99 is not None
            and gap_p99<=.35 and maximum_gap<=.6
            and all(a<=b for a,b in zip(sources,sources[1:]))
            and min(ages,default=-1.)>=-.05 and max(ages,default=1.)<=.6
            and final_age is not None and -.05<=final_age<=.6)
        topics[topic]=dict(messages=len(rows),unique_sources=len(ordered),span_s=span,
            source_gap_p99_s=gap_p99,maximum_source_gap_s=maximum_gap,
            performance_gap_exceedances=sum(gap>.35 for gap in gaps),
            final_source_age_s=final_age,
            maximum_callback_source_age_s=max(ages,default=None),ready=ready)
        if not ready:failures.append(topic+':ORIGINAL_SOURCE_NOT_CONTINUOUS_AND_FRESH')
    return dict(success=not failures,scope='ORIGINAL_SERIALIZED_SENSOR_RECEIPTS_ONLY_NO_CONTROL_PUBLISHED',
        failures=failures,topics=topics,source_gap_performance_slo='P99_LE_0.35_S',
        absolute_source_freshness_limit_s=.6,stationary90_still_required=False)

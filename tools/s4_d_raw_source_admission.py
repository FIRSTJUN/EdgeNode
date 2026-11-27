"""Qualify original serialized sensor receipts before any D launch or ACK test."""
from collections import defaultdict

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
        ages=[(now-source)/1e9 for source,now in rows]
        span=(ordered[-1]-ordered[0])/1e9 if ordered else 0.
        final_age=(ended-ordered[-1])/1e9 if ordered else None
        ready=bool(len(ordered)>=10 and span>=20. and max(gaps,default=0.)<=.35
            and all(a<=b for a,b in zip(sources,sources[1:]))
            and min(ages,default=-1.)>=-.05 and max(ages,default=1.)<=.6
            and final_age is not None and -.05<=final_age<=.6)
        topics[topic]=dict(messages=len(rows),unique_sources=len(ordered),span_s=span,
            maximum_source_gap_s=max(gaps,default=0.),final_source_age_s=final_age,
            maximum_callback_source_age_s=max(ages,default=None),ready=ready)
        if not ready:failures.append(topic+':ORIGINAL_SOURCE_NOT_CONTINUOUS_AND_FRESH')
    return dict(success=not failures,scope='ORIGINAL_SERIALIZED_SENSOR_RECEIPTS_ONLY_NO_CONTROL_PUBLISHED',
        failures=failures,topics=topics,stationary90_still_required=True)

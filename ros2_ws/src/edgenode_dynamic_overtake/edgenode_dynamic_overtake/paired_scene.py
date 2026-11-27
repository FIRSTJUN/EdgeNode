"""D transaction joins original main footprints and tracking at ONE source.

Original sensor status, digest, points and clocks survive byte-value exact.
The standard sensor guard still admits the original frame; track metadata
cannot renew its receipt, producer or source timestamp.
"""
from .provenance import implementation_sha256
from .identity_hold import health_identity_matches,validate_identity_flag

def pair_frame(frame,tracks):
    if frame is None:return None
    if frame['status']['source_stamp_ns']!=tracks.get('source_stamp_ns'):
        raise ValueError('D_FRAME_TRACK_SOURCE_MISMATCH')
    if tracks.get('implementation_sha256')!=implementation_sha256():
        raise ValueError('D_FRAME_TRACK_IMPLEMENTATION_MISMATCH')
    validate_identity_flag(tracks,frame['status']['source_stamp_ns'],frame['status'])
    original={k:v for k,v in frame.items() if k not in ('d_roof_source_frame','d_rear_source_frame')}
    return dict(original,d_tracking_snapshot=tracks)

def split_frame(envelope):
    original={k:v for k,v in envelope.items() if k!='d_tracking_snapshot'}
    tracks=envelope.get('d_tracking_snapshot')
    if tracks is None:return original,None
    if not isinstance(tracks,dict) or original['status']['source_stamp_ns']!=tracks.get('source_stamp_ns'):
        raise ValueError('D_FRAME_TRACK_SOURCE_MISMATCH')
    if tracks.get('implementation_sha256')!=implementation_sha256():
        raise ValueError('D_FRAME_TRACK_IMPLEMENTATION_MISMATCH')
    return original,tracks

class OrderedAtomicPublisher:
    """Do not replay an older C producer status after forwarding its fault.

    Sequence numbers and timestamps are never rewritten. Duplicate original
    statuses cannot be emitted again for a tracking-only metadata update.
    """
    def __init__(self,publisher):self.publisher=publisher;self.session=None;self.sequence=0;self.withheld=0
    def publish(self,message):
        import json
        try:status=json.loads(message.data)['status'];session=status['session_id'];sequence=status['status_seq']
        except (ValueError,KeyError,TypeError):self.publisher.publish(message);return True
        if session==self.session and sequence<=self.sequence:self.withheld+=1;return False
        self.session=session;self.sequence=sequence;self.publisher.publish(message);return True

def tracks_match_original_status(status,tracks):
    from edgenode_planning.sensor_readiness import footprint_digest
    try:
        if status['source_stamp_ns']!=tracks['source_stamp_ns'] or tracks['implementation_sha256']!=implementation_sha256():return False
        scene=tracks['observation_scene'];points=scene['points'][:scene['supplemental_start_index']]
        return scene['source_ns']==status['source_stamp_ns'] and footprint_digest('map',status['source_stamp_ns'],points)==status['obstacle_digest']
    except (KeyError,TypeError,ValueError):return False

def health_matches_snapshot(status,snapshot,health):
    return bool(health.get('ready') is True and health.get('source_stamp_ns')==snapshot.get('source_stamp_ns')==status.get('source_stamp_ns')
        and health.get('tracker_session_id')==snapshot.get('tracker_session_id')
        and health.get('main_observation_digest')==status.get('obstacle_digest')
        and health_identity_matches(snapshot,health))

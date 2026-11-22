"""Exercise the real tick on fake publishers/clock; never constructs a node."""
import json
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
from sensor_msgs.msg import CompressedImage
from edgenode_perception.crosswalk_detector import CrosswalkDetector
from edgenode_perception.crosswalk_logic import CrosswalkConfig, CrosswalkStability
from test_crosswalk_zebra import zebra


def test_tick_preserves_topic_payloads_adds_diagnostics_and_clears_stale_candidates():
    ok, encoded = cv2.imencode('.jpg', zebra()); assert ok
    msg = CompressedImage()
    msg.header.stamp.sec = 100
    msg.header.frame_id = 'Camera-1'
    msg.format = 'jpeg'; msg.data = encoded.tobytes()
    now = [100_000_000_000]
    params = dict(max_image_age_sec=.5, crosswalk_enabled=True, publish_debug=True,
                  camera_topic='/camera/image/compressed')
    fake = SimpleNamespace(pending=(msg, now[0]), last_source=0, last_result=None,
        stability=CrosswalkStability(), config=CrosswalkConfig(),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now[0])),
        get_parameter=lambda key: SimpleNamespace(value=params[key]))
    for name in ('detected', 'distance', 'y', 'status', 'debug'):
        setattr(fake, name+'_pub', Mock())
    CrosswalkDetector.tick(fake)
    status = json.loads(fake.status_pub.publish.call_args.args[0].data)
    assert status['schema'] == 1 and status['detected']
    assert status['source_stamp_ns'] == now[0] and status['frame_id'] == 'Camera-1'
    assert status['diagnostics']['zebra_forward_candidates'] == 3
    assert status['candidates'] and fake.detected_pub.publish.call_args.args[0].data
    assert fake.distance_pub.publish.call_args.args[0].data > 0
    assert fake.debug_pub.publish.call_args.args[0].header == msg.header
    now[0] += 600_000_000
    CrosswalkDetector.tick(fake)
    status = json.loads(fake.status_pub.publish.call_args.args[0].data)
    assert not status['detected'] and not status['stable']
    assert status['score'] == 0 and not status['stripes'] and not status['candidates']
    assert status['distance_m'] is None and status['diagnostics']['processed'] is False

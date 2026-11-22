"""The diagnostic discards expired work and exact-time TF failures."""
from collections import deque
from concurrent.futures import Future
from types import SimpleNamespace
import time

from tf2_ros import ExtrapolationException

from edgenode_perception.avoidance_diagnostics_node import AvoidanceDiagnostics


def test_worker_timeout_discards_even_completed_clear_result():
    published = []
    future = Future()
    future.set_result(dict(collision_status='CLEAR_OBSERVED'))
    node = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100_000_000_000)),
        last_now=99.9, started=time.monotonic()-1., future=future, expired=False,
        scan_stamp=99.95, parameter=lambda name: .5, publish=published.append)
    AvoidanceDiagnostics.tick(node)
    assert node.future is None
    assert published[0]['collision_status'] == 'UNKNOWN'
    assert published[0]['reason'] == ['PROCESSING_TIMEOUT']


def test_raw_tf_extrapolation_records_exact_request_without_latest_retry():
    published, lookups = [], []
    received = time.monotonic()
    def lookup(target, source, when):
        lookups.append((target, source, when.nanoseconds))
        raise ExtrapolationException('exact scan outside TF cache')

    node = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100_000_000_000)),
        last_now=99.9, future=None, samples={'lidar': deque()},
        odom=deque(), cloud_stamps=deque([(99.95, '/lidar', received)]),
        buffer=SimpleNamespace(lookup_transform=lookup), publish=published.append)
    AvoidanceDiagnostics.tick(node)
    assert published[0]['collision_status'] == 'UNKNOWN'
    assert any(reason.startswith('TF_ExtrapolationException') for reason in published[0]['reason'])
    assert lookups == [('map', 'base_link', 99_950_000_000), ('base_link', 'lidar', 99_950_000_000)]


def test_spatial_scan_stamp_is_used_without_promoting_unavailable_tracks():
    import json
    node = SimpleNamespace(samples={'lidar': deque()})
    packet = {'stamp_s': 0., 'tracks': [], 'spatial_occupancy': {'stamp_s': 100.}}
    AvoidanceDiagnostics.receive(node, 'lidar', SimpleNamespace(data=json.dumps(packet)))
    source_stamp, _, recorded = node.samples['lidar'][0]
    assert source_stamp == 100.
    assert recorded['stamp_s'] == 0.
    assert recorded['tracks'] == []

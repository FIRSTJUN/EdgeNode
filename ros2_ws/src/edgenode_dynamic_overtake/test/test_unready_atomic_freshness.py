"""An unready tracker epoch must advance freshness without granting motion."""

from copy import deepcopy
import json
import threading
import time
from types import SimpleNamespace

from std_msgs.msg import Float32, String

from edgenode_dynamic_overtake.paired_scene import pair_frame, split_frame
from edgenode_dynamic_overtake.planner import DynamicPlanner
from edgenode_dynamic_overtake.provenance import implementation_sha256
from edgenode_dynamic_overtake.tracking_node import TaggedPublisher
from edgenode_dynamic_overtake.tracking_node import RoadTrackingNode
from edgenode_dynamic_overtake.node import DynamicPlanningNode
from edgenode_dynamic_overtake.tracking_hold import (
    TrackingHoldOutputs, TrackingHoldState,
)
from edgenode_planning.planning_node import PlanningNode


UNPAIRED = 'D_SOURCE_EGO_SPEED_UNPAIRED'


def _digest(value):
    return f'{value:064x}'


def _raw_frame(source_ns, sequence):
    return dict(
        status=dict(
            source_stamp_ns=source_ns,
            frame_received_ns=source_ns + 3_000_000,
            state='READY_OBSTACLES',
            session_id='same-source-session',
            status_seq=sequence,
            frame_seq=sequence,
            obstacle_digest=_digest(sequence),
        ),
        frame_id='map',
        points=[[[8.0, -0.5], [9.0, -0.5], [9.0, 0.5], [8.0, 0.5]]],
    )


def _tracking_result(source_ns):
    return dict(
        source_stamp_ns=source_ns,
        tracker_session_id='tracker-session',
        published_ns=source_ns + 4_000_000,
        ready=True,
        reason='',
        ego_source_pose=[[0.0, 0.0, 0.0], 0.0],
        tracks=[dict(id=1, usable=True)],
    )


def _tagged_publisher():
    emitted = []
    health = []
    atomic = []
    frame = dict(value=None)
    tracker = SimpleNamespace(
        process_modes={}, tracks={}, rear_tracking_evidence=None,
        source_support_association=False,
    )
    publisher = TaggedPublisher(
        SimpleNamespace(publish=emitted.append),
        lambda: tracker,
        lambda: {},
        ego_speed_provider=lambda _source_ns: None,
        atomic_publisher=SimpleNamespace(publish=atomic.append),
        frame_provider=lambda: frame['value'],
        health_publisher=SimpleNamespace(publish=health.append),
    )
    return publisher, frame, emitted, health, atomic


def _publish_unpaired(publisher, frame, emitted, source_ns, sequence):
    raw = _raw_frame(source_ns, sequence)
    original = deepcopy(raw)
    frame['value'] = raw
    publisher.publish(String(data=json.dumps(_tracking_result(source_ns))))
    assert raw == original
    snapshot = json.loads(emitted[-1].data)
    assert snapshot['source_stamp_ns'] == source_ns
    assert snapshot['ready'] is False
    assert snapshot['reason'] == UNPAIRED
    assert all(track['usable'] is False for track in snapshot['tracks'])
    return original, snapshot


def _committed_planner(snapshot, path):
    planner = DynamicPlanner.__new__(DynamicPlanner)
    planner.state = 'AVOID_HOLD'
    planner.dynamic = dict(points=path)
    planner.dynamic_debug = {}
    planner.return_commits = 0
    planner.coverage_provider = lambda: {}
    planner.traffic_provider = lambda: snapshot
    planner._result = lambda selected, **kwargs: dict(points=selected, **kwargs)
    return planner


class _Budget:
    def __init__(self):
        self.costs = []

    def estimate(self, _now):
        return 0.0

    def record(self, now, elapsed):
        self.costs.append((now, elapsed))


def _ready_snapshot(source_ns, session='tracker-session'):
    value = _tracking_result(source_ns)
    value['tracker_session_id'] = session
    value['implementation_sha256'] = implementation_sha256()
    return value


def _unready_snapshot(source_ns, session='tracker-session'):
    value = _ready_snapshot(source_ns, session)
    value.update(ready=False, reason=UNPAIRED)
    return value


def _held_speed_publisher(state, received):
    raw = SimpleNamespace(publish=lambda message: received.append(message.data))
    return TrackingHoldOutputs(raw, state).speed


def test_unpaired_ego_speed_still_publishes_same_source_atomic_snapshot_verbatim():
    publisher, frame, emitted, health, atomic = _tagged_publisher()
    source_ns = time.time_ns()
    original, snapshot = _publish_unpaired(
        publisher, frame, emitted, source_ns, sequence=41)

    assert len(atomic) == 1
    atomic_original, atomic_snapshot = split_frame(
        json.loads(atomic[0].data))
    assert atomic_original == original
    assert atomic_original['status'] == original['status']
    assert atomic_original['status']['obstacle_digest'] == _digest(41)
    assert atomic_snapshot == snapshot
    assert atomic_snapshot['source_stamp_ns'] == original['status']['source_stamp_ns']
    assert atomic_snapshot['ready'] is False
    assert atomic_snapshot['reason'] == UNPAIRED

    health_value = json.loads(health[0].data)
    assert health_value['source_stamp_ns'] == source_ns
    assert health_value['ready'] is False
    assert health_value['reason'] == UNPAIRED
    assert health_value['main_observation_digest'] == original['status']['obstacle_digest']


def test_atomic_precedes_standalone_without_changing_payload_or_call_count():
    events = []

    def sink(name):
        return SimpleNamespace(
            publish=lambda message: events.append((name, message.data)))

    source_ns = time.time_ns()
    frame = _raw_frame(source_ns, sequence=42)
    tracker = SimpleNamespace(
        process_modes={}, tracks={}, rear_tracking_evidence=None,
        source_support_association=False,
    )
    publisher = TaggedPublisher(
        sink('standalone'),
        lambda: tracker,
        lambda: {},
        atomic_publisher=sink('atomic'),
        frame_provider=lambda: frame,
        health_publisher=sink('health'),
    )

    publisher.publish(String(data=json.dumps(_tracking_result(source_ns))))
    publisher.publish(String(data=json.dumps(_tracking_result(source_ns))))

    assert [name for name, _payload in events] == [
        'health', 'atomic', 'standalone', 'health', 'standalone',
    ]
    assert sum(name == 'standalone' for name, _payload in events) == 2
    assert sum(name == 'health' for name, _payload in events) == 2
    assert sum(name == 'atomic' for name, _payload in events) == 1

    atomic_payload = next(
        payload for name, payload in events if name == 'atomic')
    _atomic_frame, atomic_tracking = split_frame(json.loads(atomic_payload))
    standalone_payloads = [
        payload for name, payload in events if name == 'standalone']
    expected = json.dumps(
        atomic_tracking, allow_nan=False, separators=(',', ':'))
    assert standalone_payloads == [expected, expected]


def test_explicit_perception_fault_is_forwarded_despite_transient_guard():
    emitted=[]
    class Guard:
        def frame(self,_payload,_now):return ''
        def reason(self,_now):return ''  # old complete pair remains fresh
    node=RoadTrackingNode.__new__(RoadTrackingNode)
    node.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=50))
    node.atomic_pub=SimpleNamespace(publish=emitted.append)
    node.source_pairs=SimpleNamespace(
        add=lambda *_args:(_ for _ in ()).throw(AssertionError('fault is not READY')),
        take=lambda:None)
    node.reason='';node.errors=0
    status=dict(state='LOCALIZATION_UNAVAILABLE',source_stamp_ns=3481)
    message=String(data=json.dumps(dict(status=status,points=[],frame_id='map',schema_version=1)))

    RoadTrackingNode.add_source(node,'main',message,Guard())

    assert emitted==[message]
    assert node.errors==0


def test_perception_fault_closes_outer_speed_gate_before_raw_admission(monkeypatch):
    state=TrackingHoldState();speeds=[];order=[]
    node=DynamicPlanningNode.__new__(DynamicPlanningNode)
    node.d_snapshot_wire_format='json'
    node._d_tracking_hold=state
    node._d_normal_outputs=None
    node._d_pending_original=None
    node._coherent_snapshot={};node.traffic={}
    node.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=5_000))
    node.target_speed_pub=SimpleNamespace(
        publish=lambda message:(speeds.append(message.data),order.append('zero')))
    node.sensor_guard=SimpleNamespace(matched=None,reason=lambda _now:'')
    node._d_source_wakeup=None;node._d_timing_trace=None
    node.stop_for_sensor=lambda reason:order.append('stop:'+reason)

    def raw_admission(owner,message):
        assert owner._d_tracking_hold.active is True
        assert speeds==[0.]
        order.append('raw')
    monkeypatch.setattr(PlanningNode,'sensor_frame_callback',raw_admission)
    status=dict(state='LOCALIZATION_UNAVAILABLE',source_stamp_ns=3_481,
                session_id='a'*32,published_ns=4_900)
    original=dict(schema_version=1,frame_id='map',status=status,points=[])

    DynamicPlanningNode.sensor_frame_callback(
        node,String(data=json.dumps(original)))

    assert order[:2]==['zero','raw']
    assert state.last_origin=='perception'
    assert state.highest_unready_source_ns==3_481
    assert node.traffic['ready'] is False
    assert node.traffic['reason']=='D_PERCEPTION_LOCALIZATION_UNAVAILABLE'
    assert state.begin_atomic_validation(_ready_snapshot(3_481)) is False
    assert state.begin_atomic_validation(_ready_snapshot(3_482)) is True


def test_unready_atomic_snapshot_holds_committed_path_at_zero_cap_without_return(
        monkeypatch):
    publisher, frame, emitted, _health, _atomic = _tagged_publisher()
    source_ns = time.time_ns()
    original, snapshot = _publish_unpaired(
        publisher, frame, emitted, source_ns, sequence=51)
    _original, atomic_snapshot = split_frame(pair_frame(original, snapshot))
    path = [(0.0, 3.5, 0.0), (80.0, 3.5, 0.0)]
    planner = _committed_planner(atomic_snapshot, path)
    committed = planner.dynamic
    state = TrackingHoldState()
    state.activate(atomic_snapshot, 'atomic', source_ns + 1)
    assert state.active is True
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.planner.return_clearance',
        lambda *_args, **_kwargs: (_ for _ in ()).throw(
            AssertionError('unready tracking must not enter RETURN planning')))

    result = planner.plan(
        [(0.0, 0.0, 0.0), (80.0, 0.0, 0.0)], [],
        (0.0, 3.5, 0.0), observation_valid=True,
        motion_authorized=True)

    assert result['points'] is path
    assert result['speed_cap'] == 0.0
    assert result['active'] is True
    assert planner.dynamic is committed
    assert planner.state == 'AVOID_HOLD'
    assert planner.return_commits == 0
    assert state.active is True
    assert state.publication_blocked is True
    assert planner.dynamic_debug['decision'] == 'WAIT_TRACKING_SOURCE'
    assert atomic_snapshot['reason'] == UNPAIRED


def test_active_and_validation_gate_positive_and_nan_but_preserve_nonempty_path():
    source_ns = time.time_ns()
    state = TrackingHoldState()
    speeds = []
    paths = []
    speed = _held_speed_publisher(state, speeds)
    path = SimpleNamespace(poses=[object(), object()])

    state.activate(_unready_snapshot(source_ns), 'atomic', source_ns + 1)
    paths.append(path)
    speed.publish(Float32(data=18.0))
    speed.publish(Float32(data=float('nan')))

    ready = _ready_snapshot(source_ns + 10_000_000)
    assert state.begin_atomic_validation(ready) is True
    assert state.active is False
    assert state.validation_required is True
    paths.append(path)
    speed.publish(Float32(data=20.0))
    speed.publish(Float32(data=float('nan')))

    assert paths == [path, path]
    assert all(value is path and value.poses for value in paths)
    assert speeds == [0.0, 0.0, 0.0, 0.0]
    assert state.publication_blocked is True
    assert state.clamped_nonzero_speeds == 4


def test_consecutive_unready_atomic_sources_advance_raw_clock_without_permission():
    publisher, frame, emitted, _health, atomic = _tagged_publisher()
    first_source = time.time_ns()
    sources = [first_source + offset for offset in
               (0, 10_000_000, 20_000_000, 30_000_000)]
    originals = []
    snapshots = []
    for sequence, source_ns in enumerate(sources, start=61):
        original, snapshot = _publish_unpaired(
            publisher, frame, emitted, source_ns, sequence)
        originals.append(original)
        snapshots.append(snapshot)

    assert len(atomic) == len(sources)
    atomic_rows = [split_frame(json.loads(message.data)) for message in atomic]
    assert [original for original, _snapshot in atomic_rows] == originals
    assert [original['status']['source_stamp_ns']
            for original, _snapshot in atomic_rows] == sources
    assert [snapshot['source_stamp_ns']
            for _original, snapshot in atomic_rows] == sources
    assert all(snapshot['ready'] is False and snapshot['reason'] == UNPAIRED
               for _original, snapshot in atomic_rows)
    assert [original['status']['obstacle_digest']
            for original, _snapshot in atomic_rows] == [
                _digest(sequence) for sequence in range(61, 65)]

    path = [(0.0, 3.5, 0.0), (80.0, 3.5, 0.0)]
    planner = _committed_planner(snapshots[0], path)
    positive_permissions = 0
    for snapshot in snapshots:
        planner.traffic_provider = lambda value=snapshot: value
        result = planner.plan(
            [(0.0, 0.0, 0.0), (80.0, 0.0, 0.0)], [],
            (0.0, 3.5, 0.0), observation_valid=True,
            motion_authorized=True)
        positive_permissions += int(result['speed_cap'] > 0.0)
        assert result['points'] is path
        assert result['speed_cap'] == 0.0
        assert planner.state == 'AVOID_HOLD'

    assert positive_permissions == 0
    assert planner.return_commits == 0


def test_unready_atomic_zero_precedes_raw_source_admission(monkeypatch):
    publisher, frame, emitted, _health, _atomic = _tagged_publisher()
    source_ns = time.time_ns()
    original, snapshot = _publish_unpaired(
        publisher, frame, emitted, source_ns, sequence=71)
    events = []
    node = DynamicPlanningNode.__new__(DynamicPlanningNode)
    node.d_snapshot_wire_format = 'json'
    node._coherent_snapshot = {}
    node.traffic = {}
    node._advance_identity_recovery = lambda _tracks: None
    node._d_tracking_hold = TrackingHoldState()
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        nanoseconds=source_ns + 5_000_000))
    node.target_speed_pub = _held_speed_publisher(
        node._d_tracking_hold,
        SimpleNamespace(append=lambda value: events.append(('target', value))))

    def admit_raw(owner, message):
        events.append(('raw_admission', json.loads(message.data)))

    monkeypatch.setattr(PlanningNode, 'sensor_frame_callback', admit_raw)
    DynamicPlanningNode.sensor_frame_callback(node, String(
        data=json.dumps(pair_frame(original, snapshot))))

    assert events[0] == ('target', 0.0)
    assert events[1] == ('raw_admission', original)
    assert len(events) == 2
    assert node.traffic['source_stamp_ns'] == source_ns
    assert node.traffic['ready'] is False
    assert node.traffic['reason'] == UNPAIRED
    assert node._d_tracking_hold.active is True
    assert node._d_tracking_hold.last_origin == 'atomic'
    assert node._d_tracking_hold.last_source_ns == source_ns


def test_ready_tracker_session_change_zeroes_before_raw_and_revalidates_new_session(
        monkeypatch):
    old_source = 100
    changed_source = 200
    old_session = 'tracker-session-A'
    new_session = 'tracker-session-B'
    state = TrackingHoldState()
    events = []
    node = DynamicPlanningNode.__new__(DynamicPlanningNode)
    node.d_snapshot_wire_format = 'json'
    node._coherent_snapshot = _ready_snapshot(old_source, old_session)
    node.traffic = node._coherent_snapshot
    node._advance_identity_recovery = lambda _tracks: None
    node._d_tracking_hold = state
    node._d_normal_outputs = None
    node._d_pending_original = None
    node.sensor_guard = SimpleNamespace(
        matched=[_raw_frame(old_source, old_source)['status']],
        reason=lambda _now: '')
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        nanoseconds=1_000_000_000))
    node.target_speed_pub = _held_speed_publisher(
        state, SimpleNamespace(
            append=lambda value: events.append(('target', value))))
    node._d_source_wakeup = None
    node._d_timing_trace = None

    def admit_raw(owner, message):
        original = json.loads(message.data)
        events.append(('raw', original['status']['source_stamp_ns']))
        owner.sensor_guard.matched = [original['status']]

    monkeypatch.setattr(PlanningNode, 'sensor_frame_callback', admit_raw)

    changed = _ready_snapshot(changed_source, new_session)
    DynamicPlanningNode.sensor_frame_callback(node, String(data=json.dumps(
        pair_frame(_raw_frame(changed_source, changed_source), changed))))

    assert events[:2] == [('target', 0.0), ('raw', changed_source)]
    assert state.active is True
    assert state.publication_blocked is True
    assert state.last_origin == 'atomic_session_change'
    assert state.last_reason == 'D_TRACKER_SESSION_CHANGED'
    assert state.held_session == new_session
    assert state.highest_unready_source_ns == changed_source
    assert state.validation_source_ns is None
    assert state.released_source_ns is None
    assert node.traffic['source_stamp_ns'] == changed_source
    assert node.traffic['ready'] is False
    assert node.traffic['reason'] == 'D_TRACKING_READY_BELOW_HOLD_WATERMARK'

    fresh_source = changed_source + 1
    fresh = _ready_snapshot(fresh_source, new_session)
    DynamicPlanningNode.sensor_frame_callback(node, String(data=json.dumps(
        pair_frame(_raw_frame(fresh_source, fresh_source), fresh))))

    assert events[-1] == ('raw', fresh_source)
    assert state.active is False
    assert state.validation_required is True
    assert state.validation_source_ns == fresh_source
    assert state.validation_session == new_session
    assert state.released_source_ns is None
    assert node.traffic == fresh


def test_newer_unready_health_cannot_be_released_by_older_ready_atomic():
    source_ns = time.time_ns()
    state = TrackingHoldState()
    newer = _unready_snapshot(source_ns + 20_000_000)
    state.activate(newer, 'health', source_ns + 21_000_000)

    older_ready = _ready_snapshot(source_ns + 10_000_000)
    assert state.begin_atomic_validation(older_ready) is False
    assert state.active is True
    assert state.validation_required is False
    assert state.publication_blocked is True
    assert state.last_origin == 'health'
    assert state.highest_unready_source_ns == newer['source_stamp_ns']
    assert state.released_source_ns is None


def test_newer_ready_atomic_needs_one_clamped_full_plan_before_motion(
        monkeypatch):
    source_ns = time.time_ns()
    ready_source = source_ns + 10_000_000
    state = TrackingHoldState()
    state.activate(_unready_snapshot(source_ns), 'health', source_ns + 1)
    ready = _ready_snapshot(ready_source)
    speeds = []
    calls = []
    budget = _Budget()
    planner = SimpleNamespace(
        dynamic=None, state='NORMAL', lateral_admission_allowed=True)
    node = SimpleNamespace(
        _d_tracking_hold=state,
        _d_waiting_for_validation_source=False,
        _d_deadline_state={},
        _d_follow_before_optional=False,
        _d_plan_costs={'normal': budget},
        _sensor_resume_validation=False,
        _validation_pending_stamp_ns=None,
        avoidance_planner=planner,
        traffic=dict(ready=True, source_stamp_ns=ready_source,
                     tracker_session_id='tracker-session', tracks=[]),
        sensor_guard=SimpleNamespace(
            matched=[dict(source_stamp_ns=ready_source)]),
        sensor_reason=lambda _now: '',
        get_parameter=lambda _name: SimpleNamespace(value=False),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
            nanoseconds=ready_source + 1_000_000)),
        drain_d_inputs=lambda: None,
        _advance_rear_decode=lambda _required: None,
    )
    node.target_speed_pub = _held_speed_publisher(state, speeds)

    assert DynamicPlanningNode._begin_tracking_hold_validation(node, ready)
    assert state.active is False
    assert state.validation_required is True
    assert state.released_source_ns is None

    monkeypatch.setattr(
        PlanningNode, 'drain_atomic_vehicle_state', lambda _owner: None)
    monkeypatch.setattr(
        PlanningNode, 'drain_atomic_sensor', lambda _owner: None)

    def full_plan(owner):
        calls.append(state.snapshot())
        owner.target_speed_pub.publish(Float32(data=18.0))
        return 'planned'

    monkeypatch.setattr(PlanningNode, 'plan', full_plan)

    assert DynamicPlanningNode.plan_with_deadline(node) == 'planned'
    first_cycle_end = len(speeds)
    assert calls[0]['validation_required'] is True
    assert speeds == [0.0, 0.0]
    assert state.validation_required is False
    assert state.released_source_ns == ready_source
    assert state.validation_cycles == 1

    assert DynamicPlanningNode.plan_with_deadline(node) == 'planned'
    assert speeds[:first_cycle_end] == [0.0, 0.0]
    assert speeds[first_cycle_end:] == [18.0]
    assert calls[1]['positive_permission'] is True
    assert state.clamped_nonzero_speeds == 1
    assert len(budget.costs) == 2


def test_new_unready_during_validation_invalidates_old_finish_and_keeps_zero():
    session = 'tracker-session'
    state = TrackingHoldState()
    speeds = []
    speed = _held_speed_publisher(state, speeds)
    state.activate(_unready_snapshot(200, session), 'health', 200)
    assert state.begin_atomic_validation(
        _ready_snapshot(201, session)) is True
    validation_generation = state.validation_generation

    state.activate(_unready_snapshot(202, session), 'atomic', 202)
    speed.publish(Float32(data=18.0))

    assert state.generation > validation_generation
    assert state.active is True
    assert state.validation_required is False
    assert state.highest_unready_source_ns == 202
    assert state.finish_validation(201, session) is False
    assert state.released_source_ns is None
    assert state.publication_blocked is True
    assert speeds == [0.0]
    assert state.clamped_nonzero_speeds == 1


def test_older_unready_health_does_not_pollute_coherent_ready_traffic_or_hold():
    publisher, frame, emitted, health, _atomic = _tagged_publisher()
    older_source = time.time_ns()
    original, _snapshot = _publish_unpaired(
        publisher, frame, emitted, older_source, sequence=81)
    older_health = json.loads(health[0].data)
    coherent_source = older_source + 20_000_000
    coherent = _ready_snapshot(coherent_source)
    state = TrackingHoldState()
    node = DynamicPlanningNode.__new__(DynamicPlanningNode)
    node._d_input_lock = threading.RLock()
    node._d_health_ns = 0
    node._coherent_snapshot = coherent
    node.traffic = coherent
    node.sensor_guard = SimpleNamespace(matched=[dict(
        original['status'], source_stamp_ns=coherent_source)])
    node._d_tracking_hold = state

    DynamicPlanningNode.tracks(
        node, String(data=json.dumps(older_health)))

    assert node.traffic is coherent
    assert node.traffic['ready'] is True
    assert state.active is False
    assert state.validation_required is False
    assert state.stale_health_ignored == 1
    assert state.last_stale_health_source_ns == older_source
    assert state.events == 0


def test_independent_health_ingress_zeroes_before_serialized_planning():
    source_ns = 200
    state = TrackingHoldState()
    emergency = []
    late = []
    node = DynamicPlanningNode.__new__(DynamicPlanningNode)
    node._d_tracking_hold = state
    node._d_tracking_stop_ingress_lock = threading.Lock()
    node._d_tracking_stop_ingress_ns = 0
    node._d_tracking_stop_ingress_received = 0
    node._d_tracking_stop_ingress_zeroes = 0
    node._d_tracking_stop_ingress_stale = 0
    node._coherent_snapshot = _ready_snapshot(100)
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        nanoseconds=250))
    node._d_tracking_emergency_speed_pub = SimpleNamespace(
        publish=lambda message: emergency.append(message.data))

    DynamicPlanningNode._tracking_health_stop_ingress(
        node, String(data=json.dumps(_unready_snapshot(source_ns))))

    assert emergency == [0.0]
    assert state.active is True
    assert state.publication_blocked is True
    assert state.last_origin == 'health_ingress'
    assert state.highest_unready_source_ns == source_ns
    assert node._d_tracking_stop_ingress_received == 1
    assert node._d_tracking_stop_ingress_zeroes == 1
    guarded = _held_speed_publisher(state, late)
    guarded.publish(Float32(data=30.0))
    assert late == [0.0]
    assert state.clamped_nonzero_speeds == 1


def test_independent_health_ingress_keeps_raw_normal_motion_open():
    source_ns = 200
    state = TrackingHoldState()
    emergency = []
    node = DynamicPlanningNode.__new__(DynamicPlanningNode)
    node._d_tracking_hold = state
    node._d_tracking_stop_ingress_lock = threading.Lock()
    node._d_tracking_stop_ingress_ns = 0
    node._d_tracking_stop_ingress_received = 0
    node._d_tracking_stop_ingress_zeroes = 0
    node._d_tracking_stop_ingress_stale = 0
    node._coherent_snapshot = _ready_snapshot(100)
    node.avoidance_planner = SimpleNamespace(state='NORMAL')
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        nanoseconds=250))
    node._d_tracking_emergency_speed_pub = SimpleNamespace(
        publish=lambda message: emergency.append(message.data))

    DynamicPlanningNode._tracking_health_stop_ingress(
        node, String(data=json.dumps(_unready_snapshot(source_ns))))

    assert emergency == []
    assert state.active is True
    assert state.lateral_permission_blocked is True
    assert state.stop_required is False
    assert state.publication_blocked is False
    assert state.highest_unready_source_ns == source_ns
    assert node._d_tracking_stop_ingress_received == 1
    assert node._d_tracking_stop_ingress_zeroes == 0


def test_independent_health_ingress_ignores_older_same_session_fault():
    state = TrackingHoldState()
    emergency = []
    node = DynamicPlanningNode.__new__(DynamicPlanningNode)
    node._d_tracking_hold = state
    node._d_tracking_stop_ingress_lock = threading.Lock()
    node._d_tracking_stop_ingress_ns = 0
    node._d_tracking_stop_ingress_received = 0
    node._d_tracking_stop_ingress_zeroes = 0
    node._d_tracking_stop_ingress_stale = 0
    node._coherent_snapshot = _ready_snapshot(200)
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        nanoseconds=300))
    node._d_tracking_emergency_speed_pub = SimpleNamespace(
        publish=lambda message: emergency.append(message.data))
    older = _unready_snapshot(100)
    older['published_ns'] = 250

    DynamicPlanningNode._tracking_health_stop_ingress(
        node, String(data=json.dumps(older)))

    assert emergency == []
    assert state.active is False
    assert node._d_tracking_stop_ingress_received == 1
    assert node._d_tracking_stop_ingress_zeroes == 0
    assert node._d_tracking_stop_ingress_stale == 1


def test_serialized_normal_owner_reopens_only_after_ingress_zero():
    state = TrackingHoldState()
    value = _unready_snapshot(200)
    state.activate(value, 'health_ingress', 201, stop_required=True)
    speeds = []
    node = DynamicPlanningNode.__new__(DynamicPlanningNode)
    node._d_input_lock = threading.RLock()
    node._d_health_ns = 0
    node._coherent_snapshot = _ready_snapshot(100)
    node.traffic = node._coherent_snapshot
    node.sensor_guard = SimpleNamespace(matched=[dict(source_stamp_ns=200)])
    node._d_tracking_hold = state
    node.avoidance_planner = SimpleNamespace(dynamic=None, state='NORMAL')
    node._d_normal_outputs = None
    node._d_pending_original = None
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        nanoseconds=250))
    node.target_speed_pub = _held_speed_publisher(state, speeds)

    DynamicPlanningNode.tracks(node, String(data=json.dumps(value)))

    assert state.active is True
    assert state.stop_required is False
    assert state.publication_blocked is False
    assert node.traffic['ready'] is False
    assert node.traffic['source_stamp_ns'] == 200
    assert speeds == []


def test_delayed_ready_atomic_below_newer_health_watermark_admits_only_raw(
        monkeypatch):
    """Raw freshness may advance, but an older derived result grants nothing."""
    session = 'tracker-session'
    state = TrackingHoldState()
    speeds = []
    admitted_sources = []
    initial_source = 149
    initial = _ready_snapshot(initial_source, session)
    initial_status = _raw_frame(initial_source, 149)['status']
    node = DynamicPlanningNode.__new__(DynamicPlanningNode)
    node.d_snapshot_wire_format = 'json'
    node._d_input_lock = threading.RLock()
    node._d_health_ns = 0
    node._coherent_snapshot = initial
    node.traffic = initial
    node._d_tracking_hold = state
    node.sensor_guard = SimpleNamespace(
        matched=[initial_status], reason=lambda _now: '')
    node._advance_identity_recovery = lambda _tracks: None
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        nanoseconds=1_000_000_000))
    node.target_speed_pub = _held_speed_publisher(state, speeds)

    newer_unready_health = _unready_snapshot(200, session)
    DynamicPlanningNode.tracks(node, String(
        data=json.dumps(newer_unready_health)))

    assert state.active is True
    assert state.validation_required is False
    assert state.last_origin == 'health'
    assert state.highest_unready_source_ns == 200
    assert node.traffic['ready'] is False
    assert speeds == [0.0]

    def admit_raw(owner, message):
        original = json.loads(message.data)
        admitted_sources.append(original['status']['source_stamp_ns'])
        owner.sensor_guard.matched = [original['status']]

    monkeypatch.setattr(PlanningNode, 'sensor_frame_callback', admit_raw)
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.planner.return_clearance',
        lambda *_args, **_kwargs: (_ for _ in ()).throw(
            AssertionError('older ready atomic must not plan RETURN')))

    delayed_source = 150
    delayed_original = _raw_frame(delayed_source, 150)
    delayed_ready = _ready_snapshot(delayed_source, session)
    DynamicPlanningNode.sensor_frame_callback(node, String(
        data=json.dumps(pair_frame(delayed_original, delayed_ready))))

    assert admitted_sources == [delayed_source]
    assert node.sensor_guard.matched[0]['source_stamp_ns'] == delayed_source
    assert node.traffic['source_stamp_ns'] == delayed_source
    assert node.traffic['ready'] is False
    assert node.traffic['reason'] == 'D_TRACKING_READY_BELOW_HOLD_WATERMARK'
    assert state.active is True
    assert state.validation_required is False
    assert state.highest_unready_source_ns == 200

    committed_path = [(0.0, 3.5, 0.0), (80.0, 3.5, 0.0)]
    planner = _committed_planner(node.traffic, committed_path)
    committed = planner.dynamic
    dynamic_pose = object()
    planner.dynamic_pose = dynamic_pose
    result = planner.plan(
        [(0.0, 0.0, 0.0), (80.0, 0.0, 0.0)], [],
        (79.9, 3.5, 0.0), observation_valid=True,
        motion_authorized=True)

    assert result['points'] is committed_path
    assert result['speed_cap'] == 0.0
    assert planner.dynamic is committed
    assert planner.dynamic_pose is dynamic_pose
    assert planner.state == 'AVOID_HOLD'
    assert planner.return_commits == 0

    fresh_source = 201
    fresh_original = _raw_frame(fresh_source, 201)
    fresh_ready = _ready_snapshot(fresh_source, session)
    DynamicPlanningNode.sensor_frame_callback(node, String(
        data=json.dumps(pair_frame(fresh_original, fresh_ready))))

    assert admitted_sources == [delayed_source, fresh_source]
    assert node.traffic == fresh_ready
    assert node.traffic is node._coherent_snapshot
    assert node.traffic['ready'] is True
    assert state.active is False
    assert state.validation_required is True
    assert state.validation_source_ns == fresh_source
    assert state.validation_session == session
    assert state.released_source_ns is None


def test_different_session_cannot_bypass_global_unready_source_watermark(
        monkeypatch):
    health_session = 'tracker-session-B'
    atomic_session = 'tracker-session-A'
    state = TrackingHoldState()
    speeds = []
    admitted_sources = []
    initial = _ready_snapshot(99, atomic_session)
    node = DynamicPlanningNode.__new__(DynamicPlanningNode)
    node.d_snapshot_wire_format = 'json'
    node._d_input_lock = threading.RLock()
    node._d_health_ns = 0
    node._coherent_snapshot = initial
    node.traffic = initial
    node._d_tracking_hold = state
    node.sensor_guard = SimpleNamespace(
        matched=[_raw_frame(99, 99)['status']], reason=lambda _now: '')
    node._advance_identity_recovery = lambda _tracks: None
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        nanoseconds=1_000_000_000))
    node.target_speed_pub = _held_speed_publisher(state, speeds)

    DynamicPlanningNode.tracks(node, String(data=json.dumps(
        _unready_snapshot(200, health_session))))

    assert state.active is True
    assert state.held_session == health_session
    assert state.highest_unready_source_ns == 200
    assert speeds == [0.0]

    def admit_raw(owner, message):
        original = json.loads(message.data)
        admitted_sources.append(original['status']['source_stamp_ns'])
        owner.sensor_guard.matched = [original['status']]

    monkeypatch.setattr(PlanningNode, 'sensor_frame_callback', admit_raw)
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.planner.return_clearance',
        lambda *_args, **_kwargs: (_ for _ in ()).throw(
            AssertionError('different session cannot bypass RETURN hold')))

    delayed_ready = _ready_snapshot(100, atomic_session)
    DynamicPlanningNode.sensor_frame_callback(node, String(data=json.dumps(
        pair_frame(_raw_frame(100, 100), delayed_ready))))

    assert admitted_sources == [100]
    assert node.traffic['source_stamp_ns'] == 100
    assert node.traffic['tracker_session_id'] == atomic_session
    assert node.traffic['ready'] is False
    assert node.traffic['reason'] == 'D_TRACKING_READY_BELOW_HOLD_WATERMARK'
    assert state.active is True
    assert state.validation_required is False
    assert state.begin_atomic_validation(delayed_ready) is False
    assert state.finish_validation(100, atomic_session) is False
    node.target_speed_pub.publish(Float32(data=18.0))
    assert speeds == [0.0, 0.0]

    committed_path = [(0.0, 3.5, 0.0), (80.0, 3.5, 0.0)]
    planner = _committed_planner(node.traffic, committed_path)
    committed = planner.dynamic
    dynamic_pose = object()
    planner.dynamic_pose = dynamic_pose
    result = planner.plan(
        [(0.0, 0.0, 0.0), (80.0, 0.0, 0.0)], [],
        (79.9, 3.5, 0.0), observation_valid=True,
        motion_authorized=True)

    assert result['points'] is committed_path
    assert result['speed_cap'] == 0.0
    assert planner.dynamic is committed
    assert planner.dynamic_pose is dynamic_pose
    assert planner.state == 'AVOID_HOLD'
    assert planner.return_commits == 0

    fresh_ready = _ready_snapshot(201, atomic_session)
    DynamicPlanningNode.sensor_frame_callback(node, String(data=json.dumps(
        pair_frame(_raw_frame(201, 201), fresh_ready))))

    assert admitted_sources == [100, 201]
    assert node.traffic == fresh_ready
    assert node.traffic['ready'] is True
    assert state.active is False
    assert state.validation_required is True
    assert state.validation_source_ns == 201
    assert state.validation_session == atomic_session
    assert state.released_source_ns is None


def test_delayed_ready_cannot_replace_inflight_validation_watermark(
        monkeypatch):
    session_a = 'tracker-session-A'
    session_b = 'tracker-session-B'
    state = TrackingHoldState()
    state.activate(_unready_snapshot(200, session_a), 'health', 200)
    assert state.begin_atomic_validation(
        _ready_snapshot(201, session_a)) is True
    validation_generation = state.validation_generation
    committed_path = [(0.0, 3.5, 0.0), (80.0, 3.5, 0.0)]
    planner = _committed_planner(
        _ready_snapshot(201, session_a), committed_path)
    committed = planner.dynamic
    dynamic_pose = object()
    planner.dynamic_pose = dynamic_pose
    planner.lateral_admission_allowed = True
    speeds = []
    admitted = []
    plan_results = []
    budget = _Budget()
    node = DynamicPlanningNode.__new__(DynamicPlanningNode)
    node.d_snapshot_wire_format = 'json'
    node._d_tracking_hold = state
    node._coherent_snapshot = _ready_snapshot(201, session_a)
    node.traffic = node._coherent_snapshot
    node.sensor_guard = SimpleNamespace(
        matched=[_raw_frame(201, 201)['status']], reason=lambda _now: '')
    node._advance_identity_recovery = lambda _tracks: None
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        nanoseconds=1_000_000_000))
    node.target_speed_pub = _held_speed_publisher(state, speeds)
    node.avoidance_planner = planner
    node._d_waiting_for_validation_source = False
    node._d_deadline_state = {}
    node._d_follow_before_optional = False
    node._d_plan_costs = {'active': budget}
    node._sensor_resume_validation = False
    node._validation_pending_stamp_ns = None
    node.drain_d_inputs = lambda: None
    node._advance_rear_decode = lambda _required: None
    node.coverage = lambda: {}
    node.sensor_reason = lambda _now: ''
    node.get_parameter = lambda _name: SimpleNamespace(value=False)

    def admit_raw(owner, message):
        original = json.loads(message.data)
        admitted.append(original['status']['source_stamp_ns'])
        owner.sensor_guard.matched = [original['status']]

    def full_clamped_plan(owner):
        result = owner.avoidance_planner.plan(
            [(0.0, 0.0, 0.0), (80.0, 0.0, 0.0)], [],
            (79.9, 3.5, 0.0), observation_valid=True,
            motion_authorized=True)
        plan_results.append(result)
        owner.target_speed_pub.publish(Float32(data=result['speed_cap']))
        return result

    monkeypatch.setattr(PlanningNode, 'sensor_frame_callback', admit_raw)
    monkeypatch.setattr(
        PlanningNode, 'drain_atomic_vehicle_state', lambda _owner: None)
    monkeypatch.setattr(
        PlanningNode, 'drain_atomic_sensor', lambda _owner: None)
    monkeypatch.setattr(PlanningNode, 'plan', full_clamped_plan)
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.planner.return_clearance',
        lambda *_args, **_kwargs: (_ for _ in ()).throw(
            AssertionError('superseded validation cannot plan RETURN')))

    delayed = ((200, session_a), (201, session_b))
    for index, (source, session) in enumerate(delayed, start=1):
        ready = _ready_snapshot(source, session)
        DynamicPlanningNode.sensor_frame_callback(node, String(
            data=json.dumps(pair_frame(_raw_frame(source, 300 + index), ready))))

        assert admitted[-1] == source
        assert node.traffic['source_stamp_ns'] == source
        assert node.traffic['tracker_session_id'] == session
        assert node.traffic['ready'] is False
        assert (node.traffic['reason'] ==
                'D_TRACKING_READY_BELOW_VALIDATION_WATERMARK')
        assert state.active is False
        assert state.validation_required is True
        assert state.validation_source_ns == 201
        assert state.validation_session == session_a
        assert state.validation_generation == validation_generation

        result = DynamicPlanningNode.plan_with_deadline(node)
        assert result is plan_results[-1]
        assert result['points'] is committed_path
        assert result['speed_cap'] == 0.0
        assert planner.dynamic is committed
        assert planner.dynamic_pose is dynamic_pose
        assert planner.state == 'AVOID_HOLD'
        assert planner.return_commits == 0
        assert state.validation_required is True
        assert state.validation_source_ns == 201
        assert state.validation_session == session_a
        assert state.validation_cycles == 0
        assert state.released_source_ns is None

    assert admitted == [200, 201]
    assert speeds == [0.0, 0.0, 0.0, 0.0]

    fresh = _ready_snapshot(202, session_a)
    DynamicPlanningNode.sensor_frame_callback(node, String(data=json.dumps(
        pair_frame(_raw_frame(202, 303), fresh))))

    assert admitted == [200, 201, 202]
    assert node.traffic == fresh
    assert node.traffic['ready'] is True
    assert state.active is False
    assert state.validation_required is True
    assert state.validation_source_ns == 202
    assert state.validation_session == session_a
    assert state.validation_generation == validation_generation
    assert state.validation_cycles == 0
    assert state.released_source_ns is None

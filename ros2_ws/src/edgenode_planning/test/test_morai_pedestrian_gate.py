from morai_ros2_msgs.msg import ObjectStatus, ObjectStatusList
from rclpy.time import Time

from edgenode_planning.morai_pedestrian_gate import MoraiPedestrianGate


START = 10_000_000_000
STEP = 200_000_000
PATH = [(0, 0), (10, 0), (10, 10)]


def snapshot(now, *actors, frame='ObjectInfo'):
    msg = ObjectStatusList()
    msg.header.frame_id = frame
    msg.header.stamp = Time(nanoseconds=now).to_msg()
    for actor_id, x, y in actors:
        actor = ObjectStatus(unique_id=actor_id)
        actor.position.x = float(x)
        actor.position.y = float(y)
        msg.pedestrian_list.append(actor)
    msg.num_of_pedestrian = len(actors)
    return msg


def camera(stamp, detected=False):
    return dict(source_stamp_ns=stamp, schema=1, model_connected=True,
                full_frame_status='EVALUATED',
                status='OK' if detected else 'NO_DETECTIONS',
                detections=[{}] if detected else [])


def evaluate(gate, now, **overrides):
    params = dict(now=now, route='route-a', path=PATH, pose=(0, 0, 0), pose_stamp=now)
    params.update(overrides)
    return gate.stop_required(**params)


def observe(gate, now, *actors, detected=False):
    gate.record_objects(snapshot(now, *actors), now)
    gate.record_camera(camera(now, detected=detected), now)
    return evaluate(gate, now)


def test_empty_path_drives_after_continuous_clearance():
    gate = MoraiPedestrianGate('ObjectInfo')
    assert evaluate(gate, START)
    for i in range(5):
        assert observe(gate, START + i * STEP)
    assert not observe(gate, START + 5 * STEP)


def test_crossing_stops_and_requires_observed_exit():
    gate = MoraiPedestrianGate('ObjectInfo')
    for i in range(6):
        observe(gate, START + i * STEP)
    now = START + 6 * STEP

    # Inner corner of the active path, even when YOLO misses the person.
    assert observe(gate, now, (1, 9, 8), (2, 5, 3))
    assert observe(gate, now + STEP, (2, 5, 3))
    assert observe(gate, now + 2 * STEP, (1, 7, 8), (2, 5, 3))
    assert observe(gate, now + 3 * STEP, (2, 5, 3))

    # A single outside sample followed by a dropped actor didn't clear the latch.
    for i in range(4, 9):
        assert observe(gate, now + i * STEP, (1, 7, 8), (2, 5, 3), detected=True)
    assert not observe(gate, now + 9 * STEP, (1, 7, 8), (2, 5, 3), detected=True)


def test_sensor_loss_bad_frame_replay_and_route_change_hold_stop():
    gate = MoraiPedestrianGate('ObjectInfo')
    for i in range(6):
        observe(gate, START + i * STEP)
    now = START + 6 * STEP
    assert evaluate(gate, now, route='route-b')
    gate.record_objects(snapshot(now, frame='wrong'), now)
    assert evaluate(gate, now)
    gate.record_objects(snapshot(now), now)
    gate.record_objects(snapshot(now, (1, 5, 0)), now)  # conflicting same-stamp contents
    assert gate.objects is None
    assert evaluate(gate, now)
    gate.record_objects(snapshot(now), now)
    assert evaluate(gate, now + 2 * STEP)  # stale camera
    gate.record_camera(camera(now + 3 * STEP), now + 3 * STEP)
    assert evaluate(gate, now + 3 * STEP)  # stale native list
    assert evaluate(gate, now + 3 * STEP, pose_stamp=None)


def test_unconfirmed_frame_and_camera_disagreement_hold_stop():
    unconfigured = MoraiPedestrianGate('')
    gate = MoraiPedestrianGate('ObjectInfo')
    for i in range(7):
        now = START + i * STEP
        assert observe(unconfigured, now)
        assert observe(gate, now, detected=True)


def test_identical_object_retransmissions_do_not_reset_or_extend_clearance():
    gate = MoraiPedestrianGate('ObjectInfo')
    for i in range(6):
        now = START + i * STEP
        observe(gate, now)
        gate.record_objects(snapshot(now), now)
    assert not evaluate(gate, now)
    gate.record_camera(camera(now + 3 * STEP), now + 3 * STEP)
    gate.record_objects(snapshot(now), now + 3 * STEP)
    assert evaluate(gate, now + 3 * STEP)

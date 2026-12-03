import pickle
from types import SimpleNamespace

from edgenode_static20_experiment.entry_search import (
    ENTRY_RESULT_FIELDS,EntrySearch,bind_owner_road_area,
    compact_entry_snapshot,reference_tracking_error)


def snapshot_with_map_payload(size=200_000):
    corridor=SimpleNamespace(source='verified-map',payload=b'x'*size)
    pair=SimpleNamespace(road_area=corridor)
    values={name:None for name in ENTRY_RESULT_FIELDS}
    values.update(config='config',candidates=(),_entry_context={},left_lane=(),
        right_lane=(),candidate_lane_batches=1,selected='selected',pair=pair,
        _road_area=corridor,_original=(),_entry_wait_path=(),
        _entry_wait_origin=None,_entry_wait_retry=False,_strategy='lane',
        _maneuver_selection=None,state='AVOID_ENTRY')
    return SimpleNamespace(network=SimpleNamespace(road_corridor=corridor),
        **values),corridor


def test_integrated_shared_geometry_executor_keeps_owner_lifecycle():
    class Shared:
        def __init__(self):self.shutdown_calls=[]
        def shutdown(self,**kwargs):self.shutdown_calls.append(kwargs)
    executor=Shared();search=EntrySearch(executor,shutdown_executor=False)
    search.close()
    assert executor.shutdown_calls==[]


def test_native_exhaustion_hint_survives_only_the_same_entry_episode():
    class Shared:
        def shutdown(self,**kwargs):pass
    search=EntrySearch(Shared(),shutdown_executor=False)
    search._episode_native_lane_exhausted=True
    search.cancel(reset_episode=False)
    assert search._episode_native_lane_exhausted
    search.cancel(reset_episode=True)
    assert not search._episode_native_lane_exhausted


def test_reference_tracking_error_uses_the_live_validated_guide():
    reference=((0.,0.,0.),(5.,0.,0.),(10.,0.,0.))
    assert reference_tracking_error(reference,(2.,.14,0.))==.14
    assert reference_tracking_error(reference,(2.,.41,0.))==.41


def test_worker_result_drops_full_map_and_rebinds_exact_owner_corridor():
    original,corridor=snapshot_with_map_payload()
    compact=compact_entry_snapshot(original)
    assert not hasattr(compact,'network')
    assert compact._road_area is None and compact.pair.road_area is None
    assert len(pickle.dumps(compact))<len(pickle.dumps(original))/10
    owner_corridor=SimpleNamespace(source='verified-map',payload=b'owner')
    owner=SimpleNamespace(network=SimpleNamespace(road_corridor=owner_corridor))
    bind_owner_road_area(compact,owner)
    assert compact._road_area is owner_corridor
    assert compact.pair.road_area is owner_corridor
    assert compact._road_area is not corridor


def test_owner_corridor_identity_mismatch_is_rejected():
    compact=compact_entry_snapshot(snapshot_with_map_payload()[0])
    owner=SimpleNamespace(network=SimpleNamespace(
        road_corridor=SimpleNamespace(source='different-map')))
    try:bind_owner_road_area(compact,owner)
    except ValueError as error:assert 'identity changed' in str(error)
    else:raise AssertionError('mismatched owner corridor was accepted')

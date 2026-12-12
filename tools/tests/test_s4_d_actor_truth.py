from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from s4_d_actor_truth import ActorTruthClockError, source_timestamp_ns, time_matched_inventory


class Clock:
    def __init__(self, values): self.values = iter(values)
    def __call__(self): return next(self.values)


def inventory(ns):
    return {'timestamp': str(ns//1000), 'states': []}


def test_microsecond_sdk_timestamp_is_restored_to_nanoseconds():
    assert source_timestamp_ns(inventory(1_795_000_000_123_000_000)) == 1_795_000_000_123_000_000


def test_fresh_first_snapshot_needs_no_retry():
    calls=[]
    waits=[]
    def call(service,method,request):
        calls.append((service,method,request));return inventory(1_000_000_000)
    value,interval,proof=time_matched_inventory(
        call,Clock([950_000_000,1_050_000_000]),{},wait_for_retry=waits.append)
    assert value['states']==[] and interval==[950_000_000,1_050_000_000]
    assert proof['selected_attempt']==1 and len(calls)==1 and waits==[]


def test_stale_snapshot_is_retried_and_every_attempt_is_preserved():
    values=iter([inventory(700_000_000),inventory(1_200_000_000)])
    def call(*_):return next(values)
    waits=[]
    _,interval,proof=time_matched_inventory(call,Clock([
        950_000_000,1_050_000_000,1_150_000_000,1_250_000_000]),{},
        wait_for_retry=waits.append)
    assert interval==[1_150_000_000,1_250_000_000]
    assert proof['selected_attempt']==2 and len(proof['attempts'])==2
    assert proof['attempts'][0]['midpoint_error_s']==.3
    assert proof['attempts'][0]['new_source_candidate'] is True
    assert proof['attempts'][1]['new_source_candidate'] is True
    assert waits==[.02]


def test_same_stale_source_is_waited_for_and_rejected_without_relaxing_limit():
    waits=[]
    def call(*_):return inventory(700_000_000)
    with pytest.raises(RuntimeError,match='unchanged 0.15s'):
        time_matched_inventory(
            call,Clock([value for index in range(7)
                        for value in (950_000_000+index*20_000_000,
                                      1_050_000_000+index*20_000_000)]),{},
            wait_for_retry=waits.append)
    assert waits==pytest.approx([.02]*6)
    assert sum(waits)==pytest.approx(.12)


def test_changed_but_stale_sources_still_reject():
    sources=iter(inventory(value) for value in (
        700_000_000,720_000_000,740_000_000,760_000_000,
        780_000_000,800_000_000,820_000_000))
    with pytest.raises(RuntimeError,match='unchanged 0.15s'):
        time_matched_inventory(
            lambda *_:next(sources),
            Clock([value for index in range(7)
                   for value in (950_000_000+index*20_000_000,
                                 1_050_000_000+index*20_000_000)]),{},
            wait_for_retry=lambda _:None)


def test_regressed_source_is_recorded_but_not_a_new_candidate():
    sources=iter([inventory(700_000_000),inventory(600_000_000),
                  inventory(1_200_000_000)])
    _,_,proof=time_matched_inventory(
        lambda *_:next(sources),Clock([
            950_000_000,1_050_000_000,1_050_000_000,1_150_000_000,
            1_150_000_000,1_250_000_000]),{},wait_for_retry=lambda _:None)
    assert proof['attempts'][1]['source_regression'] is True
    assert proof['attempts'][1]['new_source_candidate'] is False
    assert proof['unique_source_candidates']==2


def test_retry_wait_callback_can_keep_ros_supervision_spinning():
    sources=iter([inventory(700_000_000),inventory(1_200_000_000)])
    spun=[]
    _,_,proof=time_matched_inventory(
        lambda *_:next(sources),
        Clock([950_000_000,1_050_000_000,1_150_000_000,1_250_000_000]),{},
        wait_for_retry=spun.append)
    assert spun==[.02]
    assert proof['configured_retry_wait_total_s']==.02
    assert proof['hard_limit_s']==.15


def test_actual_r6_cached_frame_shape_waits_for_the_next_source():
    stale=1_795_532_183_403_845_000
    advanced=1_795_532_183_611_000_000
    sources=iter([inventory(stale),inventory(stale),inventory(advanced)])
    clock=Clock([
        1_795_532_183_576_420_795,1_795_532_183_582_034_679,
        1_795_532_183_602_088_352,1_795_532_183_604_549_630,
        1_795_532_183_624_644_954,1_795_532_183_626_765_477,
    ])
    waits=[]
    _,_,proof=time_matched_inventory(
        lambda *_:next(sources),clock,{},wait_for_retry=waits.append)
    assert proof['attempts'][0]['midpoint_error_s']==.175382528
    assert proof['attempts'][1]['new_source_candidate'] is False
    assert proof['selected_attempt']==3
    assert proof['selected_midpoint_error_s']<.15
    assert proof['hard_limit_s']==.15
    assert waits==[.02,.02]


def test_slow_first_rpc_still_gets_one_bounded_followup_snapshot():
    sources=iter([inventory(700_000_000),inventory(1_200_000_000)])
    waits=[]
    _,interval,proof=time_matched_inventory(
        lambda *_:next(sources),Clock([
            950_000_000,1_050_000_000,1_150_000_000,1_250_000_000]),{},
        wait_for_retry=waits.append,
        monotonic=Clock([0.,.2]))
    assert interval==[1_150_000_000,1_250_000_000]
    assert proof['selected_attempt']==2
    assert len(proof['attempts'])==2
    assert proof['actual_retry_elapsed_s']==pytest.approx(.2)
    assert waits==[.02]
    assert proof['configured_retry_wait_total_s']==.02


def test_slow_first_rpc_accepts_same_source_only_when_followup_proves_it_fresh():
    source=1_450_000_000
    waits=[]
    _,interval,proof=time_matched_inventory(
        lambda *_:inventory(source),Clock([
            900_000_000,1_500_000_000,1_460_000_000,1_480_000_000]),{},
        wait_for_retry=waits.append,monotonic=Clock([0.,.2]))
    assert interval==[1_460_000_000,1_480_000_000]
    assert proof['selected_attempt']==2
    assert proof['selected_midpoint_error_s']==.02
    assert proof['unique_source_candidates']==1
    assert proof['hard_limit_s']==.15 and waits==[.02]


def test_exact_hard_limit_is_rejected_and_proof_is_structured():
    with pytest.raises(ActorTruthClockError) as caught:
        time_matched_inventory(
            lambda *_:inventory(850_000_000),
            Clock([950_000_000,1_050_000_000]),{},retry_window_s=0.)
    assert caught.value.proof['selected_midpoint_error_s']==.15
    assert caught.value.proof['hard_limit_s']==.15
    assert len(caught.value.proof['attempts'])==1


def test_best_unique_source_below_hard_limit_remains_strictly_acceptable():
    waits=[]
    value,interval,proof=time_matched_inventory(
        lambda *_:inventory(860_000_000),
        Clock([value for index in range(7)
               for value in (950_000_000+index*20_000_000,
                             1_050_000_000+index*20_000_000)]),{},
        wait_for_retry=waits.append)
    assert value['timestamp']=='860000'
    assert interval==[950_000_000,1_050_000_000]
    assert proof['selected_midpoint_error_s']==.14
    assert proof['unique_source_candidates']==1
    assert sum(waits)==pytest.approx(.12)


@pytest.mark.parametrize('kwargs',[
    {'retry_target_s':.15}, {'retry_window_s':-.01}, {'retry_poll_s':0.},
])
def test_invalid_retry_contract_is_rejected(kwargs):
    with pytest.raises(ValueError):
        time_matched_inventory(lambda *_:inventory(1),lambda:1,{},**kwargs)

"""Time-match posthoc MORAI Actor snapshots; never feed them to Planning."""

import math
import time


class ActorTruthClockError(RuntimeError):
    """Strict audit rejection carrying the complete bounded-retry proof."""

    def __init__(self, proof):
        self.proof = proof
        super().__init__(
            'audit-only Actor truth clock error exceeds unchanged 0.15s limit: '
            + str(proof))


def source_timestamp_ns(inventory):
    value = int(inventory['timestamp'])
    return value * 1000 if value < 10**17 else value


def time_matched_inventory(
        call, clock_ns, request, *, retry_target_s=.12, hard_limit_s=.15,
        retry_window_s=.12, retry_poll_s=.02, wait_for_retry=time.sleep,
        monotonic=time.monotonic):
    """Return the best bounded Actor snapshot or reject the live trial.

    MORAI can occasionally return the preceding simulation-frame snapshot even
    though the RPC itself is fast.  A back-to-back retry only returns that same
    cached frame, so bounded retries wait while the ROS observer keeps spinning.
    Regressed source timestamps remain diagnostic-only. A duplicate timestamp
    may replace its own earlier timing row when a slow first RPC returned a
    simulator frame generated near the end of that call; the later bounded RPC
    then directly proves that same source is fresh. This is audit-only; the
    original 0.15 s independent-truth limit remains strict and the result never
    feeds Planning.
    """
    if not (0.0 < retry_target_s < hard_limit_s):
        raise ValueError('truth retry target must remain below the hard limit')
    if retry_window_s < 0.0 or retry_poll_s <= 0.0:
        raise ValueError('truth retry window/poll must be bounded and positive')
    maximum_attempts = 1 + int(math.ceil(retry_window_s / retry_poll_s))
    attempts = []
    candidates = {}
    latest_source = None
    waits = []
    retry_started = monotonic()
    for index in range(maximum_attempts):
        begin = clock_ns()
        inventory = call('actor.Actor', 'GetAllActorsState', request)
        end = clock_ns()
        source = source_timestamp_ns(inventory)
        error_s = abs(source - (begin + end) / 2) / 1e9
        new_source = latest_source is None or source > latest_source
        regressed_source = latest_source is not None and source < latest_source
        row = dict(
            attempt=index + 1, inventory=inventory, interval_ns=[begin, end],
            source_ns=source, midpoint_error_s=error_s,
            rpc_duration_s=(end-begin)/1e9,
            new_source_candidate=new_source,
            source_regression=regressed_source)
        attempts.append(row)
        if new_source:
            latest_source = source
        if not regressed_source:
            previous = candidates.get(source)
            if previous is None or error_s < previous['midpoint_error_s']:
                candidates[source] = row
        if not regressed_source and error_s <= retry_target_s:
            break
        if index + 1 >= maximum_attempts:
            break
        # The retry window is the bounded simulator-frame wait budget, not
        # time already lost inside the first RPC. Otherwise a 300 ms first
        # response permits only one cached 20 ms poll and never observes the
        # next frame. Maximum attempts still bounds calls; if a follow-up RPC
        # itself blocks for the whole wait window, stop instead of extending
        # supervision with more slow calls.
        if index > 0 and row['rpc_duration_s'] >= retry_window_s:
            break
        remaining = retry_window_s - sum(waits)
        waited = min(retry_poll_s, remaining)
        if waited <= 0.0:
            break
        wait_for_retry(waited)
        waits.append(waited)
    best = min(candidates.values(), key=lambda row: row['midpoint_error_s'])
    proof = dict(
        attempts=[{key:value for key,value in row.items() if key != 'inventory'}
                  for row in attempts],
        unique_source_candidates=len(candidates),
        retry_waits_s=waits,
        configured_retry_wait_total_s=sum(waits),
        actual_retry_elapsed_s=monotonic() - retry_started,
        retry_window_s=retry_window_s,
        retry_poll_s=retry_poll_s,
        selected_attempt=best['attempt'],
        selected_midpoint_error_s=best['midpoint_error_s'],
        retry_target_s=retry_target_s,
        hard_limit_s=hard_limit_s,
    )
    if best['midpoint_error_s'] >= hard_limit_s:
        raise ActorTruthClockError(proof)
    return best['inventory'], best['interval_ns'], proof

#!/usr/bin/env python3
"""D100 JSONL을 읽어 계산·발행 시간과 원본 source 반영을 분리한다."""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path


def distribution(values):
    values = sorted(values)
    if not values:
        return dict(count=0, maximum_s=None, p50_s=None, p95_s=None)
    return dict(count=len(values), maximum_s=values[-1],
                p50_s=values[(len(values)-1)//2],
                p95_s=values[((len(values)-1)*95)//100])


def analyze(rows):
    events, reasons = Counter(), Counter()
    pending = defaultdict(list)
    durations, publication_gaps = defaultdict(list), defaultdict(list)
    last_publication = {}
    received, applied = set(), set()
    received_unapplied = 0
    matched_records = unmatched_ends = invalid_durations = 0
    first_ros = last_ros = None
    stops = []
    for row in rows:
        event = row['event']
        events[event] += 1
        first_ros = row.get('ros_ns') if first_ros is None else first_ros
        last_ros = row.get('ros_ns')
        source = row.get('matched_source_ns')
        matched_records += isinstance(source, int) and source > 0
        # 원본이 없는 오류 callback도 존재하므로 callback 수와 구분한다.
        if event == 'frame_callback_begin':
            incoming = row.get('message_source_ns')
            if isinstance(incoming, int) and incoming > 0:
                received.add(incoming)
        if event == 'frame_callback_end':
            incoming = row.get('message_source_ns')
            if isinstance(incoming, int) and incoming > 0:
                if incoming == source:
                    applied.add(incoming)
                else:
                    received_unapplied += 1
        if event == 'sensor_reason':
            reasons[row.get('reason')] += 1
            if len(stops) < 20:
                stops.append(row)
        if event.endswith('_immediate_end'):
            label = event[:-len('_immediate_end')]
            elapsed = row['monotonic_ns']-row['publish_began_monotonic_ns']
            if elapsed >= 0:
                durations[label].append(elapsed/1e9)
            else:
                invalid_durations += 1
        elif event.endswith('_begin'):
            label = event[:-len('_begin')]
            pending[(row['thread_id'], label)].append(row)
            continue
        elif event.endswith('_end'):
            label = event[:-len('_end')]
            stack = pending[(row['thread_id'], label)]
            if not stack:
                unmatched_ends += 1
                continue
            begin = stack.pop()
            elapsed = row['monotonic_ns']-begin['monotonic_ns']
            if elapsed >= 0:
                durations[label].append(elapsed/1e9)
            else:
                invalid_durations += 1
        else:
            continue
        if label.startswith('publish_'):
            previous = last_publication.get(label)
            current = row['monotonic_ns']
            if previous is not None and current >= previous:
                publication_gaps[label].append((current-previous)/1e9)
            last_publication[label] = current
    return dict(
        scope='D100 계측 지점의 경과 시간·원본 반영 진단; 실제 주행 또는 DDS 전체 인증 아님',
        timing_limit='발행 경과 시간에는 계측 비용이 포함되며 실제 수신·차량 ACK를 뜻하지 않음',
        event_counts=dict(events), sensor_reasons=dict(reasons),
        first_ros_ns=first_ros, last_ros_ns=last_ros,
        records_with_valid_matched_source=matched_records,
        frame_callbacks=events['frame_callback_begin'],
        unique_received_message_sources=len(received),
        unique_applied_message_sources=len(applied),
        callback_ends_without_same_applied_source=received_unapplied,
        durations={k:distribution(v) for k,v in sorted(durations.items())},
        publication_completion_gaps={k:distribution(v) for k,v in sorted(publication_gaps.items())},
        unmatched_begins=sum(map(len,pending.values())),
        unmatched_ends=unmatched_ends, invalid_durations=invalid_durations,
        trace_closed=events['trace_close'] > 0,
        first_sensor_reason_records=stops,
        inference=('새 원본 반영 자료가 있어 계산·발행 구간과 source age를 대조할 수 있음'
                   if applied else '새 원본 반영이 없어 과거 실주행 source HOLD 원인을 확정할 수 없음'),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    digest = hashlib.sha256()
    def rows():
        with args.trace.open('rb') as stream:
            for number, line in enumerate(stream,1):
                digest.update(line)
                try:
                    yield json.loads(line)
                except ValueError as error:
                    raise ValueError(f'{args.trace}:{number}: JSON 기록 손상') from error
    result = analyze(rows())
    result.update(trace=str(args.trace.resolve()), trace_sha256=digest.hexdigest())
    with args.output.open('x') as stream:
        json.dump(result,stream,ensure_ascii=False,indent=2)
    print(json.dumps({k:result[k] for k in ('frame_callbacks','unique_received_message_sources',
                     'unique_applied_message_sources','trace_closed','inference')},ensure_ascii=False))


if __name__ == '__main__':
    main()

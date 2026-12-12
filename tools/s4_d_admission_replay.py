"""D100 진입 예측 원본 재생과 분석 전용 source age 민감도 검사."""
import argparse
import json
from pathlib import Path


def replay(prediction, ages=(.05, .1, .15, .2, .25, .3, .35, .4, .45, .5, .6)):
    from edgenode_dynamic_overtake.traffic import assess
    from edgenode_planning.vehicle_geometry import VerifiedVehicleGeometry
    body = VerifiedVehicleGeometry(**prediction['body'])
    options = dict(prediction['options'])

    def evaluate(settings):
        return assess(prediction['points'], prediction['pose'],
                      prediction['speed_kmh'], prediction['tracks'], body, **settings)

    original = evaluate(options)
    sweep = []
    for age in ages:
        if type(age) not in (int, float) or not 0. <= age <= .6:
            raise ValueError('분석 age는 기존 source 한도 안의 유한 숫자여야 함')
        settings = dict(options, now_ns=options['source_ns']+round(age*1e9))
        sweep.append(dict(hypothetical_age_s=age, result=evaluate(settings)))
    return dict(source_ns=options['source_ns'], original_now_ns=options['now_ns'],
                original_age_s=(options['now_ns']-options['source_ns'])/1e9,
                original_result=prediction['result'], replay_result=original,
                exact_original_result_match=original == prediction['result'],
                age_sweep_analysis_only=sweep, no_runtime_input_or_permission_changed=True)


def analyze(trace):
    rows = []
    for line in trace.read_text().splitlines():
        value = json.loads(line)
        if value.get('event') != 'admission_prediction_snapshot':
            continue
        rows.append(dict(trace_monotonic_ns=value['monotonic_ns'], **replay(value['prediction'])))
    return dict(scope='원본 예측 정확 재생 및 가상 age 분석. 실제 입력·안전 한도·주행 허가 변경 없음',
                trace=str(trace), predictions=rows, snapshot_count=len(rows),
                all_original_results_reproduced=bool(rows) and all(
                    row['exact_original_result_match'] for row in rows))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trace', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = analyze(args.trace)
    with args.output.open('x') as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2)
        stream.write('\n')
    print(json.dumps({key: result[key] for key in
                      ('snapshot_count', 'all_original_results_reproduced')}, ensure_ascii=False))
    return 0 if result['all_original_results_reproduced'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

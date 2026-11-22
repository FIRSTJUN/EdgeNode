"""Compare the archived validator and current cold/warm diagnostics on identical input."""
import argparse
import importlib.util
import json
from pathlib import Path
from statistics import median
from time import perf_counter

import evaluate_avoidance_collision as evaluation
from edgenode_planning.avoidance_runtime import CandidateCache

ROOT = evaluation.ROOT


def comparable(result):
    return {key: value for key, value in result.items() if key not in ('elapsed_s', 'geometry_cache_hit')}


def run(baseline, name):
    path_file = ROOT / 'local_data/offline_avoidance_20261111' / name / 'scene.json'
    scene = json.loads(path_file.read_text())
    path, packet, request, qualification, _ = evaluation.fixture(scene)
    original = baseline.AvoidanceCollisionValidator(sensor_view=evaluation.in_sensor_view)
    cold = evaluation.AvoidanceCollisionValidator(sensor_view=evaluation.in_sensor_view, cache_geometry=False)
    warm = evaluation.AvoidanceCollisionValidator(sensor_view=evaluation.in_sensor_view)
    def check(validator):
        return validator.evaluate(path, packet, request, 100., synthetic_qualification=qualification)
    reference = comparable(check(original))
    assert comparable(check(warm)) == reference
    timings = {key: [] for key in ('before', 'cold', 'warm')}
    for _ in range(9):
        for key, validator in (('before', original), ('cold', cold), ('warm', warm)):
            result = check(validator)
            assert comparable(result) == reference
            timings[key].append(result['elapsed_s'] * 1000)

    directory = (ROOT / 'local_data/kcity_mgeo' if name.startswith('kcity')
                 else path_file.parents[1] / 'synthetic_maps' / name)
    _, analyzer = evaluation.generation.context(directory)
    generator = evaluation.generation.OfflineAvoidanceGenerator(
        analyzer, evaluation.generation.ContinuousReference, evaluation.generation.boundary_checker)
    route = dict(points=scene['global_points'], link_ids=scene['route_link_ids'])
    local = analyzer.projector.extract(route['points'], *scene['ego'][:2])
    def generate():
        return generator.generate(route, local, scene['ego'], path['current_link_id'],
                                  scene['obstacle'], scene['model'])
    fresh_times = []
    for _ in range(3):
        started = perf_counter()
        generated = generate()
        fresh_times.append((perf_counter() - started) * 1000)
        assert generated['points_xyz'] == path['points_xyz']
    cache = CandidateCache()
    cache.get('identical-input', 100., lambda: generated)
    started = perf_counter()
    for _ in range(1000):
        assert cache.get('identical-input', 100.05, generate)[2]
    return dict(validator_median_ms={key: median(values) for key, values in timings.items()},
                validator_max_ms={key: max(values) for key, values in timings.items()},
                generation_median_ms=median(fresh_times),
                generation_cache_lookup_ms=(perf_counter()-started),
                validation_equal=True, path_equal=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', type=Path, required=True)
    args = parser.parse_args()
    spec = importlib.util.spec_from_file_location('edgenode_planning._baseline_validator', args.baseline)
    baseline = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(baseline)
    names = ('straight_2_lane', 'curved_2_lane', 'kcity_404_left_preview')
    print(json.dumps({name: run(baseline, name) for name in names}, indent=2))


if __name__ == '__main__':
    main()

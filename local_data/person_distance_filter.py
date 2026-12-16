import math
import statistics
from collections import deque


class PersonDistanceFilter:

    def __init__(self, window_size=5):

        self.history = deque(maxlen=window_size)
        self.filtered_distance = None
        self.last_stamp = None

    def reset(self):

        self.history.clear()
        self.filtered_distance = None
        self.last_stamp = None

    def update(self, result, stamp):

        status = result.get('status', 'INVALID')
        distance = result.get('decision_candidate_m')

        if not math.isfinite(stamp):
            return self.output('INVALID_TIMESTAMP')

        if self.last_stamp is not None:

            if stamp <= self.last_stamp:
                return self.output('INVALID_TIMESTAMP')

            if stamp - self.last_stamp > 0.5:
                self.history.clear()
                self.filtered_distance = None

        self.last_stamp = stamp

        if status != 'VALID_RANGE':

            self.history.clear()

            if status == 'NEAR_RANGE':
                self.filtered_distance = None

            return self.output(status)

        if (
            distance is None
            or not math.isfinite(distance)
            or distance <= 0
        ):
            return self.output('INVALID')

        self.history.append(distance)

        if self.filtered_distance is None:

            self.filtered_distance = distance

        elif distance < self.filtered_distance:

            # 가까워지는 위험은 즉시 반영
            self.filtered_distance = distance

            self.history.clear()
            self.history.append(distance)

        elif len(self.history) == self.history.maxlen:

            # 멀어지는 값은 여러 프레임 확인 후 반영
            self.filtered_distance = min(
                distance,
                statistics.median(self.history)
            )

        return self.output('VALID_RANGE')

    def output(self, status):

        return {
            'status': status,
            'filtered_distance_m': self.filtered_distance,
            'history_size': len(self.history),
        }


if __name__ == '__main__':

    distance_filter = PersonDistanceFilter()

    samples = [
        35.2,
        35.1,
        35.3,
        53.0,
        35.2,
        10.0,
    ]

    print('===== DISTANCE FILTER TEST =====')

    results = []

    for i, distance in enumerate(samples):

        result = distance_filter.update(
            {
                'status': 'VALID_RANGE',
                'decision_candidate_m': distance
            },
            stamp=1.0 + i * 0.125
        )

        filtered = result['filtered_distance_m']
        results.append(filtered)

        print(
            f'Frame {i+1} | '
            f'Raw: {distance:6.2f}m | '
            f'Filtered: {filtered:6.2f}m'
        )

    assert results[3] < 36.0
    assert results[5] == 10.0

    # 근거리 범위 초과
    result = distance_filter.update(
        {'status': 'NEAR_RANGE'},
        stamp=1.75
    )

    assert result['status'] == 'NEAR_RANGE'

    print('Near range:', result)

    # 순간 미검출
    result = distance_filter.update(
        {'status': 'NO_DETECTION'},
        stamp=1.875
    )

    assert result['status'] == 'NO_DETECTION'

    print('Missing detection:', result)

    print('\nAll filter tests passed.')

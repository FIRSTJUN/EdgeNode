"""D opt-in physical-time future of the complete existing current state.

Ego path progress uses reported physical seconds. Propagate the already
converted physical velocity in that coordinate; future source-clock phase
and drift are not additional physical acceleration. Keep the complete
current long/short velocity envelope, source-age projection, process bounds
and legacy position floor. Position/velocity correlation is bounded by a
Minkowski sum of their marginal supports, never assumed independent.
"""
import math
import numpy as np

SOURCE_CLOCK = 'SOURCE_CLOCK_FORECAST_V1'
BASIS = 'REPORTED_PHYSICAL_FUTURE_FROM_FULL_CURRENT_STATE_V1'
CORRELATED_BASIS = 'REPORTED_PHYSICAL_FUTURE_FROM_CORRELATED_CURRENT_STATE_V2'
PHYSICAL_BASES = (BASIS, CORRELATED_BASIS)
TRACK_KEY = 'd_prediction_time_basis'


def select_basis(value, basis):
    if basis == SOURCE_CLOCK:
        if any(track.get(TRACK_KEY, SOURCE_CLOCK) != SOURCE_CLOCK
               for track in value.get('tracks', [])):
            raise ValueError('Unexpected physical prediction in source-clock mode')
        return value
    if basis not in PHYSICAL_BASES:
        raise ValueError('Unsupported D prediction time basis')
    if value.get('original_source_stamps_unchanged') is not True:
        raise ValueError('Physical future requires the original converted view')
    tracks = []
    for track in value.get('tracks', []):
        if track.get('d_velocity_basis') != 'EGO_REPORTED_SPEED_TIME_UNITS':
            raise ValueError('Physical current velocity evidence unavailable')
        tracks.append(dict(track, **{TRACK_KEY: basis}))
    return dict(value, tracks=tracks, d_prediction_time_basis=basis)


def _covariance(value):
    result = np.asarray(value, dtype=float)
    if (result.shape != (4, 4) or not np.isfinite(result).all()
            or not np.allclose(result, result.T, rtol=0., atol=1e-9)
            or np.linalg.eigvalsh((result + result.T) / 2)[0] < -1e-9):
        raise ValueError('Invalid complete current covariance')
    return result


def _process_models(original):
    from .kinematic_time import (INDEPENDENT_INCREMENTS,SHARED_ENDPOINTS,
        LEGACY_LONG_WINDOW,LONG_WINDOW,BASIS as TIME_BASIS)
    model = original.get('uncertainty_model', INDEPENDENT_INCREMENTS)
    if model not in (INDEPENDENT_INCREMENTS,SHARED_ENDPOINTS,
                     LEGACY_LONG_WINDOW,LONG_WINDOW):
        raise ValueError('Original current uncertainty model unavailable')
    models = [original]
    if model in (LEGACY_LONG_WINDOW,LONG_WINDOW):
        names=(('original_long_window_forecast_floor',
                'short_window_forecast_floor')
               if model==LONG_WINDOW else ('short_window_forecast_floor',))
        for name in names:
            floor = original.get(name)
            if (not isinstance(floor, dict)
                    or floor.get('basis') != TIME_BASIS
                    or floor.get('uncertainty_model') != SHARED_ENDPOINTS):
                raise ValueError('Original process envelope unavailable')
            models.append(floor)
    for current in models:
        values = [current.get('rate'), current.get('rate_std'),
                  current.get('future_rate_std', current.get('rate_std')),
                  current.get('legacy_increment_scatter_std', 0.)]
        if (any(type(x) not in (int, float) or not math.isfinite(x) for x in values)
                or not .2 <= values[0] <= 2. or values[1] < 0.
                or values[3] < 0. or values[2] < max(values[1], values[3])):
            raise ValueError('Original process conversion bound unavailable')
    return models


class PreparedProjection:
    """One synchronous assess call's validated state; never retained across inputs."""
    def __init__(self, track, source_age, acceleration_std, lateral_std=.15):
        from .kinematic_time import BASIS as TIME_BASIS
        if (track.get(TRACK_KEY) not in PHYSICAL_BASES
                or track.get('d_velocity_basis') != 'EGO_REPORTED_SPEED_TIME_UNITS'):
            raise ValueError('Physical prediction was not selected')
        if (not all(math.isfinite(x) for x in (source_age, acceleration_std, lateral_std))
                or not 0. <= source_age <= .6
                or min(acceleration_std, lateral_std) < 0.):
            raise ValueError('Invalid physical prediction interval or process')
        original = track['d_source_motion']
        if (original.get('basis') != TIME_BASIS
                or not .2 <= original['rate'] <= 2.
                or not 0. <= original['rate_std'] <= .15):
            raise ValueError('Original time precision is unproven')
        models = _process_models(original)
        raw = _covariance(original['covariance'])
        converted = _covariance(track['covariance'])
        correlated = track[TRACK_KEY] == CORRELATED_BASIS
        augmentation = None
        if correlated:
            transform = np.diag([1., 1., 1./original['rate'], 1./original['rate']])
            augmentation = converted - transform @ raw @ transform.T
            augmentation = (augmentation + augmentation.T)/2
            minimum = float(np.linalg.eigvalsh(augmentation)[0])
            if minimum < -1e-9:
                raise ValueError('Original source/current covariance coupling unavailable')
            augmentation += np.eye(4)*max(0., -minimum)
        vectors = [np.asarray(track['center_xy'], dtype=float),
                   np.asarray(original['velocity_xy_mps'], dtype=float),
                   np.asarray(track['velocity_xy_mps'], dtype=float)]
        yaw = track['heading_rad']
        if (any(x.shape != (2,) or not np.isfinite(x).all() for x in vectors)
                or not math.isfinite(yaw)
                or not all(math.isfinite(track[k]) and track[k] > 0. for k in
                           ('vehicle_length_model_m', 'vehicle_width_model_m'))):
            raise ValueError('Invalid original physical state or body')
        self.track = track
        self.options = (source_age, acceleration_std, lateral_std)
        self.values = (original, models, raw, converted, correlated, augmentation, vectors, yaw)

    def at(self, seconds):
        return projected_piece(self.track, seconds, *self.options, _prepared=self)


def projected_piece(track, seconds, source_age, acceleration_std, lateral_std=.15, *, _prepared=None):
    from .kinematic_time import BASIS as TIME_BASIS
    from .traffic import rectangle, convex_hull, _source_clock_projected_piece
    if (track.get(TRACK_KEY) not in PHYSICAL_BASES
            or track.get('d_velocity_basis') != 'EGO_REPORTED_SPEED_TIME_UNITS'):
        raise ValueError('Physical prediction was not selected')
    if (not all(math.isfinite(x) for x in
                (seconds, source_age, acceleration_std, lateral_std))
            or not 0. <= source_age <= .6 or not 0. <= seconds <= 10.
            or min(acceleration_std, lateral_std) < 0.):
        raise ValueError('Invalid physical prediction interval or process')
    if _prepared is None:
        _prepared = PreparedProjection(track, source_age, acceleration_std, lateral_std)
    if (_prepared.track is not track
            or _prepared.options != (source_age, acceleration_std, lateral_std)):
        raise ValueError('Prediction preparation belongs to another input')
    original, models, raw, converted, correlated, augmentation, vectors, yaw = _prepared.values
    # The original current source-age safety geometry remains exactly equal.
    if seconds == 0.:
        return _source_clock_projected_piece(track, seconds, source_age,
                                            acceleration_std, lateral_std)
    t, age = seconds, source_age
    center = vectors[0] + age * vectors[1] + t * vectors[2]
    H = np.array(((1., 0., age, 0.), (0., 1., 0., age)))
    past = H @ raw @ H.T
    legacy_H = np.array(((1., 0., age+t, 0.), (0., 1., 0., age+t)))
    legacy = legacy_H @ raw @ legacy_H.T
    coefficients = [.5 * (age+t)**2]
    for model in models:
        rate = model['rate']
        std = model.get('future_rate_std', model['rate_std'])
        lower = max(.2, rate - 2*std)
        coefficients.append(age*age/2 + age*t/lower + t*t/2)
    process = max(coefficients)
    forward = np.array((math.cos(yaw), math.sin(yaw)))
    left = np.array((-forward[1], forward[0]))
    lateral = lateral_std if track.get('road_motion_conditioned', False) else acceleration_std
    if correlated:
        # reported_time_view constructs C = T P T' + E, E PSD, while
        # retaining the source P. Propagate their known joint covariance,
        # rather than discarding that coupling and adding marginal radii.
        source_H = np.array(((1., 0., age+t/original['rate'], 0.),
                             (0., 1., 0., age+t/original['rate'])))
        current_H = np.array(((1., 0., t, 0.), (0., 1., 0., t)))
        measurement_covariance = source_H @ raw @ source_H.T + current_H @ augmentation @ current_H.T
        floor_projections=[]
        for floor in models[1:]:
            floor_rate=floor['rate']
            floor_H=np.array(((1.,0.,age+t/floor_rate,0.),
                              (0.,1.,0.,age+t/floor_rate)))
            clock=t*floor['future_rate_std']*vectors[1]/floor_rate**2
            floor_covariance=floor_H@raw@floor_H.T+np.outer(clock,clock)
            floor_shift=t*(vectors[1]/floor_rate-vectors[2])
            floor_projections.append((floor_covariance,floor_shift))
    bounds = []
    for direction, noise in ((forward, acceleration_std), (left, lateral)):
        def sigma(covariance):
            return math.sqrt(max(0., float(direction @ covariance @ direction)))
        # Preserve both full physical current-position and original source-age
        # marginals, including every allowed correlation with source velocity.
        if correlated:
            measurement = sigma(measurement_covariance)
        else:
            position = max(sigma(past), sigma(converted[:2, :2]) + age*sigma(raw[2:4, 2:4]))
            measurement = position + t*sigma(converted[2:4, 2:4])
        radius = max(math.hypot(measurement, process*noise),
                     math.hypot(sigma(legacy), .5*(age+t)**2*noise))
        bound = 2*radius + .1
        if correlated:
            # Preserve each former model's original source coupling and mean
            # shift as well as every full current 4D envelope already in C.
            for floor_covariance,floor_shift in floor_projections:
                bound=max(bound,abs(float(direction@floor_shift))+
                    2*math.hypot(sigma(floor_covariance),process*noise)+.1)
        bounds.append(bound)
    along, across = bounds
    shape = rectangle(center, yaw, track['vehicle_length_model_m'], track['vehicle_width_model_m'])
    padding = [a*forward + b*left for a, b in
               ((-along, -across), (along, -across), (along, across), (-along, across))]
    return convex_hull([tuple(np.asarray(point)+offset)
                        for point in shape for offset in padding])

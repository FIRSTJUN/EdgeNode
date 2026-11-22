"""Non-actuating MORAI trial policy. No road-space approval source exists yet."""
import math
import hashlib
import json
from pathlib import Path
import numpy as np
from .pedestrian_logic import avoidance_candidate, projection
from .apf_shadow import generate as generate_apf


def preview_paths(path, obstacles=()):
    """Dense C2 left/right bumps; geometry only, never authorization to drive."""
    if len(path) > 2000:
        raise ValueError('PATH_BUDGET_EXCEEDED')
    if len(path) < 5:
        return {s: dict(points=[], reason='PATH_TOO_SHORT') for s in ('left', 'right')}
    p = np.asarray(path, dtype=float)
    if p.shape[1:] != (2,) or not np.isfinite(p).all():
        raise ValueError('INVALID_PATH')
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    if np.any(np.diff(arc) <= .01) or arc[-1] > 200:
        raise ValueError('INVALID_PATH_LENGTH_OR_SPACING')
    samples = np.linspace(0., arc[-1], max(5, math.ceil(arc[-1]/.1)+1))
    dense = np.c_[np.interp(samples, arc, p[:, 0]), np.interp(samples, arc, p[:, 1])]
    result = {}
    for side, offset in [('left', 1.8), ('right', -1.8)]:
        # This callback approves nothing: only the existing geometric generator
        # uses it here. Every returned path remains explicitly rejected below.
        points, reason = avoidance_candidate(dense.tolist(), [], offset=offset,
                                             corridor_check=lambda *_: True)
        clearance = None
        for obstacle in obstacles if points else ():
            xy = obstacle['observed_map_xy_m']
            uncertainty = obstacle['uncertainty_m']
            if (len(xy) != 2 or not all(math.isfinite(v) for v in (*xy, uncertainty)) or uncertainty < 0):
                raise ValueError('INVALID_OBSTACLE_GEOMETRY')
            # Conservative bounding circle of existing 2.8m x 1.3m half footprint;
            # .35m minimum object radius, .8m margin, .05m sample interval bound.
            c = projection(xy, points)[0] - (math.hypot(2.8, 1.3)+.35+uncertainty+.8+.05)
            clearance = c if clearance is None else min(clearance, c)
        result[side] = dict(points=points or [], geometry_reason=reason,
                            known_obstacle_clearance_m=clearance,
                            reason='KNOWN_OBSTACLE_COLLISION' if clearance is not None and clearance <= 0 else
                            'ROAD_BOUNDARY_AND_OCCUPANCY_UNVERIFIED', approved=False)
    return result


class TrialPolicy:
    def __init__(self):
        self.clear_since = None
        self.selected_side = None

    def evaluate(self, diagnostic, path, ego, now, fresh, emergency=False):
        out = dict(mode='SHADOW_ONLY', actuation_enabled=False, target_speed_kmh=0.,
                   state='STOP_HOLD', avoidance_available=False, avoidance_success=None,
                   rejection_reasons=[], candidates={}, pedestrian_tracks=diagnostic.get('tracks', []))
        reasons = out['rejection_reasons']
        if emergency:
            reasons.append('EMERGENCY_STOP')
        if not fresh:
            reasons.append('STALE_OR_MISSING_INPUT')
        if diagnostic.get('pedestrian_risk_evaluation_status') != 'VALID':
            reasons.append('TTC_OR_RISK_UNKNOWN')
        validation = diagnostic.get('validation', {})
        if not validation.get('risk_ready') or diagnostic.get('calibration_verified') is not True:
            reasons.append('PERCEPTION_ACCURACY_UNVERIFIED')
        # Do not allow runtime boolean flags to invent a corridor approval.
        reasons.append('ROAD_BOUNDARY_AND_OCCUPANCY_UNVERIFIED')
        conflicts = []
        for t in diagnostic.get('tracks', []):
            risk = t.get('pedestrian_risk', {})
            if risk.get('path_conflict') is True:
                conflicts.append(t)
                reasons.append('MOVING_CROSSING_STOP' if risk.get('motion') != 'STATIONARY'
                               else 'STATIONARY_PATH_BLOCKED')
        if reasons or conflicts:
            self.clear_since = None
        elif self.clear_since is None:
            self.clear_since = now
        # No release is implemented until verified free-space and crossing-clear
        # observations exist. Sensor disappearance can never release this hold.
        out.update(selected_points=[], selected_side=None, selection_status='STOP_HOLD',
                   return_status='NOT_EXECUTED', reference_points=path if fresh else [])
        if fresh and path:
            out['path_deviation_m'] = projection(ego, path)[0]
            if out['path_deviation_m'] > 2.:
                reasons.append('PATH_DEVIATION_LIMIT')
                self.selected_side = None
            else:
                apf = generate_apf(path, diagnostic.get('tracks', []), self.selected_side, ego=ego)
                out.update(apf)
                self.selected_side = apf['selected_side']
                if apf['selection_status'] == 'STOP_HOLD':
                    reasons.append(apf['reason'])
        else:
            self.selected_side = None
            out['path_deviation_m'] = None
        distances = [t.get('distance_m') for t in diagnostic.get('tracks', [])]
        distances = [v for v in distances if isinstance(v, (int, float)) and math.isfinite(v) and v >= 0]
        out['minimum_candidate_pedestrian_distance_m'] = min(distances, default=None)
        out['minimum_distance_validated'] = validation.get('risk_ready') is True
        return out


def validate_stage_two(record_path):
    """Require a reviewed stage-one log, never a simple enable boolean."""
    try:
        p = Path(record_path)
        record = json.loads(p.read_text())
        assert record['schema'] == 1 and record['stage'] == 1
        assert record['reviewed'] is True and record['reviewer'] and record['scope'] == 'ISOLATED_MORAI_STOP_SINK'
        artifact = p.parent / record['log_path']
        assert hashlib.sha256(artifact.read_bytes()).hexdigest() == record['sha256']
        rows = [json.loads(line) for line in artifact.read_text().splitlines() if line.strip()]
        assert len(rows) >= 10
        for row in rows:
            assert row['stage'] == 1 and row['actuation_enabled'] is False
            assert row['target_speed_kmh'] == 0 and row['state'] == 'STOP_HOLD'
            assert row['ego_stopped_valid'] is True
        return True
    except Exception:
        return False

"""Speed arbitration for the reviewed-route signal gate."""
import json
import math
from hashlib import sha256
from pathlib import Path

from .route_stopline_fallback import MAP_MODE, REVIEWED_MODE
from .map_signal_coverage import road_limits
from .stop_line_geometry import stop_speed_cap
from .traffic_light_gate import TrafficLightGate, finite


MORAI_STRAIGHT_TRIAL_LINKS = ('A219BS010310', 'A219BS010314', 'A219BS010301')
MORAI_STRAIGHT_TRIAL_MAP = '5a320108492b383077aa0343af3a02e75e0e39af839fce99904aabccdf8e5566'


class SignalControl:
    # This applies only when the experimental signal gate is enabled.
    validation_limit_kmh = 20.0
    normal_road = False

    def _camera_binding(self):
        roi = self.gate.config.get('ego_roi', {})
        return roi.get('camera_frame_id'), roi.get('image_size')

    def __init__(self, association_file, *, mgeo_dir=None, boundary_dir=None,
                 require_lamp_fusion=False, morai_straight_speed_trial=False,
                 morai_straight_sign_trial=False, reviewed_clear_speed_kmh=20.0):
        if not finite(reviewed_clear_speed_kmh) or not 20. <= reviewed_clear_speed_kmh <= 60.:
            raise ValueError('Reviewed clear-road speed must be within 20 to 60 km/h')
        self.reviewed_clear_speed_kmh = reviewed_clear_speed_kmh
        self.gate = TrafficLightGate.from_file(association_file)
        self.gate.require_lamp_fusion = require_lamp_fusion
        config = self.gate.config
        self.morai_straight_speed_trial = morai_straight_speed_trial
        self.trial_expected_signs = ()
        self.trial_links = MORAI_STRAIGHT_TRIAL_LINKS
        self.trial_end_m = 330.
        self.single_link_trial = False
        if morai_straight_sign_trial:
            try:
                fixtures = config['straight_trial_speed_sign_fixtures']
                scenario = config.get('straight_trial_sign_scenario', 'sequence')
                sequence = ('KR_Sign_SL_30', 'KR_Sign_SL_50', 'KR_Sign_SL_30')
                expected = {'sequence': sequence, 'single_30_hold': ('KR_Sign_SL_30',),
                            'sequence_downstream': sequence, 'sequence_single_link': sequence}[scenario]
                if scenario == 'sequence_single_link':
                    self.single_link_trial = True
                    # The reviewed paved section ends before the first merge.
                    self.trial_end_m = 158.
                if scenario == 'sequence_downstream':
                    self.trial_links = MORAI_STRAIGHT_TRIAL_LINKS[1:]
                    # Same physical stop boundary as the full approved route.
                    self.trial_end_m = 165.8
                if (tuple(row[0] for row in fixtures) != expected
                        or any(len(row) != 3 or not all(finite(v) for v in row[1:]) for row in fixtures)
                        or len({tuple(row[1:]) for row in fixtures}) != len(expected)):
                    raise ValueError('Invalid MORAI sign trial fixtures')
                self.trial_expected_signs = tuple(tuple(row) for row in fixtures)
            except (KeyError, TypeError, ValueError, IndexError) as exc:
                raise ValueError('The MORAI sign trial requires a reviewed fixture catalog') from exc
        self.reviewed = (
            isinstance(config, dict)
            and config.get('mode') in (REVIEWED_MODE, MAP_MODE)
            and config.get('morai_empty_scene_right_trial') is not True
        )

        self.configuration_failure = 'REVIEWED_SIGNAL_CONFIGURATION_REQUIRED'
        if self.reviewed and config['mode'] == MAP_MODE:
            try:
                mgeo, hdmap = Path(mgeo_dir), Path(boundary_dir)
                files = [mgeo / name for name in ('node_set.json', 'link_set.json', 'global_info.json')]
                files += [hdmap / (layer + suffix)
                          for layer in ('B2_SURFACELINEMARK', 'C1_TRAFFICLIGHT')
                          for suffix in ('.shp', '.dbf', '.shx', '.prj')]
                if not all(sha256(path.read_bytes()).hexdigest() == config['map_files_sha256'][path.name] for path in files):
                    raise ValueError('Map signal source changed')
                try:
                    self.gate.terminal_lines = {}
                    self.gate.road_limits = road_limits(mgeo, hdmap, self.gate.terminal_lines)
                except (ImportError, OSError, KeyError, ValueError, TypeError, IndexError):
                    # Without negative evidence only catalogued links may pass.
                    self.gate.road_limits = {}
            except (OSError, KeyError, TypeError, ValueError):
                self.reviewed = False
                self.configuration_failure = 'MAP_SIGNAL_SOURCE_MISSING_OR_MISMATCHED'

    def observe_detection(self, raw, now):
        # Empty but fresh frames are meaningful to the original horizon policy.
        # Reject invalid positive detections and unsupported coordinates.
        try:
            frame = json.loads(raw)
            if (frame['position_frame'] != 'image_pixels'
                    or not isinstance(frame['predictions'], list)
                    or frame['valid'] is not bool(frame['predictions'])):
                raise ValueError('Invalid detector payload')
        except (KeyError, TypeError, ValueError):
            self.gate.observe(None, now)
        else:
            self.gate.observe_detector(raw, now)

    def observe_state(self, raw, now):
        # The scalar status is diagnostic. Only source-stamped boxes can release.
        self.gate.observe_state(raw, now)

    def decision(self, *, route, progress, speed_kmh, speed_stamp, now,
                 heading_diff, waypoints, ego_yaw, current_link=None, map_distance=None,
                 path_verified=None, camera_pose=None, local_points=None):
        self.gate.camera_pose = camera_pose
        self.gate.local_points = local_points if path_verified else None
        fresh_speed = (finite(speed_stamp) and 0 <= now - speed_stamp <= 600_000_000
                       and finite(speed_kmh))
        speed = speed_kmh / 3.6 if fresh_speed else None
        decision = self.gate.decision(True, route if self.reviewed else None, progress,
                                      speed, now, heading_diff, waypoints, ego_yaw,
                                      current_link=current_link, path_verified=path_verified)
        if decision['binding_failure_reason'] or decision['phase'] == 'UNAVAILABLE':
            decision.update(hold=True, speed_cap_kmh=0.0, signal_speed_cap_kmh=0.0,
                            stop_requested=True, waiting=True)
        if not self.reviewed:
            decision.update(reason=self.configuration_failure,
                            binding_failure_reason=self.configuration_failure)
        decision['primary_signal_cap_kmh'] = decision['speed_cap_kmh']
        if 'boundary_cap_kmh' in decision:
            cap = decision['boundary_cap_kmh']
            if decision['speed_cap_kmh'] is not None:
                cap = min(cap, decision['speed_cap_kmh'])
            decision.update(speed_cap_kmh=cap, signal_speed_cap_kmh=cap)
        decision['validation_limit_kmh'] = self.validation_limit_kmh
        if self.normal_road:
            decision['validation_limit_kmh'] = self.road_limit(decision, now, speed)
        elif self.reviewed_clear_road(route, current_link, now, decision):
            decision['validation_limit_kmh'] = self.reviewed_clear_speed_kmh
        if self.morai_straight_speed_trial:
            # Attribute the supplemental trial check to its camera frame even when
            # route association has already cleared all mapped stoplines.
            payload = self.gate.payload or {}
            decision['straight_trial_camera_stamp_ns'] = payload.get('source_stamp_ns')
            decision['straight_trial_camera_detection_count'] = len(payload.get('detections', []))
        if self.morai_straight_speed_trial and not decision['hold']:
            reason = self.straight_trial_blocker(
                route, current_link, map_distance, heading_diff, progress, fresh_speed, now, decision,
            )
            if reason:
                decision.update(hold=True, stop_requested=True, speed_cap_kmh=0.,
                                signal_speed_cap_kmh=0., straight_trial_blocker=reason)
            else:
                decision['validation_limit_kmh'] = 50.0
        if 'entry_cap_kmh' in decision:
            decision['validation_limit_kmh'] = min(decision['validation_limit_kmh'], decision['entry_cap_kmh'])
        return decision

    def road_limit(self, decision, now, speed):
        """Retain the validation envelope until both entry and braking are verified."""
        payload = self.gate.payload or {}
        stamps = (payload.get('source_stamp_ns'), self.gate.received)
        decision['road_limit_mode'] = 'VALIDATION_FALLBACK'
        camera_frame_id, image_size = self._camera_binding()
        if (not self.reviewed or self.gate.config.get('mode') != MAP_MODE
                or decision['hold'] or decision['binding_failure_reason']
                or self.morai_straight_speed_trial or not finite(speed) or speed < 0.
                or payload.get('status') != 'OK'
                or payload.get('frame_id') != camera_frame_id
                or payload.get('image_size') != image_size
                or not all(finite(t) and 0 <= now-t <= 500_000_000 for t in stamps)):
            return self.validation_limit_kmh
        crossing = decision.get('intersection_crossing') or {}
        if decision.get('map_evidence') == 'no_mapped_head' or crossing.get('unsignalled'):
            # Approach and following stop caps are applied independently.
            decision['road_limit_mode'] = 'MAP_STOP_ENVELOPE'
            return self.reviewed_clear_speed_kmh
        if decision['phase'] == 'CLEARED' and not crossing:
            decision['road_limit_mode'] = 'CLEAR_ROAD'
            return self.reviewed_clear_speed_kmh
        distance = decision.get('distance_to_stop_m')
        if not finite(distance):
            return self.validation_limit_kmh
        policy = self.gate.config['stop_policy']
        decel = policy['deceleration_mps2']
        reaction = policy['reaction_sec']
        # Keep the original envelope on an unconfirmed approach. After a
        # verified crossing the gate reports the NEXT stop, even on green.
        fallback = self.validation_limit_kmh
        if not crossing:
            fallback = min(self.reviewed_clear_speed_kmh, 3.6*math.sqrt(
                (fallback/3.6)**2 + 2*decel*max(0., distance-35.)))
            decision['road_limit_mode'] = 'APPROACH_FALLBACK'
        permissions = decision.get('lamp_permissions') or {}
        direction = {'straight': 'straight_allowed', 'left': 'left_turn_allowed'}.get(
            decision.get('movement'))
        green = (decision['phase'] == 'GO_ON_GREEN' and decision.get('route_association_verified')
                 and permissions.get('valid') and permissions.get(direction)
                 and not decision.get('target_switched'))
        if not (crossing.get('confirmed_green') if crossing else green):
            return fallback
        # Reserve the same additional tracking time as the red approach.
        # Do not borrow distance beyond a closer unresolved boundary.
        distance = min(distance, decision.get('boundary_distance_m', distance))
        reserve = reaction + .7
        margin = distance - speed*reserve - speed*speed/(2*decel)
        decision['brake_margin_m'] = margin
        if decision.get('stop_feasible') is not True or margin <= 0.:
            return fallback
        envelope = stop_speed_cap(distance, decel, reserve)
        if envelope <= fallback:
            return fallback
        decision['road_limit_mode'] = 'VERIFIED_TRAVERSAL' if crossing else 'VERIFIED_GREEN'
        return min(self.reviewed_clear_speed_kmh, envelope)

    def reviewed_clear_road(self, route, current_link, now, decision):
        if (self.reviewed_clear_speed_kmh <= self.validation_limit_kmh
                or not self.reviewed or self.morai_straight_speed_trial or not route
                or decision['phase'] != 'CLEARED' or decision['hold']
                or decision['binding_failure_reason'] or decision['speed_cap_kmh'] is not None):
            return False
        config = self.gate.config
        if config.get('mode') != MAP_MODE:
            return False
        reviewed = config.get('reviewed_clear_speed_links')
        if not isinstance(reviewed, list) or any(not isinstance(link, str) for link in reviewed):
            return False
        links = set(route['link_ids'])
        if not links or current_link not in links or not links.issubset(
                set(reviewed).intersection(config['uncontrolled_link_ids'])):
            return False
        payload = self.gate.payload or {}
        stamp = payload.get('source_stamp_ns')
        received = self.gate.received
        camera_frame_id, image_size = self._camera_binding()
        return (finite(stamp) and finite(received)
                and 0 <= now - stamp <= 500_000_000 and 0 <= now - received <= 500_000_000
                and payload.get('frame_id') == camera_frame_id
                and payload.get('image_size') == image_size)

    def straight_trial_blocker(self, route, current_link, map_distance, heading_diff,
                               progress, fresh_speed, now, decision):
        config = self.gate.config
        if (not self.reviewed or config['mode'] != MAP_MODE
                or config['map_files_sha256']['link_set.json'] != MORAI_STRAIGHT_TRIAL_MAP
                or not route or tuple(route['link_ids']) != self.trial_links
                or not set(self.trial_links).issubset(config['uncontrolled_link_ids'])
                or decision['phase'] != 'CLEARED' or decision['speed_cap_kmh'] is not None):
            return 'STRAIGHT_TRIAL_ROUTE_UNVERIFIED'
        if (not fresh_speed or not finite(progress) or not 0. <= progress < self.trial_end_m
                or current_link not in self.trial_links
                or (self.single_link_trial and current_link != self.trial_links[0])
                or not finite(map_distance) or not 0. <= map_distance <= .60
                or not finite(heading_diff) or abs(heading_diff) > 8.):
            return 'STRAIGHT_TRIAL_POSE_UNVERIFIED'
        if not self.gate.morai_scene_clear(now):
            return 'STRAIGHT_TRIAL_SCENE_UNVERIFIED'
        payload = self.gate.payload or {}
        stamp = payload.get('source_stamp_ns')
        received = self.gate.received
        camera_frame_id, image_size = self._camera_binding()
        if (not finite(stamp) or not finite(received) or not 0 <= now - stamp <= 500_000_000
                or not 0 <= now - received <= 500_000_000
                or payload.get('frame_id') != camera_frame_id
                or payload.get('image_size') != image_size
                or (not self.single_link_trial and payload.get('detections') != [])):
            return 'STRAIGHT_TRIAL_SIGNAL_EVIDENCE_UNVERIFIED'
        return None

    def limit(self, existing_kmh, decision):
        if decision['hold'] or not finite(existing_kmh) or existing_kmh <= 0:
            return 0.0
        cap = decision['speed_cap_kmh']
        validation_cap = decision.get('validation_limit_kmh', self.validation_limit_kmh)
        front = decision.get('front_distance_to_stopline_m')
        if (decision.get('movement') == 'left' and finite(front) and 0 < front <= 8.
                and decision.get('phase') != 'UNSIGNALLED_ENTRY'
                and not (self.normal_road and decision.get('phase') == 'GO_ON_GREEN'
                         and decision.get('lamp_permissions', {}).get('left_turn_allowed'))):
            # Losing permission must not raise the local approach ceiling.
            decision["left_approach_cap_kmh"] = 4.
            validation_cap = min(validation_cap, 4.)
        if cap is None:
            return min(existing_kmh, validation_cap)
        return min(existing_kmh, validation_cap, max(0.0, cap)) if finite(cap) else 0.0

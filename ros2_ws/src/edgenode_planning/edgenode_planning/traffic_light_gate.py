"""Opt-in route/stop-line gate; evidence is never a drive-enable command."""
import hashlib,json,math
from pathlib import Path
from .map_signal_coverage import distant_head, follows_connector, projected_head, match_route_head
from .route_stopline_fallback import route_stopline_candidates
from .signal_fusion import signal_permissions, HORIZONTAL_RYLG
from .stop_line_geometry import resolve,stop_speed_cap
from .route_stopline_fallback import (
    MAP_MODE, MODE, REVIEWED_MODE, associations_for_route, entry_key, map_associations, reviewed_associations,
)
from .traffic_light_candidates import TrafficLightCandidateSelector, iou
from .crosswalk_stop_correction import CrosswalkStopCorrection


def finite(x):
    try:return isinstance(x,(int,float)) and not isinstance(x,bool) and math.isfinite(x)
    except OverflowError:return False


def route_digest(points):return hashlib.sha256(json.dumps(points,separators=(',',':'),allow_nan=False).encode()).hexdigest()


class TrafficLightGate:
    def __init__(self,config=None):
        self.config=config;self.payload=None;self.received=None;self.observed_state="UNKNOWN";self.state_received=None;self._fallback_cache=None;self._route_digest=None
        self.camera_first_unreviewed = False
        self.morai_unprotected_right = False
        self.morai_small_signal_recovery = False
        self.crosswalk=CrosswalkStopCorrection()
        self.empty_scene_since = self.scene_stamp = self.scene_received = None
        self.reset()

    @property
    def morai_right_trial(self):
        return (isinstance(self.config, dict) and self.config.get('mode') == REVIEWED_MODE
                and self.config.get('morai_empty_scene_right_trial') is True)

    def unprotected_right_allowed(self, entry, path_verified):
        """MORAI-only right-turn signal policy eligibility."""
        return bool(
            self.morai_unprotected_right
            and self.camera_first_unreviewed
            and self.config.get('mode') == MAP_MODE
            and path_verified
            and entry.get('geometric_movement') == 'right'
            and entry.get('movement', 'right') == 'right'
            and entry.get('outgoing_link_id')
            and self.current_link == entry.get('controlled_link_id')
        )

    def right_turn_entry_ready(self, entry, path_verified, progress):
        """Validate a physical right-turn entry in MORAI."""
        if not self.unprotected_right_allowed(entry, path_verified):
            return False

        stopline = (
            entry.get('physical_stopline_id')
            or entry.get('stop_line_id')
        )
        stop_arc = entry.get('stop_arc_m')
        exit_arc = entry.get('outgoing_end_arc_m')

        return bool(
            stopline
            and finite(progress)
            and finite(stop_arc)
            and finite(exit_arc)
            and finite(entry.get('front_offset_m'))
            and entry['front_offset_m'] >= 0.
            and progress + entry['front_offset_m'] < stop_arc < exit_arc
        )

    def observe_morai_objects(self, msg, now, expected_signs=()):
        stamp = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        clear = (msg.header.frame_id == 'ObjectInfo' and 0 <= now-stamp <= 400_000_000
                 and msg.num_of_npcs == msg.num_of_pedestrian == 0
                 and not (msg.npc_list or msg.pedestrian_list)
                 and msg.num_of_obstacle == len(msg.obstacle_list) == len(expected_signs)
                 and all(sum(
                     obj.name == model and math.dist((obj.position.x, obj.position.y), (x, y)) <= .15
                     and math.hypot(obj.velocity.x, obj.velocity.y) < .02 for obj in msg.obstacle_list
                 ) == 1 for model, x, y in expected_signs))
        if not clear or (self.scene_stamp is not None and stamp < self.scene_stamp):
            self.empty_scene_since = self.scene_stamp = self.scene_received = None
            return
        if self.scene_stamp == stamp:
            return
        if self.scene_stamp is None or stamp-self.scene_stamp > 400_000_000:
            self.empty_scene_since = stamp
        self.scene_stamp, self.scene_received = stamp, now

    def morai_scene_clear(self, now):
        return (self.empty_scene_since is not None and self.scene_stamp-self.empty_scene_since >= 2_000_000_000
                and 0 <= now-self.scene_stamp <= 400_000_000
                and 0 <= now-self.scene_received <= 400_000_000)

    stop_only = False

    def reset(self):
        self.terminal_brake_cap = None
        self.candidate_selector=TrafficLightCandidateSelector();self.selection_diagnostics={};self._selected_track_id=None
        self.cleared=set();self.approached=False;self.crossed=False;self.late_pass=False
        self.last_source=0;self.green_since=None;self.green_count=0;self.entry_authorized=False
        self.active_signal=None;self.red_since=None;self.red_count=0;self.red_last=None;self.stable_red=False;self.sample_source=None;self.sample_color=None
        self.stop_latched=False;self.stop_requested=False;self.comfort_stop_selected=False;self.last_progress=None;self.last_now=None
        self.yellow_committed = False
        self.visibility_exit_until_ns = 0
        self.green_near_image_edge_ns = 0
        self.green_edge_box = None
        self.right_full_stop = False
        self.boundary_hold = False
        self.boundary_hold_reason = None
        self.approach_recovery_key = None
        self.small_signal_approach_key = None
        self.small_signal_stop_reason = None
        self.small_signal_recovery_key = None
        self.small_signal_recovery_since = None
        self.small_signal_recovery_stamp = None
        self.small_signal_recovery_count = 0
        self.boundary_key = self.detected_hold_key = None
        self.passed_candidates = set()
        self.camera_stamp = 0
        self.veto_recovery = None
        self.view_start = self.view_stamp = self.stripe_stamp = None
        self.unsignalled_stop = False
        self.unsignalled_blocked = False
        self.veto_stop = False
        self.stoplines_observed_ahead = set()
        self.previous_line = None
        self.entry_evidence = None
        self.right_entry_evidence = None
        self.interrupted_entry = None
        self.traversal = None

    @classmethod
    def from_file(cls,path):
        try:return cls(json.loads(Path(path).read_text())) if path else cls()
        except (OSError,ValueError):return cls()

    def observe(self,raw,now):
        try:self.payload=json.loads(raw) if isinstance(raw,str) else raw
        except (ValueError,TypeError):self.payload=None
        self.received=now

    def observe_state(self,raw,now):
        self.observed_state=raw if raw in ('RED','GREEN','YELLOW','UNKNOWN') else 'UNKNOWN'
        self.state_received=now

    def observe_detector(self,raw,now,camera_topic='/camera/image/compressed'):
        """Adapt the active YOLO detector without inventing stamp/ROI ownership."""
        try:
            p=json.loads(raw);stamp=p['stamp']
            rows=[]
            for d in p['predictions']:
                x,y,w,h=(d[k] for k in ('x','y','w','h'))
                rows.append(dict(class_name=d['label'].strip().lower(),confidence=d['confidence'],
                    box_xyxy=[x-w/2,y-h/2,x+w/2,y+h/2], lamp_evidence=d.get('lamp_evidence')))
            self.observe(dict(schema=1,status='OK',
                source_stamp_ns=stamp['sec']*1_000_000_000+stamp['nanosec'],
                source_topic=camera_topic,frame_id=p['frame_id'],
                image_size=[p['image_width'],p['image_height']],detections=rows,
                intersection_view=p.get('intersection_view'), state=p.get('state','UNKNOWN')),now)
        except (AttributeError,KeyError,TypeError,ValueError):self.observe(None,now)

    def fresh_visible_view(self, now):
        frame = self.payload or {}
        if not isinstance(frame, dict):
            return False
        stamp = frame.get('source_stamp_ns')
        if (type(stamp) is not int or stamp <= 0 or stamp < self.camera_stamp
                or not 0 <= now-stamp <= 500_000_000 or not finite(self.received)
                or not 0 <= now-self.received <= 500_000_000):
            return False
        self.camera_stamp = stamp
        roi = self.config['ego_roi']
        view = frame.get('intersection_view')
        return (frame.get('schema') == 1 and frame.get('status') == 'OK'
                and frame.get('source_topic') == roi['camera_topic']
                and frame.get('frame_id') == roi['camera_frame_id']
                and frame.get('image_size') == roi['image_size']
                and isinstance(view, dict) and view.get('visible') is True
                and type(view.get('lamp_veto')) is bool)

    def fresh_empty_view(self, now):
        return (self.fresh_visible_view(now) and self.payload.get('detections') == []
                and self.payload.get('state') == 'UNKNOWN'
                and self.payload['intersection_view']['lamp_veto'] is False)

    def camera_boundaries(self, ordered, progress, now, context):
        empty = self.fresh_empty_view(now)
        # After a lamp-only warning require distinct clear observations before
        # dropping an anonymous boundary. Repeated planning ticks do not count.
        if not empty:
            if (self.fresh_visible_view(now) and self.payload.get('detections') == []
                    and self.payload['intersection_view']['lamp_veto']):
                self.veto_recovery = []
            elif self.veto_recovery is not None:
                self.veto_recovery = []
        elif self.veto_recovery is not None:
            stamps = self.veto_recovery
            if stamps and self.camera_stamp - stamps[-1] > 500_000_000:
                stamps.clear()
            if not stamps or self.camera_stamp > stamps[-1]:
                stamps.append(self.camera_stamp)
            if len(stamps) >= 3:
                self.veto_recovery = None
            else:
                empty = False
        active = []
        for entry in ordered:
            if entry_key(entry) in self.cleared:
                continue
            if not entry.get('blocker'):
                active.append(entry)
                continue
            link = entry['controlled_link_id']
            key = entry_key(entry)
            if (entry['blocker'] == 'UNREVIEWED_SIGNAL_LINK'
                    and (entry['outgoing_link_id'] or not getattr(self, 'terminal_lines', {}).get(link))):
                if key in self.passed_candidates:
                    continue
                # A physical line and nearby heads still need positive authority.
                if (entry.get('approach_line_id')
                        or entry.get('physical_stopline_id')):
                    active.append(entry)
                    break
                # MORAI: a search boundary is not a physical stopline.
                search_end = entry.get('search_link_end_arc_m')
                if (
                    self.morai_unprotected_right
                    and self.camera_first_unreviewed
                    and finite(search_end)
                    and not entry.get('physical_stopline_id')
                    and not entry.get('approach_line_id')
                    and not entry.get('stop_line_id')
                    and not getattr(self, 'terminal_lines', {}).get(link)
                    and hasattr(self, 'route_stopline_index')
                    and not any(
                        entry['stop_arc_m'] <= row['stop_arc_m'] <= search_end
                        for row in self.route_stopline_index
                    )
                ):
                    context.setdefault('deferred_unreviewed_link', link)
                    context['virtual_boundary_skipped'] = True
                    continue

                if empty and key != self.detected_hold_key:
                    context.setdefault('deferred_unreviewed_link', link)
                    if progress > entry['stop_arc_m']:
                        self.passed_candidates.add(key)
                    continue
            active.append(entry)
            break
        return active

    def reset_green(self):self.green_since=None;self.green_count=0

    def route_head_detection(self, entry, frame, now):
        """Bind a unique exposure to the active stop line AND outgoing link."""
        heads = getattr(getattr(self, 'road_limits', None), 'vehicle_signal_heads', [])
        pose = getattr(self, 'camera_pose', None)
        matches = []
        diagnostics = self.selection_diagnostics
        diagnostics.update(route_signal_matches=matches, detection_count=len(frame['detections']),
                           lamp_permissions=signal_permissions(None, None, entry.get('lamp_layout')))
        diagnostics.update(route_next_stopline_id=entry['stop_line_id'],
                           route_next_signal_ids=[h['id'] for h in heads
                                                  if h.get('owner_line') == entry['stop_line_id']])
        if (not getattr(self, 'require_lamp_fusion', False) or not self.fresh_visible_view(now)
                or self.current_link != entry['controlled_link_id']
                or not follows_connector(entry, getattr(self, 'local_points', None))):
            return None, 'LOCAL_CONNECTOR_UNCONFIRMED'
        route_ids = {h['id'] for h in entry['map_signal_candidates']
                     if h.get('owner_line') == entry['stop_line_id']
                     and h.get('link_id') == entry['outgoing_link_id']}
        local = []
        line = dict(entry, signal_candidates=entry['map_signal_candidates'])
        for row in frame['detections']:
            kind, head_id = match_route_head(line, heads, pose, row)
            if kind == 'UNKNOWN':
                # A conflicting or ambiguous box over a route head must veto.
                for head in entry['map_signal_candidates']:
                    if match_route_head(line, [head], pose, row)[0] == 'LOCAL_HEAD':
                        return None, 'MAP_HEAD_NOT_UNIQUE'
            if kind == 'LOCAL_HEAD' and head_id in route_ids:
                local.append((head_id, row))
            elif head_id and any(h['id'] == head_id and h.get('owner_line') == entry['stop_line_id']
                                 for h in heads):
                kind = 'OTHER_LINK'
            matches.append(dict(kind=kind, signal_id=head_id, state=row['class_name']))
        if not local:
            return None, 'NO_ELIGIBLE_EGO_ROI_DETECTION'
        if len(local) != 1:
            return None, 'MAP_HEAD_NOT_UNIQUE'
        head_id, row = local[0]
        diagnostics['signal_id'] = head_id
        # The compact housing must also cover the projected centre. The
        # wider association tolerance alone cannot establish a small green.
        head = next(h for h in entry['map_signal_candidates'] if h['id'] == head_id)
        left, _, right, _ = row['box_xyxy']
        u = projected_head(dict(entry, map_signal_candidates=[head], nearby_heads=[head]),
                           pose, right-left)
        diagnostics['projection_inside_box'] = u is not None and left <= 640*u <= right
        return row, None

    def signal(self,a,now,*,near_stop=False,expected_x=.5):
        p=self.payload
        self.selection_diagnostics={}
        try:
            source=p['source_stamp_ns']
            if not (p['schema']==1 and p['status']=='OK' and isinstance(source,int) and source>0
                and 0<=(now-source)/1e9<=.5 and self.received is not None and 0<=(now-self.received)/1e9<=.5
                and source>=self.last_source):return 'UNKNOWN',None,'MISSING_STALE_OR_UNORDERED_EVIDENCE'
            if p['source_topic']!=a['camera_topic'] or p['frame_id']!=a['camera_frame_id'] or p['image_size']!=a['image_size']:return 'UNKNOWN',None,'CAMERA_BINDING_MISMATCH'
            # MORAI: YOLO-only signal decision.
            if not getattr(self, 'require_lamp_fusion', False):
                state, diagnostics = self.candidate_selector.select(
                    p['detections'], dict(a, yolo_only_trial=True), source,
                    near_stop=near_stop,
                    expected_x=expected_x,
                    directional=True,
                    same_head_straight=False)
                self.selection_diagnostics = diagnostics
                return state or 'UNKNOWN', source, diagnostics['selection_reason']

            group = a.get('inferred') == 'route_heads'
            if group:
                row, reason = self.route_head_detection(a, p, now)
                if reason:
                    return 'UNKNOWN', source, reason
                p = dict(p, detections=[row])
            if a.get('inferred') == 'no_mapped_head':
                # A distant lamp is not permission. Only exclude a
                # geometrically distinct mapped head from the local search.
                remote = self.remote_head(a, p)
                if remote:
                    self.selection_diagnostics = dict(other_intersection_head=remote)
                    return 'UNKNOWN', source, 'OTHER_INTERSECTION_HEAD'
            if a.get('inferred') in ('direct_head', 'shared_head'):
                if a['inferred'] == 'shared_head' and (
                        self.current_link not in (a['controlled_link_id'], a['outgoing_link_id'])
                        or not follows_connector(a, getattr(self, 'local_points', None))):
                    return 'UNKNOWN', None, 'LOCAL_CONNECTOR_UNCONFIRMED'
                if not getattr(self, 'require_lamp_fusion', False):
                    return 'UNKNOWN', None, 'LAMP_FUSION_REQUIRED'
                width = None
                if p['detections'] == [] and p.get('state') == 'UNKNOWN':
                    self.selection_diagnostics = dict(detection_count=0)
                    return 'UNKNOWN', source, 'NO_ELIGIBLE_EGO_ROI_DETECTION'
                if a['inferred'] == 'shared_head':
                    # Reject overlapping/conflicting boxes; a box can be excluded
                    # only if it uniquely projects onto a different mapped head.
                    local = []
                    for row in p['detections']:
                        left, _, right, _ = row['box_xyxy']
                        center = (left+right)/2
                        owners = []
                        for head in a['nearby_heads']:
                            u = projected_head(dict(a, map_signal_candidates=[head]),
                                               getattr(self, 'camera_pose', None), right-left)
                            if u is not None and abs(center-640*u) <= 16:
                                owners.append(head)
                        if len(owners) != 1:
                            return 'UNKNOWN', None, 'MAP_HEAD_PROJECTION_AMBIGUOUS'
                        if owners[0]['id'] == a['map_signal_candidates'][0]['id']:
                            local.append(row)
                        elif not owners[0].get('owner_line') or owners[0]['owner_line'] == a['stop_line_id']:
                            return 'UNKNOWN', None, 'MAP_HEAD_NOT_UNIQUE'
                    if len(local) > 1:
                        from edgenode_planning.traffic_light_candidates import iou

                        def compatible_green(row):
                            evidence = row.get('lamp_evidence') or {}
                            lamps = evidence.get('lamps') or {}
                            return (
                                row.get('class_name') in ('green', 'left_green')
                                and evidence.get('layout') == HORIZONTAL_RYLG
                                and evidence.get('valid') is True
                                and lamps.get('green') is True
                                and lamps.get('red') is False
                                and lamps.get('yellow') is False
                                and isinstance(lamps.get('left_arrow'), bool)
                                and (
                                    row['class_name'] != 'left_green'
                                    or lamps['left_arrow'] is True
                                )
                            )

                        same_physical_head = (
                            a.get('movement') == 'straight'
                            and len(a.get('map_signal_candidates', [])) == 1
                            and all(compatible_green(row) for row in local)
                            and all(
                                row['lamp_evidence']['lamps']
                                == local[0]['lamp_evidence']['lamps']
                                for row in local
                            )
                            and all(
                                iou(first['box_xyxy'], second['box_xyxy']) >= .80
                                for i, first in enumerate(local)
                                for second in local[i+1:]
                            )
                        )

                        if same_physical_head:
                            local = [max(
                                local,
                                key=lambda row: (
                                    row['class_name'] == 'left_green'
                                    if row['lamp_evidence']['lamps']['left_arrow']
                                    else row['class_name'] == 'green',
                                    row['confidence'],
                                ),
                            )]

                    if len(local) != 1:
                        return 'UNKNOWN', None, 'MAP_HEAD_NOT_UNIQUE'
                    p = dict(p, detections=local)
                    left, _, right, _ = local[0]['box_xyxy']
                    width = right-left
                if a['inferred'] == 'direct_head':
                    # Resolve the mapped head using actual YOLO box width.
                    local = []
                    for row in p['detections']:
                        left, _, right, _ = row['box_xyxy']
                        candidate_width = right - left
                        candidate_u = projected_head(
                            a, getattr(self, 'camera_pose', None),
                            candidate_width
                        )
                        if (candidate_u is not None
                                and abs((left + right) / 2
                                        - 640 * candidate_u) <= 16):
                            local.append((row, candidate_width))

                    if len(local) != 1:
                        return 'UNKNOWN', None, 'MAP_HEAD_NOT_UNIQUE'

                    p = dict(p, detections=[local[0][0]])
                    width = local[0][1]

                u = projected_head(a, getattr(self, 'camera_pose', None), width)
                if u is None:
                    return 'UNKNOWN', None, 'MAP_HEAD_PROJECTION_AMBIGUOUS'
                if width is not None and abs((left+right)/2 - 640*u) > 16:
                    return 'UNKNOWN', None, 'HEAD_POSITION_MISMATCH'
                expected_x = u
                a = dict(a, roi_xyxy_norm=[u-.04, 0., u+.04, .45])
                if sum(abs((d['box_xyxy'][0]+d['box_xyxy'][2])/1280.-u) <= .04
                       for d in p['detections']) != 1:
                    return 'UNKNOWN', None, 'MAP_HEAD_NOT_UNIQUE'
            if a.get('association_id') in (MODE, REVIEWED_MODE):
                directional = a['association_id'] == REVIEWED_MODE
                single_reviewed_straight = (
                    directional and getattr(self, 'require_lamp_fusion', False)
                    and a.get('movement') == 'straight'
                    and len(a.get('map_signal_candidates', [])) == 1
                    and a.get('lamp_layout') == HORIZONTAL_RYLG
                )
                state,diagnostics=self.candidate_selector.select(p['detections'],a,source,
                    near_stop=near_stop,expected_x=expected_x, directional=directional,
                    same_head_straight=single_reviewed_straight)
                if group:
                    diagnostics.update(self.selection_diagnostics)
                    if diagnostics['selected_track_id'] is not None:
                        diagnostics['selected_track_id'] = (diagnostics['signal_id'], diagnostics['selected_track_id'])
                self.selection_diagnostics=diagnostics
                if getattr(self, 'require_lamp_fusion', False):
                    selected = diagnostics['selected_candidate']
                    evidence = p['detections'][selected['index']].get('lamp_evidence') if selected else None
                    if (group and diagnostics['projection_inside_box']
                            and a['movement'] == 'straight' and state == 'GREEN'
                            and isinstance(evidence, dict) and evidence.get('valid') is False
                            and evidence.get('layout') == HORIZONTAL_RYLG
                            and evidence.get('reason') == 'INSUFFICIENT_RESOLUTION_OR_ASPECT'):
                        extra = evidence.get('native_round_green')
                        if (isinstance(extra, dict) and extra.get('reason') == 'NATIVE_ROUND_GREEN'
                                and finite(extra.get('component_area')) and extra['component_area'] >= 9):
                            evidence = extra
                    tracked_straight = bool(single_reviewed_straight and selected
                                            and (selected['iou'] >= .65 or (
                                                self.entry_authorized and len(p['detections']) == 1
                                                and selected.get('vertical_motion_iou', 0.) >= .8))
                                            and not diagnostics['target_switched'])
                    permissions = signal_permissions(state, evidence, a.get('lamp_layout'),
                                                     same_head_straight=tracked_straight,
                                                     same_head_left=bool(directional and selected
                                                         and a.get('movement') == 'left'
                                                         and len(a.get('map_signal_candidates', [])) == 1
                                                         and diagnostics.get('candidate_count') == 1
                                                         and selected['iou'] >= .5
                                                         and not diagnostics['target_switched']))
                    if permissions['valid'] and single_reviewed_straight and permissions['straight_allowed']:
                        for candidate in diagnostics['candidates']:
                            if candidate['rejection'] != 'SAME_HEAD_GREEN_VARIANT':
                                continue
                            other = p['detections'][candidate['index']].get('lamp_evidence')
                            variant = signal_permissions(candidate['class_name'].upper(), other,
                                                         a.get('lamp_layout'),
                                                         same_head_straight=tracked_straight)
                            if not variant['valid'] or not variant['straight_allowed']:
                                permissions.update(valid=False, straight_allowed=False, left_turn_allowed=False,
                                                   reason='SAME_HEAD_LAMP_DISAGREEMENT')
                                break
                    if group:
                        # Do not infer the straight indication from an arrow label.
                        permissions['straight_allowed'] &= state == 'GREEN'
                        permissions['left_turn_allowed'] &= state == 'LEFT_GREEN'
                    self.selection_diagnostics['lamp_permissions'] = permissions
                    if permissions['valid'] and a.get('unanimous_signal_group') is True:
                        for candidate in diagnostics['candidates']:
                            if candidate['index'] == selected['index'] or candidate['score'] is None or candidate['rejection']:
                                continue
                            other = p['detections'][candidate['index']].get('lamp_evidence')
                            if not signal_permissions(state, other, a.get('lamp_layout'))['valid']:
                                permissions.update(valid=False, straight_allowed=False, left_turn_allowed=False,
                                                   reason='OPENCV_GROUP_DISAGREEMENT')
                                break
                    if not permissions['valid']:
                        return 'UNKNOWN', source, permissions['reason'] if selected else diagnostics['selection_reason']
                return state or 'UNKNOWN',source,diagnostics['selection_reason']
            w,h=p['image_size'];x1,y1,x2,y2=a['roi_xyxy_norm'];states=[];boxes=[]
            if not all(finite(v) and v>0 for v in (w,h)):return 'UNKNOWN',None,'INVALID_IMAGE_SIZE'
            for d in p['detections']:
                b=d['box_xyxy'];conf=d['confidence']
                if len(b)!=4 or not all(finite(v) for v in b) or not finite(conf) or not 0<=conf<=1:continue
                if not 0<=b[0]<b[2]<=w or not 0<=b[1]<b[3]<=h:continue
                if x1*w<=b[0] and y1*h<=b[1] and b[2]<=x2*w and b[3]<=y2*h:
                    boxes.append(b)
                    states.append({'red':'RED','yellow':'YELLOW','green':'GREEN'}.get(d['class_name'],'UNKNOWN') if conf>=a.get('min_confidence',.25) else 'UNKNOWN')
            state='RED' if 'RED' in states else 'YELLOW' if 'YELLOW' in states else 'GREEN' if states and set(states)=={'GREEN'} else 'UNKNOWN'
            return state,source,'ROI_EVIDENCE' if states else 'NO_TARGET_DETECTION'
        except (KeyError,TypeError,ValueError):return 'UNKNOWN',None,'INVALID_EVIDENCE'

    def check_interruption(self, previous, interrupted, entry, context, now):
        if previous and self._selected_track_id is not None:
            interrupted = (previous, self._selected_track_id, self.last_source, False)
        if not interrupted:
            return None
        proof, track, gap_stamp, restored = interrupted
        if (proof[0] != entry_key(entry) or not 0 <= now-proof[2] <= 300_000_000
                or not 0 <= now-proof[3] <= 400_000_000 or entry.get('signal_release_pending')):
            return None
        if (context.get('detection_count') == 0 and not restored
                and (entry.get('inferred') not in ('direct_head', 'shared_head', 'route_heads') or self.fresh_empty_view(now))
                and context.get('evidence_reason') == 'NO_ELIGIBLE_EGO_ROI_DETECTION'
                and self.last_source == gap_stamp > proof[3]):
            return interrupted
        permissions = context.get('lamp_permissions') or {}
        direction = {'straight': 'straight_allowed', 'left': 'left_turn_allowed'}.get(entry['movement'])
        if (self.last_source > gap_stamp and context.get('selected_track_id') == track
                and not context.get('target_switched') and permissions.get('valid')
                and permissions.get(direction) and context.get('candidate_count') == 1):
            return proof, track, gap_stamp, True
        return None

    def decision(self,enabled,route,progress,speed,now,heading_diff=0.,route_node_ids=None,ego_yaw=None,
                 *, current_link=None, path_verified=None):
        mode = self.config.get('mode') if isinstance(self.config, dict) else None
        mapped = mode == MAP_MODE
        reviewed = mode in (REVIEWED_MODE, MAP_MODE)
        track_traversal = mapped and path_verified is not None
        self.current_link = current_link
        active_entry = None
        traversal_transition = None
        context=dict(signal_id=None,state='UNKNOWN',distance_to_stopline_m=None,front_distance_to_stopline_m=None,
            distance_to_stop_m=None,waiting=False,phase='DISABLED',binding_failure_reason=None,
            route_association_verified=False,stop_feasible=None,required_stop_distance_m=None)
        context.update(self.crosswalk.diagnostics(now), route_progress_m=progress,
                       previous_intersection_id=self.previous_line)
        def result(reason,hold=False,cap=None,phase=None):
            if track_traversal:
                distance = context['front_distance_to_stopline_m']
                authorized = (phase in ('GO_ON_GREEN', 'YELLOW_COMMITTED',
                                        'STRAIGHT_ENTRY_COMMITTED', 'LEFT_ENTRY_COMMITTED',
                                        'UNSIGNALLED_ENTRY', 'MORAI_RIGHT_ENTRY')
                              and not hold and cap is None)
                previous = self.entry_evidence
                self.right_entry_evidence = None
                interrupted = self.interrupted_entry
                self.entry_evidence = self.interrupted_entry = None
                if reason == 'OVERHEAD_GREEN_ENTRY':
                    self.entry_evidence = previous
                elif (authorized and path_verified and active_entry is not None
                        and current_link == active_entry['controlled_link_id'] and distance is not None
                        and distance > 0.):
                    evidence_stamp = (
                        now if phase == 'MORAI_RIGHT_ENTRY'
                        else self.last_source
                    )
                    candidate = context.get('selected_candidate') or {}
                    center = candidate.get('center')
                    # A close overhead head can leave the camera during entry.
                    # Only a single, fused, high-in-frame target qualifies.
                    overhead_track = (
                        context.get('selected_track_id')
                        if active_entry.get('inferred') in ('direct_head', 'shared_head', 'route_heads')
                        and center and center[1] <= .15 * active_entry['image_size'][1]
                        and context.get('detection_count') == context.get('candidate_count') == 1
                        else None
                    )
                    self.entry_evidence = (
                        entry_key(active_entry),
                        distance,
                        now,
                        evidence_stamp,
                        phase == 'GO_ON_GREEN' and bool(
                            (
                                context.get('lamp_permissions', {}).get('valid')
                                if getattr(self, 'require_lamp_fusion', False)
                                else (
                                    context.get('route_association_verified') is True
                                    and context.get('selected_track_id') is not None
                                    and not context.get('ambiguous')
                                    and (active_entry.get('movement'), context.get('state')) in (
                                        ('straight', 'GREEN'),
                                        ('straight', 'LEFT_GREEN'),
                                        ('left', 'LEFT_GREEN'),
                                        ('left', 'LEFT_RED'),
                                    )
                                )
                            )
                            and not context.get('target_switched')),
                        overhead_track,
                    )
                    if phase == 'MORAI_RIGHT_ENTRY':
                        self.right_entry_evidence = self.entry_evidence
                elif (reason == 'SIGNAL_PERMISSION_UNCONFIRMED' and path_verified
                      and active_entry and current_link == active_entry['controlled_link_id']
                      and distance is not None and 0 < distance <= .5 and speed > .3
                      and context.get('required_stop_distance_m', 0.) > distance):
                    # No motion authority on a missed frame. Retain the original
                    # proof only for checking an already moving bumper crossing.
                    self.interrupted_entry = self.check_interruption(
                        previous, interrupted, active_entry, context, now)
                if phase == 'UNAVAILABLE':
                    stage = 'CROSSING_UNVERIFIED' if reason == 'UNVERIFIED_STOP_LINE_CROSSING' else 'PATH_UNVERIFIED'
                elif not path_verified:
                    stage = 'PATH_UNVERIFIED'
                elif traversal_transition:
                    stage = traversal_transition
                elif self.traversal:
                    stage = 'INTERSECTION_TRAVERSAL'
                elif authorized:
                    stage = 'ENTRY_AUTHORIZED'
                elif phase == 'WAITING_SIGNAL' and context['state'] in ('RED', 'LEFT_RED'):
                    stage = 'RED_WAIT'
                elif phase in ('WAITING_SIGNAL', 'APPROACH_STOP'):
                    stage = 'VERIFYING_DIRECTION' if context['state'] not in ('RED', 'LEFT_RED') else 'INTERSECTION_APPROACH'
                elif phase == 'CRUISE_BEFORE_APPROACH':
                    stage = 'INTERSECTION_APPROACH'
                else:
                    stage = 'ROAD_CRUISE'
                if (
                    self.traversal
                    and self.traversal.get('unprotected_right')
                    and traversal_transition != 'INTERSECTION_EXITED'
                ):
                    context['entry_cap_kmh'] = min(
                        context.get('entry_cap_kmh', 20.0),
                        20.0,
                    )
                    context['right_turn_policy'] = 'MORAI_UNPROTECTED_RIGHT'

                context.update(intersection_stage=stage, intersection_crossing=self.traversal)
                if traversal_transition == 'INTERSECTION_EXITED':
                    self.approach_recovery_key = None
                    self.traversal = None
            context.update(active_intersection_id=context.get('stop_line_id'),
                           active_stopline_id=context.get('stop_line_id'),
                           active_signal_id=context.get('signal_id'),
                           crossing_verified=self.traversal is not None or traversal_transition == 'INTERSECTION_EXITED')
            return dict(context,enabled=enabled,hold=hold,speed_cap_kmh=cap,signal_speed_cap_kmh=cap,
                reason=reason,phase=phase or context['phase'],waiting=hold,green_frames=self.green_count,
                stop_requested=cap is not None,evidence_count=context.get('red_frames',0),
                stopline=context.get('stop_line_id'),association=context.get('association_id'),
                green_stable_sec=(now-self.green_since)/1e9 if self.green_since is not None else 0.)
        def fault(reason):
            self.small_signal_recovery_key = None
            self.small_signal_recovery_since = None
            self.small_signal_recovery_stamp = None
            self.small_signal_recovery_count = 0
            if reason == 'UNVERIFIED_STOP_LINE_CROSSING':
                context.setdefault('crossing_failure_reason', 'MISSING_OR_STALE_PERMISSION')
            context['binding_failure_reason']=reason
            if reviewed:
                self.reset_green()
                self.entry_authorized = False
                self.visibility_exit_until_ns = self.green_near_image_edge_ns = 0
                self.green_edge_box = None
                self.last_progress = self.last_now = None
                self.unsignalled_stop = False
                self.view_start = self.stripe_stamp = None
                return result(reason,True,0.,'UNAVAILABLE')
            self.reset()
            return result(reason,False,None,'UNAVAILABLE')
        if not enabled:
            self.reset()
            if not isinstance(self.config,dict) or self.config.get('verified') is not True:context['binding_failure_reason']='ASSOCIATION_NOT_VERIFIED'
            return result('DISABLED')
        c=self.config
        fallback=isinstance(c,dict) and c.get('mode')==MODE
        unverified_camera = fallback or reviewed
        context.update(fallback_used=fallback,association_mode=mode if reviewed else MODE if fallback else 'VERIFIED_SIGNAL_BINDING')
        if getattr(self, 'require_lamp_fusion', False):
            context['lamp_permissions'] = signal_permissions(None, None, None)
            if not reviewed:
                return fault('REVIEWED_LAMP_LAYOUT_REQUIRED')
        if not isinstance(c,dict) or (not unverified_camera and c.get('verified') is not True) or not route:return fault('ASSOCIATION_NOT_VERIFIED')
        try:
            digest=route_digest(route['points'])
            route_identity = (digest, tuple(route['link_ids']))
            if self._route_digest != route_identity:
                self.reset();self._route_digest = route_identity
            if not unverified_camera and c['route_sha256']!=digest:return fault('ROUTE_BINDING_MISMATCH')
            policy=c.get('stop_policy',{})
            if not unverified_camera and policy.get('braking_verified') is not True:return fault('STOPPING_POLICY_NOT_VERIFIED')
            decel=policy.get('deceleration_mps2');reaction=policy.get('reaction_sec')
            if not finite(decel) or not 0<decel<=1.5 or not finite(reaction) or not 0<reaction<=5:return fault('INVALID_STOPPING_POLICY')
            if unverified_camera:
                cache_key = (route_identity, tuple(route_node_ids or []),
                             tuple(map(tuple, route['link_point_ranges'])) if mapped else (),
                             self.camera_first_unreviewed)
                if self._fallback_cache is None or self._fallback_cache[0]!=cache_key:
                    if mapped:
                        self.route_stopline_index = route_stopline_candidates(
                            route,
                            getattr(self, 'road_limits', None),
                        )
                        entries = map_associations(c, route, getattr(self, 'road_limits', None),
                                                   camera_first=self.camera_first_unreviewed)
                    elif reviewed:
                        entries = reviewed_associations(c, route, route_node_ids, digest)
                    else:
                        entries = associations_for_route(c, route, route_node_ids)
                    self._fallback_cache=(cache_key,entries)
                entries=self._fallback_cache[1]
            else:entries=c['associations']
            if (not mapped and not entries) or any(not isinstance(a,dict) for a in entries):return fault('NO_VERIFIED_STOP_LINES')
            ordered=sorted(entries,key=lambda a:a['stop_arc_m'])
            if len({entry_key(a) for a in ordered})!=len(ordered):return fault('AMBIGUOUS_SIGNAL_BINDING')
            for a in ordered:
                if mapped and a.get('blocker'):
                    if (not all(finite(a[k]) and a[k] >= 0 for k in
                                ('stop_arc_m', 'front_offset_m', 'buffer_m')) or a['buffer_m'] <= 0):
                        return fault('INVALID_STOPPING_POLICY')
                    continue
                if getattr(self, 'require_lamp_fusion', False) and a.get('lamp_layout') != HORIZONTAL_RYLG:
                    return fault('REVIEWED_LAMP_LAYOUT_REQUIRED')
                keys=['stop_arc_m','front_offset_m','buffer_m','clearance_m','approach_m','max_heading_error_deg']
                movements = ('straight','left','right','unknown') if reviewed else ('route_color_fallback',) if fallback else ('straight',)
                if (not all(finite(a[k]) and a[k]>=0 for k in keys) or a['buffer_m']<=0 or (not unverified_camera and a['clearance_m']<=0)
                    or a['approach_m']<=0 or not 0<a['max_heading_error_deg']<=45
                    or a['controlled_link_id'] not in route['link_ids'] or a['movement'] not in movements):return fault('BINDING_GEOMETRY_OR_MOVEMENT_UNVERIFIED')
                if not unverified_camera and any(a.get(k) is not True for k in ['stop_line_binding_verified','front_offset_verified','camera_binding_verified']):return fault('BINDING_EVIDENCE_NOT_VERIFIED')
                if not mapped:
                    resolve(route['points'], a['stop_line_xy'], a['stop_arc_m'])
                roi=a['roi_xyxy_norm']
                if len(roi)!=4 or not all(finite(v) and 0<=v<=1 for v in roi) or not roi[0]<roi[2] or not roi[1]<roi[3]:return fault('INVALID_CAMERA_ROI')
            if not all(finite(v) for v in [progress,speed,now,heading_diff]) or progress<0 or speed<0:return fault('POSE_OR_SPEED_INVALID')
            if self.morai_right_trial and not self.morai_scene_clear(now):
                return fault('MORAI_RIGHT_TRIAL_SCENE_NOT_CLEAR')
            if self.last_progress is not None:
                dt=(now-self.last_now)/1e9
                if not 0<=dt<=.6 or progress<self.last_progress-1 or progress-self.last_progress>max(2.,speed*dt+1.):return fault('PROGRESS_DISCONTINUITY')
            if mapped and self.camera_first_unreviewed and path_verified and ordered:
                coverage = getattr(self, 'road_limits', None)
                # Retire search boundaries only inside a known clear connector.
                # This is not a crossing and grants no permission to the next line.
                for candidate in ordered:
                    if candidate['stop_arc_m'] >= progress:
                        break
                    if candidate['controlled_link_id'] != current_link:
                        continue
                    end = candidate.get('search_link_end_arc_m')
                    if (end is not None and current_link in getattr(coverage, 'clear_connector_interiors', ())
                            and candidate['stop_arc_m'] + candidate['front_offset_m']
                                + candidate['buffer_m'] < progress < end):
                        self.passed_candidates.add(entry_key(candidate))

                # A physical origin is historical only on the initial verified
                # pose, never after approaching or holding at that line.
                start = ordered[0]
                end = start.get('origin_link_end_arc_m')
                if (end is not None and self.last_progress is None and self.boundary_key is None
                        and current_link == start['controlled_link_id']
                        and start['front_offset_m'] + start['buffer_m'] < progress < end
                        and getattr(coverage, 'connector_origin_lines', {}).get(current_link)
                            == start['physical_stopline_id']):
                    self.passed_candidates.add(entry_key(start))
            self.last_progress=progress;self.last_now=now
            if track_traversal and self.traversal and path_verified:
                exit_arc = self.traversal['exit_arc_m']
                outgoing = self.traversal['outgoing_link']
                following = self.traversal['following_link']
                if progress >= exit_arc and current_link in (outgoing, following):
                    traversal_transition = 'INTERSECTION_EXITED'
            if mapped and self.camera_first_unreviewed:
                ordered = self.camera_boundaries(ordered, progress, now, context)
            # Prior stoplines at startup do not imply that we observed an entry.
            for entry in ordered:
                right_key = entry_key(entry)
                right_proof = self.right_entry_evidence

                # MORAI-only crossing with previously recorded route authority.
                if (
                    mapped
                    and track_traversal
                    and self.morai_unprotected_right
                    and self.camera_first_unreviewed
                    and path_verified
                    and right_key not in self.cleared
                    and entry.get('geometric_movement') == 'right'
                    and entry.get('movement', 'right') == 'right'
                    and right_proof
                    and right_proof[0] == right_key
                    and right_proof[1] > 0.
                    and 0 <= now-right_proof[2] <= 500_000_000
                    and current_link in (
                        entry['controlled_link_id'],
                        entry['outgoing_link_id'],
                    )
                    and progress + entry['front_offset_m'] >= entry['stop_arc_m']
                    and finite(entry.get('outgoing_end_arc_m'))
                    and progress < entry['outgoing_end_arc_m']
                    and self.fresh_visible_view(now)
                ):
                    line_id = (
                        entry.get('physical_stopline_id')
                        or entry.get('stop_line_id')
                    )

                    if not line_id:
                        return fault('RIGHT_STOPLINE_UNVERIFIED')

                    self.traversal = dict(
                        unsignalled=False,
                        unprotected_right=True,
                        confirmed_green=False,
                        stopline=line_id,
                        crossed_at_m=progress,
                        movement='right',
                        stop_arc_m=entry['stop_arc_m'],
                        front_distance_before_m=right_proof[1],
                        outgoing_link=entry['outgoing_link_id'],
                        following_link=entry.get('following_link_id'),
                        exit_arc_m=entry['outgoing_end_arc_m'],
                    )

                    self.previous_line = line_id
                    self.cleared.add(right_key)
                    self.right_entry_evidence = None
                    self.entry_evidence = None
                    self.interrupted_entry = None
                    self.entry_authorized = False
                    self.stop_latched = False
                    self.boundary_hold = False
                    self.yellow_committed = False
                    self.active_signal = None
                    self._selected_track_id = None
                    self.reset_green()

                    context.update(
                        previous_intersection_id=line_id,
                        crossed_stopline_id=line_id,
                        right_turn_policy='MORAI_UNPROTECTED_RIGHT',
                        entry_cap_kmh=20.0,
                    )

                    traversal_transition = 'STOP_LINE_CROSSED'
                    continue

                if right_key in self.cleared:
                    continue

                if mapped and entry.get('blocker'):
                    break  # Never auto-clear an unknown boundary at startup.
                key = entry_key(entry)
                if key in self.cleared:
                    continue
                front = entry['stop_arc_m']-progress-entry['front_offset_m']
                if front > 0.:
                    if track_traversal:
                        self.stoplines_observed_ahead.add(key)
                    continue
                if track_traversal and key in self.stoplines_observed_ahead:
                    context.update(stop_line_id=entry['stop_line_id'], stop_arc_m=entry['stop_arc_m'],
                                   route_link_index=entry.get('route_link_index'),
                                   signal_id=(entry['map_signal_candidates'][0]['id']
                                              if entry.get('inferred') == 'shared_head' else entry.get('signal_id')),
                                   distance_to_stopline_m=front+entry['front_offset_m'],
                                   front_distance_to_stopline_m=front, crossing_threshold_m=entry['front_offset_m'])
                    # Right-turn authority must pass its own visibility and
                    # connector checks above, never the signal-only branch.
                    proof = None if right_proof else self.entry_evidence
                    recovered = self.interrupted_entry
                    if (not proof and recovered and recovered[0][0] == key
                            and 0 <= now-recovered[0][2] <= 300_000_000
                            and 0 <= now-recovered[0][3] <= 400_000_000):
                        proof = recovered[0]
                    context['permission_before_crossing'] = False
                    if (not path_verified or current_link not in (
                            entry['controlled_link_id'], entry['outgoing_link_id'])
                            or not proof or proof[0] != key or proof[1] <= 0.
                            or not 0 <= now-proof[2] <= 500_000_000
                            or not 0 <= now-proof[3] <= 500_000_000):
                        return fault('UNVERIFIED_STOP_LINE_CROSSING')
                    # The bumper crossed with fresh, route-bound permission.
                    # Do not sample the old lamp again. A pre-line interruption
                    # still requires same-track recovery, and unsignalled entries
                    # still require an unobstructed view.
                    context['authorization_age_ms'] = (now-proof[2])/1e6
                    if entry.get('inferred') == 'no_mapped_head':
                        state, source, _ = self.signal(entry, now, near_stop=True)
                        if (source is None or context.get('crosswalk_detected') or not self.unsignalled_stop
                                or not self.clear_view(now, entry, state, self.payload, progress)):
                            return fault('UNVERIFIED_STOP_LINE_CROSSING')
                    elif recovered and not recovered[3]:
                        if entry.get('inferred') not in ('direct_head', 'shared_head', 'route_heads'):
                            return fault('UNVERIFIED_STOP_LINE_CROSSING')
                        state, source, _ = self.signal(entry, now, near_stop=True)
                        diagnostics = self.selection_diagnostics
                        permissions = diagnostics.get('lamp_permissions') or {}
                        direction = {'straight': 'straight_allowed', 'left': 'left_turn_allowed'}.get(entry['movement'])

                        if getattr(self, 'require_lamp_fusion', False):
                            allowed = bool(
                                permissions.get('valid')
                                and permissions.get(direction)
                            )
                        else:
                            allowed = (
                                (entry['movement'], state) in (
                                    ('straight', 'GREEN'),
                                    ('straight', 'LEFT_GREEN'),
                                    ('left', 'LEFT_GREEN'),
                                    ('left', 'LEFT_RED'),
                                )
                                and not diagnostics.get('ambiguous')
                            )

                        if (not source or source <= recovered[2] or diagnostics.get('target_switched')
                                or diagnostics.get('selected_track_id') != recovered[1]
                                or not allowed):
                            return fault('UNVERIFIED_STOP_LINE_CROSSING')
                    context['permission_before_crossing'] = True
                    self.traversal = dict(unsignalled=entry.get('inferred') == 'no_mapped_head',
                                          stopline=entry['stop_line_id'], crossed_at_m=progress,
                                          confirmed_green=proof[4],
                                          movement=entry['movement'], stop_arc_m=entry['stop_arc_m'],
                                          front_distance_before_m=proof[1],
                                          outgoing_link=entry['outgoing_link_id'],
                                          following_link=entry['following_link_id'],
                                          exit_arc_m=entry['outgoing_end_arc_m'])
                    self.previous_line = entry['stop_line_id']
                    context.update(previous_intersection_id=self.previous_line,
                                   crossed_stopline_id=self.previous_line)
                    for field in ('stop_line_id', 'stop_arc_m', 'route_link_index', 'crossing_threshold_m'):
                        context.pop(field, None)
                    context.update(signal_id=None, distance_to_stopline_m=None, front_distance_to_stopline_m=None)
                    self.reset_green()
                    self.entry_authorized = self.stop_latched = self.yellow_committed = False
                    self._selected_track_id = None
                    self.active_signal = None
                    traversal_transition = 'STOP_LINE_CROSSED'
                elif (reviewed and self.active_signal == key
                        and self.approached and not (self.entry_authorized or self.yellow_committed
                                                     or 0 < now <= self.visibility_exit_until_ns)):
                    continue
                self.cleared.add(key)
            # MORAI: deduplicate the physical stopline of an
            # already verified right-turn crossing.
            if (
                mapped
                and track_traversal
                and self.morai_unprotected_right
                and self.camera_first_unreviewed
                and path_verified
                and self.traversal
                and self.traversal.get('unprotected_right')
                and self.traversal.get('movement') == 'right'
                and progress < self.traversal['exit_arc_m']
            ):
                crossed_line = self.traversal['stopline']
                crossed_arc = self.traversal['stop_arc_m']

                for candidate in ordered:
                    if not candidate.get('blocker'):
                        continue

                    candidate_line = (
                        candidate.get('physical_stopline_id')
                        or candidate.get('approach_line_id')
                        or candidate.get('stop_line_id')
                    )

                    candidate_arc = candidate.get(
                        'marking_arc_m', candidate['stop_arc_m']
                    )

                    terminal = getattr(
                        self, 'terminal_lines', {}
                    ).get(candidate['controlled_link_id'])

                    if (
                        terminal
                        and candidate['controlled_link_id']
                            == route['link_ids'][-1]
                    ):
                        continue

                    if (
                        candidate_line == crossed_line
                        and finite(candidate_arc)
                        and abs(candidate_arc - crossed_arc) <= .05
                    ):
                        self.cleared.add(entry_key(candidate))
                        context['right_duplicate_stopline_cleared'] = True

            a=next((a for a in ordered if entry_key(a) not in self.cleared),None)
            if track_traversal and (not path_verified or current_link not in route['link_ids']):
                if self.small_signal_approach_key is not None:
                    self.small_signal_approach_key = None
                    self.stop_latched = True
                    self.entry_authorized = False
                    context['small_signal_interrupted'] = True
                return fault('PATH_UNVERIFIED')
            # An earlier green must not remove the braking limit for a nearby
            # unresolved boundary, even before the earlier line is crossed.
            if (
                mapped
                and ordered
                and ordered[-1].get('blocker')
                and entry_key(ordered[-1]) not in self.cleared
                and a is not ordered[-1]
            ):
                boundary = ordered[-1]
                # The upstream search horizon is not the physical braking target.
                target_arc = boundary.get('marking_arc_m', boundary['stop_arc_m'])
                remaining = (target_arc - progress - boundary['front_offset_m']
                             - boundary['buffer_m'])
                context['unreviewed_link'] = boundary['controlled_link_id']
                context['boundary_distance_m'] = remaining
                boundary_reaction = reaction + .5 if boundary.get('approach_line_id') else reaction
                context['boundary_cap_kmh'] = stop_speed_cap(remaining, decel, boundary_reaction)
            active_entry = a
            if a is None:
                if 'deferred_unreviewed_link' in context:
                    return result('UNREVIEWED_LINK_EMPTY_VIEW', phase='MONITORING')
                context['route_association_verified'] = mapped
                return result('ROUTE_STOPLINES_PASSED' if unverified_camera else 'VERIFIED_SIGNALS_CLEARED',phase='CLEARED')
            if mapped and a.get('blocker'):
                frame = self.payload or {}
                if isinstance(frame, dict):
                    context.update(unbound_detections=len(frame.get('detections') or []),
                                   unbound_signal_state=frame.get('state'), map_evidence='unresolved')
                key = entry_key(a)
                stop_arc = a['stop_arc_m']

                if a.get('physical_stopline_id'):
                    context['stop_line_id'] = a['physical_stopline_id']

                # Route-based signal diagnostics.
                # Do not change existing stop or release authority.
                route_lines = getattr(self, 'route_stopline_index', [])

                next_line = next((
                    row for row in route_lines
                    if row['stop_arc_m'] >= progress
                ), None)

                if next_line is not None:
                    context.update(
                        route_next_stopline_id=next_line['stop_line_id'],
                        route_next_stopline_arc_m=next_line['stop_arc_m'],
                        route_next_stopline_distance_m=(
                            next_line['stop_arc_m'] - progress
                        ),
                        route_next_signal_ids=[
                            h['id']
                            for h in next_line['signal_candidates']
                        ],
                    )

                    heads = getattr(
                        self.road_limits,
                        'vehicle_signal_heads',
                        [],
                    )

                    matches = []

                    if self.fresh_visible_view(now):
                        for detection in frame.get('detections', []):
                            kind, head_id = match_route_head(
                                next_line,
                                heads,
                                getattr(self, 'camera_pose', None),
                                detection,
                            )

                            matches.append(dict(
                                kind=kind,
                                signal_id=head_id,
                                state=detection.get('class_name'),
                            ))

                    context['route_signal_matches'] = matches

                if self.camera_first_unreviewed and a.get('approach_line_id'):
                    stop_arc = a['marking_arc_m']
                    context.update(stop_line_id=a['approach_line_id'], search_arc_m=a['stop_arc_m'],
                                   map_evidence='unresolved_marking')
                    if (next_line and next_line['stop_line_id'] == a['approach_line_id']
                            and abs(next_line['stop_arc_m'] - stop_arc) <= .05):
                        # Retain the route's candidate group even with no YOLO boxes.
                        # Several heads on one connector do not prove permission.
                        context['map_signal_candidates'] = [
                            h for h in next_line['signal_candidates']
                            if h.get('link_id') in (a['controlled_link_id'], a['outgoing_link_id'])
                        ]
                front = stop_arc - progress - a['front_offset_m']
                distance = front - a['buffer_m']
                required = speed*reaction + speed*speed/(2*decel)
                context.update(geometric_movement=a.get('geometric_movement'),
                               geometric_turn_deg=a.get('geometric_turn_deg'),
                               outgoing_link=a.get('outgoing_link_id'),
                               unreviewed_link=a['controlled_link_id'], stop_arc_m=stop_arc,
                               distance_to_stopline_m=stop_arc-progress,
                               front_distance_to_stopline_m=front, distance_to_stop_m=distance,
                               required_stop_distance_m=required, stop_feasible=distance >= required)
                if self.camera_first_unreviewed and self.boundary_key != key:
                    self.boundary_hold = False
                    self.boundary_key = key
                terminal = getattr(self, 'terminal_lines', {}).get(a['controlled_link_id'])
                if (terminal and a['controlled_link_id'] == route['link_ids'][-1]
                        and a['blocker'] == 'UNREVIEWED_SIGNAL_LINK'):
                    # The goal is on a real marking, not a request to cross it.
                    # Keep the bumper and buffer upstream. Never grant passage.
                    context.update(stop_line_id=terminal, terminal_stop=True)
                    if distance <= .5 or distance < required:
                        self.boundary_hold = True
                    cap = 0. if self.boundary_hold else stop_speed_cap(distance, .75*decel, reaction+.75)
                    return result('TERMINAL_STOP_LINE', self.boundary_hold, cap,
                                  'WAITING_SIGNAL' if self.boundary_hold else 'APPROACH_STOP')
                # MORAI-only right turn at a mapped physical stopline.
                if (
                    a.get('physical_stopline_id')
                    and self.right_turn_entry_ready(a, path_verified, progress)
                    and self.fresh_visible_view(now)
                ):
                    self.boundary_hold = False
                    self.entry_authorized = True
                    self.reset_green()
                    context.update(
                        stop_line_id=a['physical_stopline_id'],
                        movement='right',
                        outgoing_end_arc_m=a['outgoing_end_arc_m'],
                        right_turn_policy='MORAI_UNPROTECTED_RIGHT',
                        entry_cap_kmh=20.0,
                    )
                    return result(
                        'MORAI_UNPROTECTED_RIGHT',
                        phase='MORAI_RIGHT_ENTRY',
                    )

                # A route may arrive before the first camera frame. Hold until
                # it arrives without latching an outage on a distant marking.
                if (a.get('approach_line_id') and self.received is None
                        and not self.boundary_hold and speed <= .08 and distance > max(.5, required)):
                    context['boundary_hold_reason'] = 'CAMERA_VIEW_UNAVAILABLE'
                    return result(a['blocker'], True, 0., 'WAITING_SIGNAL')

                if a.get('approach_line_id') and (
                        not self.fresh_visible_view(now) or (speed <= .08 and
                        (not self.morai_unprotected_right or distance <= .5) and
                        context.get('unbound_signal_state') in ('RED', 'LEFT_RED', 'YELLOW'))):
                    if not self.boundary_hold:
                        self.boundary_hold_reason = (
                            'CAMERA_VIEW_UNAVAILABLE'
                            if not self.fresh_visible_view(now)
                            else 'STATIONARY_UNBOUND_SIGNAL'
                        )
                    self.boundary_hold = True
                # Allow extra tracking lag on approaches with no release authority.
                # Once braking requires a full stop, falling speed cannot re-arm it.
                if distance <= .5 or distance < required:
                    if not self.boundary_hold:
                        self.boundary_hold_reason = (
                            'STOP_TARGET_REACHED'
                            if distance <= .5
                            else 'INSUFFICIENT_BRAKING_DISTANCE'
                        )
                    self.boundary_hold = True
                # During a turn the speed estimate and pedal response lag the
                # falling target. Brake earlier without changing the hold test.
                if self.traversal and self.traversal.get('movement') == 'left':
                    cap = stop_speed_cap(distance, .75*decel, reaction + 1.)
                else:
                    cap = stop_speed_cap(distance, decel, reaction + .5)
                if context.get('map_evidence') == 'unresolved_marking':
                    cap = min(cap, 10.)
                # MORAI: resume low-speed approach after an early stop.
                if (
                    self.morai_unprotected_right
                    and self.camera_first_unreviewed
                    and path_verified
                    and a.get('approach_line_id')
                    and next_line is not None
                    and next_line['stop_line_id'] == a['approach_line_id']
                    and abs(next_line['stop_arc_m'] - stop_arc) <= .05
                    and self.fresh_visible_view(now)
                    and self.boundary_hold
                    and getattr(self, 'boundary_hold_reason', None)
                        == 'INSUFFICIENT_BRAKING_DISTANCE'
                    and speed <= .08
                    and distance > max(.5, required + .5)
                ):
                    self.boundary_hold = False
                    self.boundary_hold_reason = None
                    self.entry_authorized = False

                if (
                    self.morai_unprotected_right
                    and self.camera_first_unreviewed
                    and a.get('approach_line_id')
                    and distance <= 8.0
                ):
                    cap = min(cap, 3.0)

                # Recover approach only, never authorize a crossing.
                previous = self.traversal or {}
                matches = context.get('route_signal_matches', [])
                recovery = (
                    self.boundary_hold
                    and getattr(self, 'boundary_hold_reason', None)
                        == 'INSUFFICIENT_BRAKING_DISTANCE'
                    and mapped
                    and self.morai_unprotected_right
                    and self.camera_first_unreviewed
                    and path_verified
                    and previous.get('confirmed_green') is True
                    and previous.get('movement') == 'straight'
                    and current_link == previous.get('outgoing_link')
                    and a['controlled_link_id'] == previous.get('following_link')
                    and a.get('geometric_movement') == 'right'
                    and a.get('movement', 'right') == 'right'
                    and a.get('physical_stopline_id')
                    and a.get('physical_signal_id')
                    and context.get('route_next_stopline_id')
                        == a['physical_stopline_id']
                    and context.get('route_next_signal_ids')
                        == [a['physical_signal_id']]
                    and len(matches) == 1
                    and matches[0].get('kind') == 'LOCAL_HEAD'
                    and matches[0].get('signal_id')
                        == a['physical_signal_id']
                    and self.fresh_visible_view(now)
                    and finite(previous.get('exit_arc_m'))
                    and progress < previous['exit_arc_m']
                    and previous['exit_arc_m'] + 2.
                        < stop_arc - a['front_offset_m'] - a['buffer_m']
                    and speed <= .08
                    and distance >= max(5., required + 2.)
                    and not a.get('approach_line_id')
                )

                if recovery:
                    self.approach_recovery_key = key
                    self.boundary_hold = False
                    self.boundary_hold_reason = None
                    self.entry_authorized = False
                    context['approach_recovery'] = (
                        'MORAI_VERIFIED_CONNECTOR_EXIT'
                    )
                    cap = min(cap, 5.0)

                if self.approach_recovery_key == key:
                    if (
                        not path_verified
                        or not self.fresh_visible_view(now)
                        or len(matches) != 1
                        or matches[0].get('kind') != 'LOCAL_HEAD'
                        or matches[0].get('signal_id')
                            != a.get('physical_signal_id')
                    ):
                        self.boundary_hold = True
                        self.boundary_hold_reason = 'RECOVERY_EVIDENCE_LOST'
                        self.approach_recovery_key = None
                    elif (
                        previous
                        and current_link == previous.get('outgoing_link')
                        and progress < previous['exit_arc_m']
                    ):
                        cap = min(cap, 5.0)
                        context['approach_recovery_active'] = True
                    else:
                        self.approach_recovery_key = None

                if self.boundary_hold:
                    cap = 0.
                    context['boundary_hold_reason'] = getattr(
                        self, 'boundary_hold_reason', 'UNKNOWN'
                    )
                if self.boundary_hold and context.get('unbound_detections'):
                    self.detected_hold_key = key
                return result(a['blocker'], self.boundary_hold, cap,
                              'WAITING_SIGNAL' if self.boundary_hold else 'APPROACH_STOP')
            context.update(route_link_index=a.get('route_link_index'), crossing_threshold_m=a['front_offset_m'])
            if self.active_signal!=entry_key(a):
                self.small_signal_recovery_key = None
                self.small_signal_recovery_since = None
                self.small_signal_recovery_stamp = None
                self.small_signal_recovery_count = 0
                self.small_signal_stop_reason = None
                self.active_signal=entry_key(a);self.reset_green()
                self.terminal_brake_cap = None
                self.view_start = self.view_stamp = self.stripe_stamp = None
                self.unsignalled_stop = False
                self.unsignalled_blocked = False
                self.veto_stop = False
                self.candidate_selector=TrafficLightCandidateSelector();self._selected_track_id=None
                self.red_since=None;self.red_count=0;self.red_last=None;self.stable_red=False
                self.sample_source=None;self.sample_color=None;self.last_source=0;self.stop_latched=False
                self.approached=False;self.entry_authorized=False;self.yellow_committed=False
                self.visibility_exit_until_ns = self.green_near_image_edge_ns = 0
                self.green_edge_box = None
                self.right_full_stop = False
            stop = a['stop_arc_m'] if mapped else resolve(route['points'], a['stop_line_xy'], a['stop_arc_m'])['arc_m']
            front_distance=stop-progress-a['front_offset_m'];distance=front_distance-a['buffer_m']
            required=speed*reaction+speed*speed/(2*decel)
            context.update(signal_id=a['signal_id'],route_association_verified=not fallback and a.get('inferred') != 'shared_head',
                movement=a['movement'],camera_binding_verified=not unverified_camera,
                outgoing_end_arc_m=a.get('outgoing_end_arc_m'),
                geometric_movement=a.get('geometric_movement'),
                geometric_turn_deg=a.get('geometric_turn_deg'),
                distance_to_stopline_m=stop-progress,front_distance_to_stopline_m=front_distance,
                distance_to_stop_m=distance,required_stop_distance_m=required,stop_feasible=required<=max(0.,distance),stop_arc_m=stop,
                assumed_deceleration_mps2=decel,assumed_reaction_sec=reaction)
            expected_x=.5
            if unverified_camera and finite(ego_yaw):
                delta=a['route_heading_rad']-ego_yaw
                delta=math.atan2(math.sin(delta),math.cos(delta))
                # Forward-image hint assumes nominal 90-degree horizontal FOV;
                # this is not a calibrated map-signal projection.
                expected_x=.5-.5*math.tan(max(-math.pi/4,min(math.pi/4,delta)))
            state,source,evidence_reason=self.signal(a,now,
                near_stop=distance<=max(3*a['buffer_m'],required),expected_x=expected_x)
            context.update(state=state,evidence_reason=evidence_reason,**self.selection_diagnostics)
            selected_id=self.selection_diagnostics.get('selected_track_id')
            if selected_id is not None:
                if self._selected_track_id is not None and selected_id!=self._selected_track_id:
                    # Different signal heads cannot pool three-frame evidence.
                    self.red_since=None;self.red_count=0;self.reset_green()
                    self.sample_source=None;self.sample_color=None
                    self.entry_authorized=False
                self._selected_track_id=selected_id
            context.update(stop_line_id=a.get('stop_line_id',a['signal_id']),
                association_id=a.get('association_id',a['signal_id']),
                map_signal_candidates=a.get('map_signal_candidates',[]),
                route_heading_rad=a.get('route_heading_rad'),
                front_offset_measured=not unverified_camera,stop_margin_m=a['buffer_m'])
            # Never wait for the camera horizon to enter the braking envelope.
            horizon = max(a['approach_m'], 140.) if mapped else a['approach_m']
            if distance > horizon:
                self.reset_green();self.red_since=None;self.red_count=0;self.red_last=None
                self.stable_red=False;self.stop_latched=False
                return result('BEFORE_VERIFIED_APPROACH',phase='CRUISE_BEFORE_APPROACH')
            if abs(heading_diff)>a['max_heading_error_deg']:return fault('CAMERA_POSE_OUTSIDE_CALIBRATION')

            # MORAI-only right-turn entry, independent of vehicle lamp color.
            if (
                self.right_turn_entry_ready(a, path_verified, progress)
                and self.fresh_visible_view(now)
            ):
                self.entry_authorized = True
                self.stop_latched = False
                self.reset_green()
                context.update(
                    right_turn_policy='MORAI_UNPROTECTED_RIGHT',
                    entry_cap_kmh=20.0,
                )
                return result(
                    'MORAI_UNPROTECTED_RIGHT',
                    phase='MORAI_RIGHT_ENTRY',
                )
            if a.get('inferred'):
                context.update(map_evidence=a['inferred'], outgoing_link=a['outgoing_link_id'])
                if a['inferred'] == 'route_heads':
                    context['camera_binding_verified'] = bool(
                        context.get('signal_id') and context['lamp_permissions']['valid'])
                if a['inferred'] == 'shared_head':
                    verified = bool(source and context.get('lamp_permissions', {}).get('valid'))
                    context.update(signal_id=a['map_signal_candidates'][0]['id'],
                                   route_association_verified=verified, camera_binding_verified=verified)
                if a['inferred'] == 'no_mapped_head':
                    if source is None or not path_verified or context.get('crosswalk_detected'):
                        self.view_start = self.stripe_stamp = None
                    clear = (source is not None and path_verified and current_link == a['controlled_link_id']
                             and not context.get('crosswalk_detected')
                             and self.clear_view(now, a, state, self.payload, progress))
                    context.update(view_confirmed=bool(clear),
                                   intersection_view=(self.payload or {}).get('intersection_view'))
                    # A lamp-only interruption may recover at rest after a new
                    # full clear_view interval. Actual boxes or data loss stay latched.
                    if self.veto_stop:
                        if (not path_verified or source is None or context.get('crosswalk_detected')
                                or not self.fresh_visible_view(now) or self.payload.get('detections')
                                or self.payload.get('state') != 'UNKNOWN'):
                            self.veto_stop = False
                        elif clear and speed <= .08:
                            self.veto_stop = self.unsignalled_blocked = False
                    if not clear:
                        # A live conflict after departure must not create repeated
                        # stop/creep cycles on subsequent blank detector frames.
                        if self.unsignalled_stop and speed > .08:
                            self.unsignalled_blocked = True
                            self.veto_stop = bool(self.camera_first_unreviewed and source is not None
                                and path_verified and not context.get('crosswalk_detected')
                                and self.fresh_visible_view(now) and self.payload.get('detections') == []
                                and self.payload.get('state') == 'UNKNOWN'
                                and self.payload['intersection_view']['lamp_veto'])
                        self.unsignalled_stop = False
                    if self.unsignalled_blocked:
                        self.entry_authorized = False
                        return result('ENTRY_EVIDENCE_LOST', True, 0., 'WAITING_SIGNAL')
                    # Only a mapped head-free connector with sustained clear
                    # view and a visible stripe can enter at walking speed.
                    if self.stop_only and clear and self.camera_first_unreviewed and front_distance > 0.:
                        self.unsignalled_stop = True
                        self.last_source = source
                        self.entry_authorized = True
                        return result('MAP_AND_VIEW_UNSIGNALLED', phase='UNSIGNALLED_ENTRY')
                    rolling = self.camera_first_unreviewed and speed <= 5./3.6
                    if clear and 0 < front_distance <= a['buffer_m'] + 1. and (speed <= .08 or rolling):
                        self.unsignalled_stop = True
                    if clear and self.unsignalled_stop:
                        self.last_source = source
                        self.entry_authorized = True
                        if self.camera_first_unreviewed:
                            context['entry_cap_kmh'] = 5.
                        return result('MAP_AND_VIEW_UNSIGNALLED', phase='UNSIGNALLED_ENTRY')
                    self.entry_authorized = False
                    cap = stop_speed_cap(distance, decel, reaction + .7) if distance > .25 else 0.
                    return result('UNSIGNALLED_STOP_REQUIRED' if clear else 'INTERSECTION_VIEW_UNCONFIRMED',
                                  cap == 0., cap, 'WAITING_SIGNAL' if not cap else 'APPROACH_STOP')
            if reviewed:
                return self.reviewed_decision(a,state,source,now,speed,required,decel,reaction,context,result,current_link)
            # Count distinct camera frames, never repeated Planning ticks. A long
            # gap breaks confirmation even if both surviving samples are RED.
            if source is not None and source!=self.sample_source:
                gap=None if self.sample_source is None else (source-self.sample_source)/1e9
                if state=='RED':
                    if self.sample_color!='RED' or gap is None or not 0<gap<=.5:
                        self.red_since=source;self.red_count=0
                    self.red_count+=1;self.red_last=source;self.reset_green()
                    if self.red_count>=3 and source-self.red_since>=300_000_000:self.stable_red=True
                elif state=='GREEN':
                    self.red_since=None;self.red_count=0
                    if self.sample_color!='GREEN' or gap is None or not 0<gap<=.5:
                        self.reset_green();self.green_since=source
                    self.green_count+=1
                    if self.green_count>=3 and source-self.green_since>=300_000_000:
                        self.stable_red=False;self.stop_latched=False
                else:
                    self.red_since=None;self.red_count=0;self.reset_green()
                self.sample_source=source;self.sample_color=state
            elif source is None:
                self.red_since=None;self.red_count=0;self.reset_green()
            if source is not None:self.last_source=source
            # Brief missing/yellow/green evidence preserves a confirmed RED,
            # but stale RED cannot remain latched indefinitely.
            if self.red_last is None or not 0<=now-self.red_last<=800_000_000:
                self.stable_red=False;self.stop_latched=False
            context.update(red_frames=self.red_count,red_confirmed=self.stable_red)
            correction=self.map_stop_distance(
                now=now, reference_distance=stop-progress,
                front_offset=a['front_offset_m'], buffer=a['buffer_m'])
            context.update(correction)
            if not self.stable_red:
                reason=('GREEN_RELEASE' if fallback else 'VERIFIED_GREEN') if state=='GREEN' and self.green_count>=3 else 'RED_CONFIRMING' if state=='RED' else 'NO_CONFIRMED_RED'
                if fallback and state=='UNKNOWN':reason=evidence_reason
                return result(reason,phase='GO_ON_GREEN' if reason in ('VERIFIED_GREEN','GREEN_RELEASE') else 'OBSERVING')
            final_distance=context['final_stop_distance']
            cap=0. if self.stop_latched or final_distance<=.15 else stop_speed_cap(final_distance,decel,reaction)
            if cap<=.05:self.stop_latched=True
            return result(('RED_ACTIVE_STOPLINE' if fallback else 'STOP_ENVELOPE_RED') if state=='RED' else 'RED_HOLD_BRIEF_DROPOUT',
                self.stop_latched,cap,'WAITING_SIGNAL' if self.stop_latched else 'APPROACH_STOP')
        except (AttributeError,IndexError,KeyError,TypeError,ValueError,OverflowError,StopIteration) as exc:
            reason=str(exc) if isinstance(exc,ValueError) else 'INVALID_ASSOCIATION_OR_EVIDENCE'
            return fault(reason)

    def remote_head(self, entry, payload):
        # Never transfer the distant lamp's permission to this intersection.
        if not self.camera_first_unreviewed:
            return self.remote_green(entry, payload)
        rows = payload.get('detections')
        if not isinstance(rows, list) or len(rows) != 1:
            return None
        row = rows[0]
        if not isinstance(row, dict) or not isinstance(row.get('class_name'), str):
            return None
        label = row['class_name'].upper()
        if label not in ('RED', 'YELLOW', 'GREEN', 'LEFT_RED', 'LEFT_GREEN') or label != payload.get('state'):
            return None
        evidence = row.get('lamp_evidence') or {}
        if (not isinstance(evidence, dict) or evidence.get('reason') != 'INSUFFICIENT_RESOLUTION_OR_ASPECT'
                or evidence.get('lamps') != {} or not finite(row.get('confidence'))
                or row['confidence'] < entry.get('min_confidence', .5)):
            return None
        if entry.get('inferred') != 'no_mapped_head':
            return None

        heads = getattr(
            getattr(self, 'road_limits', None),
            'vehicle_signal_heads', ()
        )

        if heads:
            stopline = dict(
                stop_line_id=entry['stop_line_id'],
                signal_candidates=entry.get('map_signal_candidates', [])
            )

            kind, match = match_route_head(
                stopline,
                heads,
                getattr(self, 'camera_pose', None),
                row
            )

            if kind != 'OTHER_HEAD':
                return None
        else:
            match = distant_head(
                entry, getattr(self, 'camera_pose', None), row
            )
            heads = entry.get('distant_heads', ())

        for head in heads:
            if (match and head['id'] == match and head.get('owner_line')
                    and head['owner_line'] != entry['stop_line_id']
                    and head['link_id'] not in (entry['controlled_link_id'], entry['outgoing_link_id'])):
                return match
        return None

    def remote_green(self, entry, payload):
        detections = payload.get('detections')
        if (not isinstance(detections, list) or len(detections) != 1
                or payload.get('state') != 'GREEN'):
            return None
        d = detections[0]
        if not isinstance(d, dict) or d.get('class_name') != 'green':
            return None
        # Never discard a red/yellow/arrow or contradictory lamp observation.
        evidence = d.get('lamp_evidence') or {}
        if (not isinstance(evidence, dict)
                or evidence.get('reason') != 'INSUFFICIENT_RESOLUTION_OR_ASPECT'
                or evidence.get('lamps') != {}):
            return None
        return distant_head(entry, getattr(self, 'camera_pose', None), d)

    def remote_lamp_components_match(self, entry, payload):
        """Diagnostic association only; does not authorize entry."""
        if entry.get('inferred') != 'no_mapped_head':
            return False

        if not self.remote_head(entry, payload):
            return False

        view = payload.get('intersection_view') or {}
        components = view.get('lamp_components')

        if not isinstance(components, list) or not components:
            return False

        rows = payload.get('detections', [])
        if len(rows) != 1:
            return False

        box = rows[0].get('box_xyxy', ())
        if len(box) != 4 or not all(finite(v) for v in box):
            return False

        l, t, r, b = box

        if not (0 <= l < r <= 640 and 0 <= t < b <= 480):
            return False

        for component in components:
            if not isinstance(component, (list, tuple)):
                return False
            if len(component) != 4:
                return False
            if not all(finite(v) for v in component):
                return False

            x1, y1, x2, y2 = component

            if not (0 <= x1 < x2 <= 640
                    and 0 <= y1 < y2 <= 480):
                return False

            if not (l <= x1 < x2 <= r
                    and t <= y1 < y2 <= b):
                return False

        return True

    def map_stop_distance(self, now, reference_distance,
                          front_offset, buffer):
        """Use only the mapped stopline for the stopping target."""
        base = reference_distance - front_offset - buffer

        d = self.crosswalk.diagnostics(now)

        d.update(
            mgeo_stopline_distance=reference_distance,
            mgeo_stop_distance=base,
            final_stop_distance=base,
            stop_distance_source='MGEO_FALLBACK',
            crosswalk_correction_reason='MAP_STOPLINE_ONLY'
        )

        return d

    def clear_view(self, now, entry, state, payload, progress):
        # Only for a topologically verified, head-free connector. A blank
        # detection list cannot substitute for a visible road and marking.
        p = payload or {}
        view = p.get('intersection_view') or {}
        stamp = p.get('source_stamp_ns')
        if (not isinstance(view, dict) or view.get('visible') is not True
                or view.get('lamp_veto') is not False or state != 'UNKNOWN'
                or not ((p.get('detections') == [] and p.get('state') == 'UNKNOWN')
                        or self.remote_head(entry, p))
                or not isinstance(stamp, int) or not 0 <= now-stamp <= 500_000_000
                or not finite(self.received) or not 0 <= now-self.received <= 500_000_000
                or p.get('frame_id') != entry['camera_frame_id'] or p.get('image_size') != entry['image_size']
                or self.view_stamp is not None and stamp < self.view_stamp):
            self.view_start = self.stripe_stamp = None
            return False
        if self.view_stamp is None or stamp-self.view_stamp > 350_000_000:
            self.view_start = self.stripe_stamp = None
        self.view_stamp = stamp
        if view.get('stripe') is True and 0 < entry['stop_arc_m']-progress <= 22.:
            self.stripe_stamp = stamp
        if self.view_start is None:
            self.view_start = stamp
        return (stamp-self.view_start >= 600_000_000 and self.stripe_stamp is not None
                and 0 <= stamp-self.stripe_stamp < 3_000_000_000)

    def reviewed_decision(self,a,state,source,now,speed,required,decel,reaction,context,result,current_link):
        self.approached = True
        movement = a['movement']
        allowed = (movement, state) in (
            ('straight', 'GREEN'),
            ('straight', 'LEFT_GREEN'),
            ('left', 'LEFT_GREEN'),
            ('left', 'LEFT_RED'),
        )
        if getattr(self, 'require_lamp_fusion', False):
            permissions = context['lamp_permissions']
            direction = {'straight': 'straight_allowed', 'left': 'left_turn_allowed'}.get(movement)
            allowed = permissions['valid'] and permissions.get(direction, False)
        if a.get('signal_release_pending') and movement == 'left':
            allowed = False
        # Bridge a brief loss only inside the braking distance. Keep both
        # timestamps of the last real green, so empty frames cannot renew it.
        proof = self.entry_evidence
        front = context['front_distance_to_stopline_m']
        was_authorized = self.entry_authorized
        if was_authorized and (
                proof and proof[0] == entry_key(a) and proof[4]
                and current_link == a['controlled_link_id']
                and proof[5] is not None and proof[5] == self._selected_track_id
                and movement in ('straight', 'left') and not a.get('signal_release_pending')
                and context.get('route_association_verified') and state == 'UNKNOWN'
                and context.get('evidence_reason') == 'NO_ELIGIBLE_EGO_ROI_DETECTION'
                and self.fresh_empty_view(now) and source is not None
                and proof[3] < source <= now and 0 <= now-proof[3] <= 400_000_000
                and 0 <= now-proof[2] <= 300_000_000 and speed > 1.
                and 0 < front <= 1. and front < required and front/speed <= .4):
            self.last_source = source
            return result('OVERHEAD_GREEN_ENTRY', phase=movement.upper() + '_ENTRY_COMMITTED')
        if source is not None:
            self.last_source = source
        if not allowed or source is None:
            self.reset_green()
            self.entry_authorized = False
        elif source != self.sample_source:
            if self.green_since is None or self.sample_source is None or source-self.sample_source > 500_000_000:
                self.reset_green()
                self.green_since = source
            self.green_count += 1
            self.entry_authorized = self.green_count >= 3 and source-self.green_since >= 300_000_000
        self.sample_source = source

        if (self.morai_right_trial and a['stop_line_id']=='B219BS010026'
                and movement=='right' and not a.get('map_signal_candidates')):
            if speed <= .08 and 0 < context['front_distance_to_stopline_m'] <= a['buffer_m']+.35:
                self.right_full_stop = True
            if (self.right_full_stop and source is not None and state=='UNKNOWN'
                    and context.get('detection_count') == 0 and not context['crosswalk_detected']):
                self.entry_authorized = True
                self.stop_latched = False
                return result('MORAI_RIGHT_EMPTY_SCENE_RELEASE',phase='RIGHT_TRIAL_CLEAR')

        # At a surveyed overhead signal, allow only an already moving vehicle
        # to finish entering when the authorized head exits the image at its
        # top edge. Other missing evidence and conflicting detections stop.
        visibility_limit = a.get('signal_visible_until_m')
        if movement in ('left','straight') and finite(visibility_limit) and 0 < visibility_limit <= 2.5:
            candidate = context.get('selected_candidate')
            if self.entry_authorized and candidate:
                near_edge = candidate['center'][1] <= .05*a['image_size'][1]
                self.green_near_image_edge_ns = source if near_edge else 0
                self.green_edge_box = candidate['box_xyxy'] if near_edge else None
            distance_to_line = context['front_distance_to_stopline_m']
            head_lost = (state == 'UNKNOWN'
                           and context['evidence_reason'] == 'NO_ELIGIBLE_EGO_ROI_DETECTION'
                           and context.get('detection_count') == 0)
            head_clipped = (movement == 'left' and state == 'GREEN' and candidate and context.get('candidate_count') == 1
                            and not context.get('target_switched')
                            and candidate['box_xyxy'][1] <= 1.
                            and candidate['center'][1] <= .025*a['image_size'][1])
            if movement == 'straight' and self.green_edge_box is not None and not allowed:
                previous = self.green_edge_box
                boxes = [row.get('box_xyxy') for row in context.get('candidates',[])]
                # A small, top-clipped remnant of the same head cannot
                # establish a new color. A full or different head cancels.
                head_clipped = bool(boxes) and all(
                    box and box[1] <= 1.5 and box[3]-box[1] <= .8*(previous[3]-previous[1])
                    and iou(previous,box) >= .35 for box in boxes)
            head_exited = source is not None and (head_lost or head_clipped)
            if not head_exited:
                self.visibility_exit_until_ns = 0
            elif (was_authorized and 0 < source-self.green_near_image_edge_ns <= 350_000_000
                  and 0 < distance_to_line <= visibility_limit and required > distance_to_line
                  and speed > 1. and distance_to_line/speed <= .9):
                self.visibility_exit_until_ns = now + 900_000_000
            if head_exited and now <= self.visibility_exit_until_ns and speed > 1.:
                if movement == 'left':
                    return result('LEFT_SIGNAL_OUT_OF_VIEW_AT_ENTRY',phase='LEFT_ENTRY_COMMITTED')
                return result('STRAIGHT_SIGNAL_OUT_OF_VIEW_AT_ENTRY',phase='STRAIGHT_ENTRY_COMMITTED')
            self.visibility_exit_until_ns = 0

        # The normal stop buffer is a target. Commit only if the surveyed line
        # itself is inside the stopping distance after a confirmed green.
        if state == 'YELLOW' and was_authorized and 0 <= context['front_distance_to_stopline_m'] < required:
            self.yellow_committed = True
        if self.yellow_committed:
            return result('YELLOW_CLEAR_INTERSECTION',phase='YELLOW_COMMITTED')
        if self.entry_authorized:
            self.small_signal_approach_key = None
            self.small_signal_stop_reason = None
            self.small_signal_recovery_key = None
            self.small_signal_recovery_since = None
            self.small_signal_recovery_stamp = None
            self.small_signal_recovery_count = 0
            self.stop_latched = False
            self.terminal_brake_cap = None
            return result('GREEN_RELEASE',phase='GO_ON_GREEN')

        red = state in ('RED','LEFT_RED')

        permissions = context.get('lamp_permissions') or {}
        evidence = permissions.get('opencv') or {}
        candidate = context.get('selected_candidate') or {}

        small_signal_candidate = (
            self.camera_first_unreviewed
            and context.get('association_mode') == MAP_MODE
            and a.get('inferred') == 'shared_head'
            and movement in ('straight', 'left')
            and self.current_link == a['controlled_link_id']
            and follows_connector(a, getattr(self, 'local_points', None))
            and source is not None
            and self.fresh_visible_view(now)
            and state == 'UNKNOWN'
            and context.get('evidence_reason') == 'OPENCV_EVIDENCE_UNAVAILABLE'
            and evidence.get('reason') == 'INSUFFICIENT_RESOLUTION_OR_ASPECT'
            and evidence.get('valid') is False
            and permissions.get('valid') is False
            and context.get('detection_count') == 1
            and context.get('candidate_count') == 1
            and len(a.get('map_signal_candidates', [])) == 1
            and bool(candidate)
            and not context.get('ambiguous')
            and not a.get('signal_release_pending')
            and not was_authorized
            and not self.stop_latched
            and context.get('stop_feasible') is True
            and context['distance_to_stop_m'] > .25
        )

        small_signal_approach = (
            small_signal_candidate
            and not context.get('target_switched')
        )

        small_signal_initial_wait = (
            small_signal_candidate
            and context.get('target_switched') is True
            and context.get('selected_track_id') == 1
            and speed <= .08
        )

        approach_key = (
            entry_key(a),
            context.get('selected_track_id'),
        )

        previous_approach = self.small_signal_approach_key

        verified_signal_transition = (
            previous_approach is not None
            and previous_approach == approach_key
            and state in ('RED', 'LEFT_RED', 'YELLOW', 'GREEN', 'LEFT_GREEN')
            and source is not None
            and self.fresh_visible_view(now)
            and context.get('route_association_verified') is True
            and context.get('camera_binding_verified') is True
            and permissions.get('valid') is True
            and evidence.get('valid') is True
            and context.get('candidate_count') == 1
            and not context.get('ambiguous')
            and not context.get('target_switched')
            and context.get('stop_feasible') is True
            and context['distance_to_stop_m'] > .25
            and self.current_link == a['controlled_link_id']
            and follows_connector(a, getattr(self, 'local_points', None))
            and not self.stop_latched
        )

        if verified_signal_transition:
            self.small_signal_approach_key = None
            previous_approach = None
            context['small_signal_verified_transition'] = True

        if previous_approach is not None:
            if previous_approach[0] != entry_key(a):
                self.small_signal_approach_key = None
            elif (
                not small_signal_approach
                or previous_approach != approach_key
            ):
                self.small_signal_approach_key = None
                self.stop_latched = True
                self.entry_authorized = False
                context['small_signal_approach'] = False
                context['small_signal_interrupted'] = True

                braking_only = (
                    context.get('stop_feasible') is False
                    and previous_approach == approach_key
                    and source is not None
                    and self.fresh_visible_view(now)
                    and state == 'UNKNOWN'
                    and context.get('evidence_reason') == 'OPENCV_EVIDENCE_UNAVAILABLE'
                    and evidence.get('reason') == 'INSUFFICIENT_RESOLUTION_OR_ASPECT'
                    and context.get('detection_count') == 1
                    and context.get('candidate_count') == 1
                    and bool(candidate)
                    and not context.get('ambiguous')
                    and not context.get('target_switched')
                    and self.current_link == a['controlled_link_id']
                    and follows_connector(a, getattr(self, 'local_points', None))
                    and context['distance_to_stop_m'] > .25
                )

                self.small_signal_stop_reason = (
                    'INSUFFICIENT_BRAKING_DISTANCE'
                    if braking_only
                    else 'APPROACH_EVIDENCE_INTERRUPTED'
                )
                self.small_signal_recovery_key = (
                    previous_approach if braking_only else None
                )
                self.small_signal_recovery_since = None
                self.small_signal_recovery_stamp = None
                self.small_signal_recovery_count = 0

                context['small_signal_stop_reason'] = (
                    self.small_signal_stop_reason
                )

                return result(
                    'SMALL_SIGNAL_APPROACH_INTERRUPTED',
                    True, 0., 'WAITING_SIGNAL'
                )

        recovery_ready = False

        if self.small_signal_recovery_key is not None:
            recovery_evidence_valid = (
                self.morai_small_signal_recovery
                and self.camera_first_unreviewed
                and context.get('association_mode') == MAP_MODE
                and self.small_signal_stop_reason == 'INSUFFICIENT_BRAKING_DISTANCE'
                and self.small_signal_recovery_key == approach_key
                and self.stop_latched
                and not self.entry_authorized
                and a.get('inferred') == 'shared_head'
                and movement in ('straight', 'left')
                and self.current_link == a['controlled_link_id']
                and follows_connector(a, getattr(self, 'local_points', None))
                and source is not None
                and self.fresh_visible_view(now)
                and context.get('candidate_count') == 1
                and context.get('detection_count') == 1
                and bool(candidate)
                and not context.get('ambiguous')
                and not context.get('target_switched')
                and not a.get('signal_release_pending')
                and len(a.get('map_signal_candidates', [])) == 1
                and context['distance_to_stop_m'] >= 3.0
            )

            recovery_signal_verified = (
                recovery_evidence_valid
                and state in ('RED', 'LEFT_RED', 'YELLOW', 'GREEN', 'LEFT_GREEN')
                and context.get('route_association_verified') is True
                and context.get('camera_binding_verified') is True
                and permissions.get('valid') is True
                and evidence.get('valid') is True
            )

            if not recovery_evidence_valid:
                self.small_signal_recovery_key = None
                self.small_signal_recovery_since = None
                self.small_signal_recovery_stamp = None
                self.small_signal_recovery_count = 0

            elif (
                not recovery_signal_verified
                or speed > .08
                or context.get('stop_feasible') is not True
            ):
                self.small_signal_recovery_since = None
                self.small_signal_recovery_stamp = None
                self.small_signal_recovery_count = 0

            else:
                stamp = self.small_signal_recovery_stamp

                if stamp is not None and source < stamp:
                    self.small_signal_recovery_key = None
                    self.small_signal_recovery_since = None
                    self.small_signal_recovery_stamp = None
                    self.small_signal_recovery_count = 0

                elif source != stamp:
                    if stamp is None or source - stamp > 500_000_000:
                        self.small_signal_recovery_since = source
                        self.small_signal_recovery_count = 0

                    self.small_signal_recovery_stamp = source
                    self.small_signal_recovery_count += 1

                recovery_ready = (
                    self.small_signal_recovery_key is not None
                    and self.small_signal_recovery_count >= 3
                    and self.small_signal_recovery_since is not None
                    and source - self.small_signal_recovery_since >= 300_000_000
                )

        context['small_signal_recovery_ready'] = bool(recovery_ready)
        context['small_signal_recovery_count'] = (
            self.small_signal_recovery_count
        )

        if small_signal_approach:
            self.small_signal_approach_key = approach_key

        context['small_signal_approach'] = bool(small_signal_approach)
        context['small_signal_initial_wait'] = bool(small_signal_initial_wait)

        if small_signal_initial_wait:
            return result(
                'SMALL_SIGNAL_TRACK_CONFIRMING',
                True, 0., 'WAITING_SIGNAL'
            )

        if a.get('inferred') == 'route_heads':
            if (context['distance_to_stop_m'] < required
                    or (speed <= .08 and self.current_link == a['controlled_link_id']
                        and follows_connector(a, getattr(self, 'local_points', None)))):
                self.stop_latched = True
        if (a.get('inferred') == 'shared_head' and speed <= .08
                and not small_signal_approach
                and self.current_link == a['controlled_link_id']
                and follows_connector(a, getattr(self, 'local_points', None))
                and (
                    not red
                    or source is None
                    or not context.get('route_association_verified')
                    or not context.get('camera_binding_verified')
                    or context['distance_to_stopline_m']
                        - a['front_offset_m'] - a['buffer_m'] <= .25
                )):
            # Do not restart a stationary vehicle on an unconfirmed phase.
            self.stop_latched = True
        correction = self.map_stop_distance(
            now=now,
            reference_distance=context['distance_to_stopline_m'],
            front_offset=a['front_offset_m'], buffer=a['buffer_m'])
        context.update(correction,red_confirmed=red)
        distance = correction['final_stop_distance']
        # Latch within the stop target's position tolerance so small pose
        # changes after a restart cannot command creep against a red signal.
        # Keep the original feasibility test, with additional PID tracking
        # reserve in the approach command before the final stop buffer.
        reserve = 1.4 if context.get('association_mode') == MAP_MODE else 0.
        confirming = (self.camera_first_unreviewed and allowed and source is not None
                      and speed > .08 and distance >= required and not self.stop_latched)
        tolerance = 0. if confirming else .25
        cap = 0. if self.stop_latched or distance <= tolerance else stop_speed_cap(distance,decel,reaction+reserve)
        if self.stop_only and not allowed and (red or state == 'YELLOW' or self.stable_red):
            if ((speed <= .08 and distance <= 3 * a['buffer_m'])
                    or (distance <= a['buffer_m'] + 1. and 3.6 * speed <= cap)):
                cap = 0.
            elif speed > .08 and 0. < cap <= 3.6 * decel * (reaction + reserve):
                cap = min(cap, 3.6 * (speed + .2 * decel))
                self.terminal_brake_cap = min(cap, self.terminal_brake_cap or cap)
        if self.stop_only and self.terminal_brake_cap is not None:
            cap = min(cap, self.terminal_brake_cap)
        if not self.stop_only and a.get('inferred') == 'route_heads':
            cap = min(cap, 10.)
        if small_signal_approach:
            cap = min(cap, 5.0)

        self.stop_latched = cap <= .05
        reason = {'right':'RIGHT_CROSSING_CLEARANCE_UNVERIFIED',
                  'unknown':'MOVEMENT_UNVERIFIED'}.get(movement)
        if reason is None:
            reason = ('RED_ACTIVE_STOPLINE' if red else 'YELLOW_STOP' if state=='YELLOW'
                      else 'SIGNAL_PERMISSION_UNCONFIRMED')
        if a.get('signal_release_pending') and state == 'LEFT_GREEN':
            reason = 'LEFT_SIGNAL_BINDING_UNVERIFIED'
        return result(reason,self.stop_latched,cap,'WAITING_SIGNAL' if self.stop_latched else 'APPROACH_STOP')

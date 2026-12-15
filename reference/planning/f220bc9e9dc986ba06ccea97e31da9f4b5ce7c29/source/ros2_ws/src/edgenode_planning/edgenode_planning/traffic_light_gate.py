"""Opt-in route/stop-line gate; evidence is never a drive-enable command."""
import hashlib,json,math
from pathlib import Path
from .map_signal_coverage import distant_head, projected_head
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
        self.crosswalk=CrosswalkStopCorrection()
        self.empty_scene_since = self.scene_stamp = self.scene_received = None
        self.reset()

    @property
    def morai_right_trial(self):
        return (isinstance(self.config, dict) and self.config.get('mode') == REVIEWED_MODE
                and self.config.get('morai_empty_scene_right_trial') is True)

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

    def reset(self):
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
        self.view_start = self.view_stamp = self.stripe_stamp = None
        self.unsignalled_stop = False
        self.unsignalled_blocked = False
        self.stoplines_observed_ahead = set()
        self.entry_evidence = None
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

    def reset_green(self):self.green_since=None;self.green_count=0

    def signal(self,a,now,*,near_stop=False,expected_x=.5):
        p=self.payload
        self.selection_diagnostics={}
        try:
            source=p['source_stamp_ns']
            if not (p['schema']==1 and p['status']=='OK' and isinstance(source,int) and source>0
                and 0<=(now-source)/1e9<=.5 and self.received is not None and 0<=(now-self.received)/1e9<=.5
                and source>=self.last_source):return 'UNKNOWN',None,'MISSING_STALE_OR_UNORDERED_EVIDENCE'
            if p['source_topic']!=a['camera_topic'] or p['frame_id']!=a['camera_frame_id'] or p['image_size']!=a['image_size']:return 'UNKNOWN',None,'CAMERA_BINDING_MISMATCH'
            if a.get('inferred') == 'no_mapped_head':
                # A small remote green is not permission. Only exclude a
                # geometrically distinct mapped head from the local search.
                remote = self.remote_green(a, p)
                if remote:
                    self.selection_diagnostics = dict(other_intersection_head=remote)
                    return 'UNKNOWN', source, 'OTHER_INTERSECTION_HEAD'
            if a.get('inferred') == 'direct_head':
                if not getattr(self, 'require_lamp_fusion', False):
                    return 'UNKNOWN', None, 'LAMP_FUSION_REQUIRED'
                u = projected_head(a, getattr(self, 'camera_pose', None))
                if u is None:
                    return 'UNKNOWN', None, 'MAP_HEAD_PROJECTION_AMBIGUOUS'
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
                self.selection_diagnostics=diagnostics
                if getattr(self, 'require_lamp_fusion', False):
                    selected = diagnostics['selected_candidate']
                    evidence = p['detections'][selected['index']].get('lamp_evidence') if selected else None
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
        active_entry = None
        traversal_transition = None
        context=dict(signal_id=None,state='UNKNOWN',distance_to_stopline_m=None,front_distance_to_stopline_m=None,
            distance_to_stop_m=None,waiting=False,phase='DISABLED',binding_failure_reason=None,
            route_association_verified=False,stop_feasible=None,required_stop_distance_m=None)
        context.update(self.crosswalk.diagnostics(now))
        def result(reason,hold=False,cap=None,phase=None):
            if track_traversal:
                distance = context['front_distance_to_stopline_m']
                authorized = (phase in ('GO_ON_GREEN', 'YELLOW_COMMITTED',
                                        'STRAIGHT_ENTRY_COMMITTED', 'LEFT_ENTRY_COMMITTED', 'UNSIGNALLED_ENTRY')
                              and not hold and cap is None)
                previous = self.entry_evidence
                interrupted = self.interrupted_entry
                self.entry_evidence = self.interrupted_entry = None
                if (authorized and path_verified and active_entry is not None
                        and current_link == active_entry['controlled_link_id'] and distance is not None
                        and distance > 0.):
                    self.entry_evidence = (entry_key(active_entry), distance, now, self.last_source)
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
                context.update(intersection_stage=stage, intersection_crossing=self.traversal)
                if traversal_transition == 'INTERSECTION_EXITED':
                    self.traversal = None
            return dict(context,enabled=enabled,hold=hold,speed_cap_kmh=cap,signal_speed_cap_kmh=cap,
                reason=reason,phase=phase or context['phase'],waiting=hold,green_frames=self.green_count,
                stop_requested=cap is not None,evidence_count=context.get('red_frames',0),
                stopline=context.get('stop_line_id'),association=context.get('association_id'),
                green_stable_sec=(now-self.green_since)/1e9 if self.green_since is not None else 0.)
        def fault(reason):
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
                             tuple(map(tuple, route['link_point_ranges'])) if mapped else ())
                if self._fallback_cache is None or self._fallback_cache[0]!=cache_key:
                    if mapped:
                        entries = map_associations(c, route, getattr(self, 'road_limits', None))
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
            self.last_progress=progress;self.last_now=now
            if track_traversal and self.traversal and path_verified:
                exit_arc = self.traversal['exit_arc_m']
                outgoing = self.traversal['outgoing_link']
                following = self.traversal['following_link']
                if progress >= exit_arc and current_link in (outgoing, following):
                    traversal_transition = 'INTERSECTION_EXITED'
            # Prior stoplines at startup do not imply that we observed an entry.
            for entry in ordered:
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
                    proof = self.entry_evidence
                    recovered = self.interrupted_entry
                    if (not proof and recovered and recovered[3]
                            and 0 <= now-recovered[0][2] <= 300_000_000):
                        proof = recovered[0]
                    if (not path_verified or current_link not in (
                            entry['controlled_link_id'], entry['outgoing_link_id'])
                            or not proof or proof[0] != key or not 0 <= now-proof[2] <= 500_000_000
                            or not 0 <= now-proof[3] <= 500_000_000):
                        return fault('UNVERIFIED_STOP_LINE_CROSSING')
                    crossing_state, crossing_source, _ = self.signal(entry, now, near_stop=True)
                    context.update(crossing_permissions=self.selection_diagnostics.get('lamp_permissions'),
                                   crossing_state=crossing_state, authorization_age_ms=(now-proof[2])/1e6)
                    if entry.get('inferred') == 'no_mapped_head':
                        if (crossing_source is None or context.get('crosswalk_detected') or not self.unsignalled_stop
                                or not self.clear_view(now, entry, crossing_state, self.payload, progress)):
                            return fault('UNVERIFIED_STOP_LINE_CROSSING')
                    elif entry.get('inferred') == 'direct_head':
                        direction = {'straight': 'straight_allowed', 'left': 'left_turn_allowed'}.get(entry['movement'])
                        if not self.selection_diagnostics.get('lamp_permissions', {}).get(direction):
                            return fault('UNVERIFIED_STOP_LINE_CROSSING')
                    permissions = self.selection_diagnostics.get('lamp_permissions', {})
                    candidate = self.selection_diagnostics.get('selected_candidate') or {}
                    observed_label = candidate.get('class_name', '').upper()
                    direction = {'straight': 'straight_allowed', 'left': 'left_turn_allowed'}.get(entry['movement'])
                    if recovered and (not permissions.get('valid') or not permissions.get(direction)
                            or self.selection_diagnostics.get('selected_track_id') != recovered[1]
                            or self.selection_diagnostics.get('target_switched')):
                        return fault('UNVERIFIED_STOP_LINE_CROSSING')
                    prohibited = (permissions['valid'] and not permissions.get(direction, False)
                                  if permissions.get('valid') else
                                  crossing_state in ('RED', 'LEFT_RED')
                                  or observed_label in ('RED', 'LEFT_RED', 'YELLOW'))
                    # A positive-distance sample already committed on yellow
                    # keeps that existing dilemma-zone decision.
                    if prohibited and not (self.yellow_committed and crossing_state == 'YELLOW'):
                        return fault('UNVERIFIED_STOP_LINE_CROSSING')
                    self.traversal = dict(unsignalled=entry.get('inferred') == 'no_mapped_head',
                                          stopline=entry['stop_line_id'], crossed_at_m=progress,
                                          confirmed_green=bool(
                                              permissions.get('valid') and permissions.get(direction)
                                              and not self.yellow_committed
                                              and not self.selection_diagnostics.get('target_switched')
                                              and crossing_state in ('GREEN', 'LEFT_GREEN')),
                                          movement=entry['movement'], stop_arc_m=entry['stop_arc_m'],
                                          front_distance_before_m=proof[1],
                                          outgoing_link=entry['outgoing_link_id'],
                                          following_link=entry['following_link_id'],
                                          exit_arc_m=entry['outgoing_end_arc_m'])
                    traversal_transition = 'STOP_LINE_CROSSED'
                elif (reviewed and self.active_signal == key
                        and self.approached and not (self.entry_authorized or self.yellow_committed
                                                     or 0 < now <= self.visibility_exit_until_ns)):
                    continue
                self.cleared.add(key)
            a=next((a for a in ordered if entry_key(a) not in self.cleared),None)
            if track_traversal and (not path_verified or current_link not in route['link_ids']):
                return fault('PATH_UNVERIFIED')
            # An earlier green must not remove the braking limit for a nearby
            # unresolved boundary, even before the earlier line is crossed.
            if mapped and ordered and ordered[-1].get('blocker') and a is not ordered[-1]:
                boundary = ordered[-1]
                remaining = (boundary['stop_arc_m'] - progress - boundary['front_offset_m']
                             - boundary['buffer_m'])
                context['unreviewed_link'] = boundary['controlled_link_id']
                context['boundary_distance_m'] = remaining
                context['boundary_cap_kmh'] = stop_speed_cap(remaining, decel, reaction)
            active_entry = a
            if a is None:
                context['route_association_verified'] = mapped
                return result('ROUTE_STOPLINES_PASSED' if unverified_camera else 'VERIFIED_SIGNALS_CLEARED',phase='CLEARED')
            if mapped and a.get('blocker'):
                frame = self.payload or {}
                if isinstance(frame, dict):
                    context.update(unbound_detections=len(frame.get('detections') or []),
                                   unbound_signal_state=frame.get('state'), map_evidence='unresolved')
                front = a['stop_arc_m'] - progress - a['front_offset_m']
                distance = front - a['buffer_m']
                required = speed*reaction + speed*speed/(2*decel)
                context.update(geometric_movement=a.get('geometric_movement'),
                               geometric_turn_deg=a.get('geometric_turn_deg'),
                               outgoing_link=a.get('outgoing_link_id'),
                               unreviewed_link=a['controlled_link_id'], stop_arc_m=a['stop_arc_m'],
                               distance_to_stopline_m=a['stop_arc_m']-progress,
                               front_distance_to_stopline_m=front, distance_to_stop_m=distance,
                               required_stop_distance_m=required, stop_feasible=distance >= required)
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
                # Allow extra tracking lag on approaches with no release authority.
                # Once braking requires a full stop, falling speed cannot re-arm it.
                if distance <= .5 or distance < required:
                    self.boundary_hold = True
                # During a turn the speed estimate and pedal response lag the
                # falling target. Brake earlier without changing the hold test.
                if self.traversal and self.traversal.get('movement') == 'left':
                    cap = stop_speed_cap(distance, .75*decel, reaction + 1.)
                else:
                    cap = stop_speed_cap(distance, decel, reaction + .5)
                if self.boundary_hold:
                    cap = 0.
                return result(a['blocker'], self.boundary_hold, cap,
                              'WAITING_SIGNAL' if self.boundary_hold else 'APPROACH_STOP')
            if self.active_signal!=entry_key(a):
                self.active_signal=entry_key(a);self.reset_green()
                self.view_start = self.view_stamp = self.stripe_stamp = None
                self.unsignalled_stop = False
                self.unsignalled_blocked = False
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
            context.update(signal_id=a['signal_id'],route_association_verified=not fallback,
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
            if a.get('inferred'):
                context.update(map_evidence=a['inferred'], outgoing_link=a['outgoing_link_id'])
                if a['inferred'] == 'no_mapped_head':
                    if source is None or not path_verified or context.get('crosswalk_detected'):
                        self.view_start = self.stripe_stamp = None
                    clear = (source is not None and path_verified and current_link == a['controlled_link_id']
                             and not context.get('crosswalk_detected')
                             and self.clear_view(now, a, state, self.payload, progress))
                    context.update(view_confirmed=bool(clear),
                                   intersection_view=(self.payload or {}).get('intersection_view'))
                    if not clear:
                        # A live conflict after departure must not create repeated
                        # stop/creep cycles on subsequent blank detector frames.
                        if self.unsignalled_stop and speed > .08:
                            self.unsignalled_blocked = True
                        self.unsignalled_stop = False
                    if self.unsignalled_blocked:
                        self.entry_authorized = False
                        return result('ENTRY_EVIDENCE_LOST', True, 0., 'WAITING_SIGNAL')
                    if clear and 0 < front_distance <= a['buffer_m'] + 1. and speed <= .08:
                        self.unsignalled_stop = True
                    if clear and self.unsignalled_stop:
                        self.last_source = source
                        self.entry_authorized = True
                        return result('MAP_AND_VIEW_UNSIGNALLED', phase='UNSIGNALLED_ENTRY')
                    self.entry_authorized = False
                    cap = stop_speed_cap(distance, decel, reaction + .7) if distance > .25 else 0.
                    return result('UNSIGNALLED_STOP_REQUIRED' if clear else 'INTERSECTION_VIEW_UNCONFIRMED',
                                  cap == 0., cap, 'WAITING_SIGNAL' if not cap else 'APPROACH_STOP')
            if reviewed:
                return self.reviewed_decision(a,state,source,now,speed,required,decel,reaction,context,result)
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
            correction=self.crosswalk.apply(now=now,state=state,red_confirmed=self.stable_red,
                reference_distance=stop-progress,front_offset=a['front_offset_m'],buffer=a['buffer_m'])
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

    def clear_view(self, now, entry, state, payload, progress):
        # Only for a topologically verified, head-free connector. A blank
        # detection list cannot substitute for a visible road and marking.
        p = payload or {}
        view = p.get('intersection_view') or {}
        stamp = p.get('source_stamp_ns')
        if (not isinstance(view, dict) or view.get('visible') is not True
                or view.get('lamp_veto') is not False or state != 'UNKNOWN'
                or not ((p.get('detections') == [] and p.get('state') == 'UNKNOWN')
                        or self.remote_green(entry, p))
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

    def reviewed_decision(self,a,state,source,now,speed,required,decel,reaction,context,result):
        self.approached = True
        movement = a['movement']
        allowed = (movement,state) in (('straight','GREEN'),('left','LEFT_GREEN'))
        if getattr(self, 'require_lamp_fusion', False):
            permissions = context['lamp_permissions']
            direction = {'straight': 'straight_allowed', 'left': 'left_turn_allowed'}.get(movement)
            allowed = permissions['valid'] and permissions.get(direction, False)
        if a.get('signal_release_pending'):
            allowed = False
        was_authorized = self.entry_authorized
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
            self.stop_latched = False
            return result('GREEN_RELEASE',phase='GO_ON_GREEN')

        red = state in ('RED','LEFT_RED')
        correction = self.crosswalk.apply(now=now,state='RED' if red else state,red_confirmed=red,
            reference_distance=context['distance_to_stopline_m'],front_offset=a['front_offset_m'],buffer=a['buffer_m'])
        context.update(correction,red_confirmed=red)
        distance = correction['final_stop_distance']
        # Latch within the stop target's position tolerance so small pose
        # changes after a restart cannot command creep against a red signal.
        # Keep the original feasibility test, with additional PID tracking
        # reserve in the approach command before the final stop buffer.
        reserve = .7 if context.get('association_mode') == MAP_MODE else 0.
        cap = 0. if self.stop_latched or distance <= .25 else stop_speed_cap(distance,decel,reaction+reserve)
        self.stop_latched = cap <= .05
        reason = {'right':'RIGHT_CROSSING_CLEARANCE_UNVERIFIED',
                  'unknown':'MOVEMENT_UNVERIFIED'}.get(movement)
        if reason is None:
            reason = ('RED_ACTIVE_STOPLINE' if red else 'YELLOW_STOP' if state=='YELLOW'
                      else 'SIGNAL_PERMISSION_UNCONFIRMED')
        if a.get('signal_release_pending') and state == 'LEFT_GREEN':
            reason = 'LEFT_SIGNAL_BINDING_UNVERIFIED'
        return result(reason,self.stop_latched,cap,'WAITING_SIGNAL' if self.stop_latched else 'APPROACH_STOP')

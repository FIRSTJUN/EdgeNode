"""Opt-in route/stop-line gate; evidence is never a drive-enable command."""
import hashlib,json,math
from pathlib import Path
from .stop_line_geometry import resolve,stop_speed_cap
from .route_stopline_fallback import (
    MODE, REVIEWED_MODE, associations_for_route, entry_key, reviewed_associations,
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

    def observe_morai_objects(self, msg, now):
        stamp = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        empty = (msg.header.frame_id == 'ObjectInfo' and 0 <= now-stamp <= 400_000_000
                 and msg.num_of_npcs == msg.num_of_pedestrian == msg.num_of_obstacle == 0
                 and not (msg.npc_list or msg.pedestrian_list or msg.obstacle_list))
        if not empty or (self.scene_stamp is not None and stamp < self.scene_stamp):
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
                    box_xyxy=[x-w/2,y-h/2,x+w/2,y+h/2]))
            self.observe(dict(schema=1,status='OK',
                source_stamp_ns=stamp['sec']*1_000_000_000+stamp['nanosec'],
                source_topic=camera_topic,frame_id=p['frame_id'],
                image_size=[p['image_width'],p['image_height']],detections=rows,
                state=p.get('state','UNKNOWN')),now)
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
            if a.get('association_id') in (MODE, REVIEWED_MODE):
                state,diagnostics=self.candidate_selector.select(p['detections'],a,source,
                    near_stop=near_stop,expected_x=expected_x,
                    directional=a['association_id']==REVIEWED_MODE)
                self.selection_diagnostics=diagnostics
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

    def decision(self,enabled,route,progress,speed,now,heading_diff=0.,route_node_ids=None,ego_yaw=None):
        reviewed = isinstance(self.config, dict) and self.config.get('mode') == REVIEWED_MODE
        context=dict(signal_id=None,state='UNKNOWN',distance_to_stopline_m=None,front_distance_to_stopline_m=None,
            distance_to_stop_m=None,waiting=False,phase='DISABLED',binding_failure_reason=None,
            route_association_verified=False,stop_feasible=None,required_stop_distance_m=None)
        context.update(self.crosswalk.diagnostics(now))
        def result(reason,hold=False,cap=None,phase=None):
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
        context.update(fallback_used=fallback,association_mode=REVIEWED_MODE if reviewed else MODE if fallback else 'VERIFIED_SIGNAL_BINDING')
        if not isinstance(c,dict) or (not unverified_camera and c.get('verified') is not True) or not route:return fault('ASSOCIATION_NOT_VERIFIED')
        try:
            digest=route_digest(route['points'])
            if self._route_digest!=digest:
                self.reset();self._route_digest=digest
            if not unverified_camera and c['route_sha256']!=digest:return fault('ROUTE_BINDING_MISMATCH')
            policy=c.get('stop_policy',{})
            if not unverified_camera and policy.get('braking_verified') is not True:return fault('STOPPING_POLICY_NOT_VERIFIED')
            decel=policy.get('deceleration_mps2');reaction=policy.get('reaction_sec')
            if not finite(decel) or not 0<decel<=1.5 or not finite(reaction) or not 0<reaction<=5:return fault('INVALID_STOPPING_POLICY')
            if unverified_camera:
                cache_key=(digest,tuple(route_node_ids or []),tuple(route['link_ids']))
                if self._fallback_cache is None or self._fallback_cache[0]!=cache_key:
                    entries = (reviewed_associations(c,route,route_node_ids,digest) if reviewed
                               else associations_for_route(c,route,route_node_ids))
                    self._fallback_cache=(cache_key,entries)
                entries=self._fallback_cache[1]
            else:entries=c['associations']
            if not entries or any(not isinstance(a,dict) for a in entries):return fault('NO_VERIFIED_STOP_LINES')
            ordered=sorted(entries,key=lambda a:a['stop_arc_m'])
            if len({entry_key(a) for a in ordered})!=len(ordered):return fault('AMBIGUOUS_SIGNAL_BINDING')
            for a in ordered:
                keys=['stop_arc_m','front_offset_m','buffer_m','clearance_m','approach_m','max_heading_error_deg']
                movements = ('straight','left','right','unknown') if reviewed else ('route_color_fallback',) if fallback else ('straight',)
                if (not all(finite(a[k]) and a[k]>=0 for k in keys) or a['buffer_m']<=0 or (not unverified_camera and a['clearance_m']<=0)
                    or a['approach_m']<=0 or not 0<a['max_heading_error_deg']<=45
                    or a['controlled_link_id'] not in route['link_ids'] or a['movement'] not in movements):return fault('BINDING_GEOMETRY_OR_MOVEMENT_UNVERIFIED')
                if not unverified_camera and any(a.get(k) is not True for k in ['stop_line_binding_verified','front_offset_verified','camera_binding_verified']):return fault('BINDING_EVIDENCE_NOT_VERIFIED')
                resolve(route['points'],a['stop_line_xy'],a['stop_arc_m'])
                roi=a['roi_xyxy_norm']
                if len(roi)!=4 or not all(finite(v) and 0<=v<=1 for v in roi) or not roi[0]<roi[2] or not roi[1]<roi[3]:return fault('INVALID_CAMERA_ROI')
            if not all(finite(v) for v in [progress,speed,now,heading_diff]) or progress<0 or speed<0:return fault('POSE_OR_SPEED_INVALID')
            if self.morai_right_trial and not self.morai_scene_clear(now):
                return fault('MORAI_RIGHT_TRIAL_SCENE_NOT_CLEAR')
            if self.last_progress is not None:
                dt=(now-self.last_now)/1e9
                if not 0<=dt<=.6 or progress<self.last_progress-1 or progress-self.last_progress>max(2.,speed*dt+1.):return fault('PROGRESS_DISCONTINUITY')
            self.last_progress=progress;self.last_now=now
            # Never brake for an earlier route crossing, including startup after it.
            for entry in ordered:
                if entry['stop_arc_m']-progress-entry['front_offset_m']<=0:
                    if (reviewed and self.active_signal == entry_key(entry)
                            and self.approached and not (self.entry_authorized or self.yellow_committed
                                                         or 0 < now <= self.visibility_exit_until_ns)):
                        continue
                    self.cleared.add(entry_key(entry))
            a=next((a for a in ordered if entry_key(a) not in self.cleared),None)
            if a is None:return result('ROUTE_STOPLINES_PASSED' if unverified_camera else 'VERIFIED_SIGNALS_CLEARED',phase='CLEARED')
            if self.active_signal!=entry_key(a):
                self.active_signal=entry_key(a);self.reset_green()
                self.candidate_selector=TrafficLightCandidateSelector();self._selected_track_id=None
                self.red_since=None;self.red_count=0;self.red_last=None;self.stable_red=False
                self.sample_source=None;self.sample_color=None;self.last_source=0;self.stop_latched=False
                self.approached=False;self.entry_authorized=False;self.yellow_committed=False
                self.visibility_exit_until_ns = self.green_near_image_edge_ns = 0
                self.green_edge_box = None
                self.right_full_stop = False
            stop=resolve(route['points'],a['stop_line_xy'],a['stop_arc_m'])['arc_m']
            front_distance=stop-progress-a['front_offset_m'];distance=front_distance-a['buffer_m']
            required=speed*reaction+speed*speed/(2*decel)
            context.update(signal_id=a['signal_id'],route_association_verified=not fallback,
                movement=a['movement'],camera_binding_verified=not unverified_camera,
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
            if distance>a['approach_m']:
                self.reset_green();self.red_since=None;self.red_count=0;self.red_last=None
                self.stable_red=False;self.stop_latched=False
                return result('BEFORE_VERIFIED_APPROACH',phase='CRUISE_BEFORE_APPROACH')
            if abs(heading_diff)>a['max_heading_error_deg']:return fault('CAMERA_POSE_OUTSIDE_CALIBRATION')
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
        except (IndexError,KeyError,TypeError,ValueError,OverflowError,StopIteration) as exc:
            reason=str(exc) if isinstance(exc,ValueError) else 'INVALID_ASSOCIATION_OR_EVIDENCE'
            return fault(reason)

    def reviewed_decision(self,a,state,source,now,speed,required,decel,reaction,context,result):
        self.approached = True
        movement = a['movement']
        allowed = (movement,state) in (('straight','GREEN'),('left','LEFT_GREEN'))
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
        cap = 0. if self.stop_latched or distance <= .25 else stop_speed_cap(distance,decel,reaction)
        self.stop_latched = cap <= .05
        reason = {'right':'RIGHT_CROSSING_CLEARANCE_UNVERIFIED',
                  'unknown':'MOVEMENT_UNVERIFIED'}.get(movement)
        if reason is None:
            reason = ('RED_ACTIVE_STOPLINE' if red else 'YELLOW_STOP' if state=='YELLOW'
                      else 'SIGNAL_PERMISSION_UNCONFIRMED')
        if a.get('signal_release_pending') and state == 'LEFT_GREEN':
            reason = 'LEFT_SIGNAL_BINDING_UNVERIFIED'
        return result(reason,self.stop_latched,cap,'WAITING_SIGNAL' if self.stop_latched else 'APPROACH_STOP')

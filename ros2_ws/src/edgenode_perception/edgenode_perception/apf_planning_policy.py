"""APF route policy for the existing Planning/Control chain, no actuation."""
import copy
from .apf_drive_policy import DrivePolicy
from .lane_maneuver_shadow import nearest
from .lane_maneuver_context import digest
from . import apf_shadow as apf


class PlanningManeuverPolicy:
    def __init__(self,speed_kmh=2.):
        self.core=DrivePolicy(speed_kmh);self.state='NORMAL';self.pending=False
    def stop(self,reasons):self.state='STOP';return self.core.stop(reasons)
    def evaluate(self,f):
        if self.core.stopped:return self.core.result('STOP',reasons=self.core.reason)
        try:return self._evaluate(f)
        except (ValueError,KeyError,TypeError,IndexError) as exc:return self.stop(['APF_INVALID_INPUT:'+str(exc)])
    def _evaluate(self,f):
        errors=self.core.gates(f)
        if errors:return self.stop(errors)
        hint=f.get('preview_speed_kmh',self.core.speed_kmh)
        if not isinstance(hint,(int,float)) or not 0<hint<=3:return self.stop(['INVALID_PLANNING_SPEED_HINT'])
        self.core.speed_kmh=hint
        if self.core.armed and not self.core.completed:
            r=self.core.evaluate(f);self.state=r['state'];return r
        if self.core.armed and self.core.origin and (self.core.origin['route_hash']!=digest(f['global_path']) or self.core.origin['map_hash']!=f['map_hash']):return self.stop(['ORIGINAL_ROUTE_OR_MAP_CHANGED'])
        ego_s=nearest(f['ego'][:2],f['global_path'])[0];blocked=False
        for t in f['fusion'].get('tracks',[]):
            station,lateral,_=nearest(t['observed_map_xy_m'],f['global_path'])
            if ego_s-3<=station<=ego_s+50 and abs(lateral)<=apf.HALF_WIDTH_M+apf.objects([t])[0][1]:blocked=True
        if not blocked:
            if self.pending:return self.stop(['BLOCKER_LOST_DURING_AVOIDANCE_CHECK'])
            audit=self.core.audit(f['local_path'],f,follow_lane=f['context']['current_lane_id'])
            if not audit['geometry_feasible']:return self.stop(audit['rejection_reasons'])
            self.state='NORMAL';return self.core.result('NORMAL',points=f['local_path'],audit=audit)
        if not self.pending:
            self.pending=True;self.state='AVOIDANCE_CHECK';return self.core.result(self.state,reasons=['EVALUATING_APF_CANDIDATES'])
        # Approval must not race braking. Planning holds zero target speed while
        # stopped odometry is awaited; its existing evaluation timeout remains.
        if f['speed_mps']>=.1:
            return self.core.result('AVOIDANCE_CHECK',reasons=['WAITING_FOR_MEASURED_STOP'])
        r=self.core.proposal(f)
        if r['state']!='PREFLIGHT_READY':return self.stop(r['rejection_reasons'])
        self.core.plan=copy.deepcopy(r['chosen']);self.core.origin=dict(route_hash=digest(f['global_path']),map_hash=f['map_hash'],local_path=copy.deepcopy(f['local_path']),blocker_ids=r['blocker_ids']);self.core.armed=True;self.core.completed=False;self.core.last_now=f['now'];self.pending=False;self.state='LANE_CHANGE_OUT'
        return self.core.result(self.state,points=self.core.plan['points'],chosen=self.core.plan,audit=self.core.plan['audit'],candidates=r['candidates'])

"""Confirmed SHADOW policy: STOP is terminal; no rerouting or recovery."""
import copy
import math
import numpy as np
from .lane_maneuver_shadow import LaneManeuverPolicy


class ConfirmedShadowPolicy:
    """Reuse every existing gate, add the user's stricter terminal STOP policy.

    This pure adapter is intentionally not wired into any operating ROS node.
    Instantiate a new experiment explicitly; no reset/resume/recovery API exists.
    """
    def __init__(self):
        self._policy=LaneManeuverPolicy()
        self._stop_record=None
        self.evaluation_calls=0

    def evaluate(self,frame):
        if not isinstance(frame,dict):frame={}
        if self._stop_record is not None:
            result=copy.deepcopy(self._stop_record)
            stamp=frame.get('now',result['stamp_s'])
            if isinstance(stamp,(int,float)) and math.isfinite(stamp):result['stamp_s']=stamp
            result['rejection_reasons']=list(result['rejection_reasons'])+['STOP_LATCHED_NO_RECOVERY']
            result['core_evaluation_calls']=self.evaluation_calls
            result.update(candidates={},new_inputs_evaluated=False)
            return result
        self.evaluation_calls+=1
        try:
            result=self._policy.evaluate(frame)
        except (ValueError,KeyError,TypeError,IndexError,AttributeError) as exc:
            result=dict(state='UNKNOWN',stamp_s=0.,rejection_reasons=['INVALID_POLICY_INPUT: '+str(exc)],selected_points=[],candidates={})
        uncertain=result['state']=='UNKNOWN'
        return_failed=any(r.startswith('RETURN_REJECTED:') for r in result['rejection_reasons'])
        if uncertain or return_failed or result['state']=='STOP':
            result=copy.deepcopy(result)
            if uncertain:result['rejection_reasons'].append('UNCERTAIN_INFORMATION_REQUIRES_STOP')
            if return_failed:result['rejection_reasons'].append('RETURN_UNAVAILABLE_REQUIRES_STOP')
            result.update(state='STOP',selected_points=[],shadow_feasible=False,candidate_kind='SAFE_STOP_CANDIDATE',
                stop_candidate=dict(hold_xy_m=self._hold_xy(frame),target_speed_mps=0.,command_emitted=False),
                mode='SHADOW_ONLY',actuation_enabled=False,approved=False)
            self._stop_record=copy.deepcopy(result)
        result.update(new_inputs_evaluated=True,policy='CONFIRMED_NO_RECOVERY',stop_latched=self._stop_record is not None,core_evaluation_calls=self.evaluation_calls)
        if self._stop_record is not None:self._stop_record=copy.deepcopy(result)
        return result

    @staticmethod
    def _hold_xy(frame):
        try:
            p=np.asarray(frame.get('ego',[0.,0.]),float)
            if p.ndim==1 and len(p)>=2 and np.isfinite(p[:2]).all():return p[:2].tolist()
        except (TypeError,ValueError):pass
        return [0.,0.]

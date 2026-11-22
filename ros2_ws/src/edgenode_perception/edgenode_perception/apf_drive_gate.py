"""ROS-independent command checks for the separate MORAI-only output gate."""
import math
from .apf_curvature_trajectory import HARD_LIMIT


def command_errors(cmd):
    keys=('accel','brake','front_steer','rear_steer','velocity','acceleration')
    if any(not isinstance(cmd.get(k),(int,float)) or isinstance(cmd[k],bool) or not math.isfinite(cmd[k]) for k in keys):return ['INVALID_CONTROLLER_COMMAND']
    errors=[]
    if cmd.get('longl_cmd_type')!=1:errors.append('INVALID_LONGITUDINAL_MODE')
    if not 0<=cmd['accel']<=.6 or not 0<=cmd['brake']<=.8 or cmd['accel']>0 and cmd['brake']>0:errors.append('PEDAL_LIMIT')
    if abs(cmd['front_steer'])>.7 or abs(math.tan(cmd['front_steer']*.610865)/2.84)>HARD_LIMIT:errors.append('COMMAND_CURVATURE_LIMIT')
    if cmd['rear_steer']!=0 or cmd['velocity']!=0 or cmd['acceleration']!=0:errors.append('UNSUPPORTED_CONTROLLER_FIELDS')
    return errors


def decision_errors(decision,now,receive_age):
    if not isinstance(decision,dict):return ['DECISION_MISSING']
    errors=[]
    if decision.get('mode')!='MORAI_DRIVE_TEST' or decision.get('source_provenance')!='REAL_KCITY_LIVE':errors.append('NON_LIVE_DECISION')
    if decision.get('approved') is not True or decision.get('armed') is not True:errors.append('PATH_NOT_APPROVED_OR_NOT_ARMED')
    stamp=decision.get('stamp_s');expiry=decision.get('input_expiry_s');speed=decision.get('speed_kmh')
    finite=lambda v:isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v)
    if not finite(stamp) or not finite(expiry) or not 0<=now-stamp<=.2 or not 0<=receive_age<=.2 or now>expiry:errors.append('DECISION_OR_INPUT_EXPIRED')
    if not finite(speed) or not 0<speed<=3:errors.append('TARGET_SPEED_LIMIT')
    return errors

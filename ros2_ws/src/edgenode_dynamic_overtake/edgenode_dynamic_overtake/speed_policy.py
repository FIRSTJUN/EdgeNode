"""D-only stage speed commands; validation retains the cruise upper bound."""
import math

def entry_speed(cruise,requested):
    if not math.isfinite(requested) or not 0.<requested<=cruise:raise ValueError('D entry speed must be positive and no greater than cruise')
    return requested

def stage_speed_cap(state,cruise,entry,retained=None):
    if state not in ('AVOID_ENTRY','AVOID_HOLD','RETURN'):raise ValueError('D stage speed policy outside a dynamic episode')
    cap=entry_speed(cruise,entry) if state=='AVOID_ENTRY' else cruise
    return cap if retained is None else min(cap,retained)

"""Classify bounded, physically stationary pre-departure validation only."""
class DepartureObservation:
    """Remember motion commands even while waiting for an arming RPC reply."""
    def __init__(self):self.departed=False
    def observe(self,topic,value):
        if topic=='/ego_vehicle_status':moving=value.get('speed_kmh',0.)>.15
        elif topic=='/ctrl_cmd':moving=value.get('accel',0.)>0.
        elif topic=='/planning/target_speed':moving=value>0.
        else:moving=False
        self.departed=self.departed or moving

def stationary_startup_validation(values,elapsed_s,grace_s,departed):
    if departed or not 0.<grace_s<=3. or not 0.<=elapsed_s<=grace_s:return False
    ego=values.get('/ego_vehicle_status',{});command=values.get('/ctrl_cmd',{})
    sensor=values.get('/planning/s4_sensor_state',{});debug=values.get('/planning/avoidance_debug',{})
    diagnostics=values.get('/planning/diagnostics',{})
    # Planning deliberately withdraws the path while its three-pose startup
    # interlock runs. This exact transient is not a latched planner BLOCKED.
    # The enclosing predicates still require a physically stationary vehicle,
    # zero motion commands, healthy sources, and no previous departure.
    interlock=(debug.get('state')=='VALIDATING'
        and debug.get('reason')=='WAIT_FRESH_VALIDATION'
        and debug.get('blocked') is True and not debug.get('active'))
    normal=(debug.get('state')=='NORMAL' and not debug.get('blocked')
        and not debug.get('active') and not debug.get('reason')
        and values.get('/planning/local_path',{}).get('points',0)>=2)
    return bool(values.get('/planning/fsm_state')=='EMERGENCY_STOP'
        and (values.get('/planning/drive_status')=='NOT_READY'
            or interlock and values.get('/planning/drive_status')=='DISABLED')
        and values.get('/planning/map_match_status')=='MATCHED'
        and values.get('/planning/target_speed')==0.
        and ego.get('speed_kmh',float('inf'))<=.15
        and command.get('accel')==0. and command.get('brake',0.)>=.6
        and sensor.get('ready') is True and not sensor.get('latched_reason') and not sensor.get('recovery_pending')
        and (interlock or normal)
        and not diagnostics.get('route_error')
        )

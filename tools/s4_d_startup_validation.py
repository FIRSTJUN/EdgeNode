"""Classify bounded, physically stationary pre-departure validation only."""
def stationary_startup_validation(values,elapsed_s,grace_s,departed):
    if departed or not 0.<grace_s<=3. or not 0.<=elapsed_s<=grace_s:return False
    ego=values.get('/ego_vehicle_status',{});command=values.get('/ctrl_cmd',{})
    sensor=values.get('/planning/s4_sensor_state',{});debug=values.get('/planning/avoidance_debug',{})
    diagnostics=values.get('/planning/diagnostics',{})
    return bool(values.get('/planning/fsm_state')=='EMERGENCY_STOP'
        and values.get('/planning/drive_status')=='NOT_READY'
        and values.get('/planning/map_match_status')=='MATCHED'
        and values.get('/planning/target_speed')==0.
        and ego.get('speed_kmh',float('inf'))<=.15
        and command.get('accel')==0. and command.get('brake',0.)>=.6
        and sensor.get('ready') is True and not sensor.get('latched_reason')
        and debug.get('state') in ('NORMAL','VALIDATING') and not debug.get('blocked') and not debug.get('active')
        and debug.get('reason','') in ('','WAIT_FRESH_VALIDATION')
        and not diagnostics.get('route_error')
        and values.get('/planning/local_path',{}).get('points',0)>=2)

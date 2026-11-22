"""SYNTHETIC control-disabled policy tests, never live evidence files."""
import copy,math
import numpy as np
from lane_maneuver_fixtures import frame,actor
from edgenode_perception.apf_drive_policy import DrivePolicy
from edgenode_perception.apf_drive_gate import command_errors,decision_errors
from edgenode_control.pure_pursuit import PurePursuit
from edgenode_control.control_node import PID


def scene(now=100.):
    f=frame(now,tracks=[actor(30)]);f['speed_mps']=0.;f['local_path']=f['global_path'][:21];return f


def test_synthetic_preflight_and_frozen_path_with_real_pursuit_pid():
    f=scene();saved=copy.deepcopy(f);p=DrivePolicy();r=p.evaluate(f)
    assert r['state']=='PREFLIGHT_READY',r['rejection_reasons']
    assert not p.armed and r['target_speed_kmh']==0 and f==saved
    r=p.arm(f);assert r['armed']
    selected=p.plan;assert selected['maximum_curvature_1pm']<=.1604669
    for t,station in [(101,5),(102,20),(103,42),(104,49.8)]:
        points=np.array(selected['points']);s=np.linspace(0,selected['reference']['requested_length_m'],len(points));i=int(np.argmin(abs(s-station)));xy=points[i];tangent=points[min(i+1,len(points)-1)]-points[max(0,i-1)];yaw=math.atan2(tangent[1],tangent[0])
        f=scene(t);f['ego']=[*xy,yaw];f['context']['current_lane_id']='B' if xy[1]>=2 else 'A';f['local_path']=[[float(x),0.] for x in np.linspace(xy[0],xy[0]+20,41)]
        r=p.evaluate(f);assert r['state']!='STOP',r['rejection_reasons']
        pts=[[x,y,0.] for x,y in r['selected_points']];out=PurePursuit().compute(pts,*f['ego'],lookahead_distance_m=2.5)
        assert out and math.isfinite(out['steering_normalized'])
        assert math.isfinite(PID(.14,.015,.02,12).update(2.,1/30))
    assert p.completed and r['state']=='NORMAL'


def test_unknown_or_blocked_permission_cannot_arm_or_auto_recover():
    for gate in ['projection','context','occupancy']:
        f=scene();f[gate]={};p=DrivePolicy();assert not p.arm(f)['armed']
        assert p.evaluate(scene(101))['state']=='STOP'
    f=scene();f['evidence']['permissions']=[];p=DrivePolicy();assert p.arm(f)['state']=='STOP'


def test_current_observed_person_required_before_any_drive():
    f=scene();f['fusion']['tracks']=[];p=DrivePolicy()
    assert p.arm(f)['state']=='STOP' and not p.armed
    assert not p.arm(scene(101))['armed']


def test_return_failure_stale_and_manual_stop_are_terminal():
    for kind in ['stale','permission','missing','disable','clock']:
        p=DrivePolicy();assert p.arm(scene())['armed'];f=scene(101)
        if kind=='stale':f['receive_fresh']['fusion']=False
        elif kind=='permission':f['evidence']['permissions']=f['evidence']['permissions'][:1]
        elif kind=='missing':f['fusion']['tracks']=[]
        elif kind=='clock':f=scene(99)
        else:p.stop('MANUAL_DISABLE')
        assert p.evaluate(f)['state']=='STOP'
        assert p.evaluate(scene(102))['state']=='STOP'


def test_slower_test_speed_keeps_real_prediction_horizon():
    f=scene();f['occupancy']['prediction_horizon_s']=40.
    assert DrivePolicy(1.).arm(f)['state']=='STOP'


def test_command_and_decision_limits():
    good=dict(longl_cmd_type=1,accel=.2,brake=0.,front_steer=.1,rear_steer=0.,velocity=0.,acceleration=0.)
    assert not command_errors(good)
    for key,value in [('front_steer',.71),('accel',float('nan')),('rear_steer',.1),('longl_cmd_type',2),('accel',.61)]:
        assert command_errors(dict(good,**{key:value}))
    d=dict(mode='MORAI_DRIVE_TEST',source_provenance='REAL_KCITY_LIVE',approved=True,armed=True,stamp_s=100.,input_expiry_s=100.2,speed_kmh=2.)
    assert not decision_errors(d,100.1,.1)
    assert decision_errors(d,100.21,.1) and decision_errors(dict(d,speed_kmh=3.1),100.1,.1)


def test_normal_follow_only_after_same_session_person_preflight_then_new_blocker():
    p=DrivePolicy();assert p.evaluate(scene())['state']=='PREFLIGHT_READY'
    clear=scene(101);clear['fusion']['tracks']=[]
    # The empty list alone did not qualify the session: all reviewed coverage,
    # prediction, lane, calibration and other gates must still pass.
    assert p.arm(clear)['state']=='NORMAL'
    assert p.evaluate(dict(clear,now=101))['state']=='NORMAL'
    assert p.evaluate(scene(102))['state']=='LANE_CHANGE_OUT'

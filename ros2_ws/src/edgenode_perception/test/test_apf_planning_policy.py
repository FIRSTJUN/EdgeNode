"""SYNTHETIC scenario replay; no real sensor validation and no command publisher."""
import copy,math
import numpy as np
from lane_maneuver_fixtures import frame,actor
from edgenode_perception.apf_planning_policy import PlanningManeuverPolicy


def scene(now=100.,tracks=None):
    f=frame(now,tracks=[] if tracks is None else tracks);f['speed_mps']=0.;f['local_path']=f['global_path'][:21];return f


def outgoing():
    p=PlanningManeuverPolicy();f=scene(tracks=[actor(30)])
    assert p.evaluate(f)['state']=='AVOIDANCE_CHECK'
    f=scene(100.1,[actor(30)]);saved=copy.deepcopy(f['local_path']);r=p.evaluate(f)
    assert r['state']=='LANE_CHANGE_OUT',r['rejection_reasons']
    assert p.core.origin['local_path']==saved
    return p


def test_normal_avoid_adjacent_return_normal_without_controller_switch():
    p=PlanningManeuverPolicy();f=scene();saved=copy.deepcopy(f['local_path']);r=p.evaluate(f)
    assert r['state']=='NORMAL' and r['selected_points']==saved
    assert p.evaluate(scene(100.1,[actor(30)]))['state']=='AVOIDANCE_CHECK'
    assert p.evaluate(scene(100.2,[actor(30)]))['state']=='LANE_CHANGE_OUT'
    plan=p.core.plan;states=[]
    for now,station in [(101,5),(102,20),(103,42),(104,49.8)]:
        q=np.array(plan['points']);s=np.linspace(0,plan['reference']['requested_length_m'],len(q));i=int(np.argmin(abs(s-station)));t=q[min(i+1,len(q)-1)]-q[max(0,i-1)];yaw=math.atan2(t[1],t[0])
        f=scene(now,[actor(30)]);f['ego']=[*q[i],yaw];f['context']['current_lane_id']='B' if q[i,1]>=2 else 'A';f['local_path']=[[float(x),0.] for x in np.linspace(q[i,0],q[i,0]+20,41)]
        r=p.evaluate(f);states.append(r['state']);assert r['state']!='STOP',r['rejection_reasons']
    assert states==['LANE_CHANGE_OUT','ADJACENT_LANE_FOLLOW','LANE_RETURN','NORMAL']
    assert p.core.origin['local_path']==saved


def test_unknown_and_impossible_avoidance_stop_without_fallback_to_blocked_reference():
    p=PlanningManeuverPolicy();f=scene();f['occupancy']={};assert p.evaluate(f)['state']=='STOP';assert p.evaluate(scene(101))['state']=='STOP'
    p=PlanningManeuverPolicy();f=scene(tracks=[actor(5)])
    assert p.evaluate(f)['state']=='AVOIDANCE_CHECK'
    r=p.evaluate(scene(100.1,[actor(5)]));assert r['state']=='STOP' and not r['selected_points']


def test_return_permission_loss_or_track_loss_requires_terminal_stop():
    for kind in ['permission','track']:
        p=outgoing();f=scene(101,[actor(30)])
        if kind=='permission':f['evidence']['permissions']=f['evidence']['permissions'][:1]
        else:f['fusion']['tracks']=[]
        assert p.evaluate(f)['state']=='STOP'
        assert p.evaluate(scene(102,[actor(30)]))['state']=='STOP'

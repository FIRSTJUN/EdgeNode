"""Synthetic sequence tests, explicitly not real K-City maneuver validation."""
import copy
import json
import math
import numpy as np
import pytest
from edgenode_perception.lane_maneuver_shadow import LaneManeuverPolicy,connect,OriginSnapshot
from edgenode_perception.lane_maneuver_context import project_boundaries,LaneMapContext


from lane_maneuver_fixtures import polygon,center,actor,frame

def outgoing():
    p=LaneManeuverPolicy();assert p.evaluate(frame())['state']=='AVOIDANCE_CHECK'
    r=p.evaluate(frame(100.1));assert r['state']=='LANE_CHANGE_OUT',r['rejection_reasons']
    return p,r

def adjacent():
    p,r=outgoing()
    for now in [101.,101.1,101.2]:r=p.evaluate(frame(now,25,4.5))
    assert r['state']=='ADJACENT_LANE_FOLLOW',r
    return p,r


def test_full_sequence_and_immutable_original_local_path():
    p=LaneManeuverPolicy();clear=p.evaluate(frame(tracks=[]));assert clear['state']=='NORMAL'
    f=frame(100.1);original=copy.deepcopy(f['local_path']);first=p.evaluate(f);assert first['state']=='AVOIDANCE_CHECK' and first['stop_candidate']['target_speed_mps']==0
    f['local_path'][0][0]=999.;assert p.origin.local_points[0][0]==original[0][0]
    r=p.evaluate(frame(100.2));assert r['state']=='LANE_CHANGE_OUT'
    assert r['apf']['candidates'] and all(c['apf_side_cost'] is not None for c in r['candidates'].values())
    for now in [101.,101.1,101.2]:r=p.evaluate(frame(now,25,4.5))
    assert r['state']=='ADJACENT_LANE_FOLLOW'
    assert all(abs(pt[1]-4.5)<1e-6 for pt in r['selected_points'])
    assert r['origin_snapshot']['local_points']==tuple(map(tuple,original))
    r=p.evaluate(frame(102.,50,4.5));assert r['state']=='LANE_RETURN'
    assert abs(r['selected_points'][0][1]-4.5)<1e-6 and abs(r['selected_points'][-1][1])<1e-6
    for now in [103.,103.1,103.2]:r=p.evaluate(frame(now,80,0))
    assert r['state']=='NORMAL' and r['completed_origin_snapshot']['lane_id']=='A'
    assert r['selected_points'][0]==[80.,0.]
    assert not r['approved'] and not r['actuation_enabled'] and r['mode']=='SHADOW_ONLY'
    assert {e['to_state'] for e in r['events']} >= {'AVOIDANCE_CHECK','LANE_CHANGE_OUT','ADJACENT_LANE_FOLLOW','LANE_RETURN','NORMAL'}
    json.dumps(r,allow_nan=False)


@pytest.mark.parametrize('gate',['projection','context','fusion','occupancy','lane'])
def test_unverified_evidence_returns_unknown_safe_stop(gate):
    f=frame();f[gate]={};r=LaneManeuverPolicy().evaluate(f)
    assert r['state']=='UNKNOWN' and r['stop_candidate']['target_speed_mps']==0
    assert not r['selected_points'] and not r['shadow_feasible']


def test_permissions_never_inferred_from_topology():
    p=LaneManeuverPolicy();p.evaluate(frame());f=frame(100.1);f['evidence']['permissions']=[]
    r=p.evaluate(f);assert r['state']=='STOP'
    assert any('PERMISSION' in x for x in r['rejection_reasons'])


def test_wrong_way_or_unknown_adjacent_rejected():
    p=LaneManeuverPolicy();p.evaluate(frame());f=frame(100.1);f['context']['neighbors']['left'].update(status='UNKNOWN',reasons=['ADJACENT_DIRECTION_OR_DISTANCE'])
    r=p.evaluate(f);assert r['state']=='STOP' and any('DIRECTION' in x for x in r['rejection_reasons'])


def test_occupied_target_and_insufficient_coverage_rejected():
    for kind in ['occupied','coverage','prediction']:
        p=LaneManeuverPolicy();p.evaluate(frame());f=frame(100.1)
        if kind=='occupied':f['occupancy']['tracks']=[actor(20,4.5,id=99)]
        elif kind=='coverage':f['occupancy']['coverage_polygon_m']=polygon(-2,2)
        else:f['occupancy']['prediction_horizon_s']=1.
        r=p.evaluate(f);assert r['state']=='STOP' and not r['selected_points']


def test_no_return_from_repulsion_drop_or_missing_blocker():
    p,_=adjacent();f=frame(102,30,4.5)
    r=p.evaluate(f);assert r['state']=='ADJACENT_LANE_FOLLOW' and 'WAITING_FOR_REAR_CLEARANCE' in r['rejection_reasons']
    f=frame(102.1,50,4.5,tracks=[]);r=p.evaluate(f)
    assert r['state']=='UNKNOWN' and 'BLOCKER_DISAPPEARED_NOT_PASS_PROOF' in r['rejection_reasons']


def test_rear_not_center_must_clear_and_return_permission_rechecked():
    p,_=adjacent();r=p.evaluate(frame(102,38,4.5));assert r['state']=='ADJACENT_LANE_FOLLOW'
    f=frame(103,50,4.5);f['evidence']['permissions']=[f['evidence']['permissions'][0]]
    r=p.evaluate(f);assert r['state']=='ADJACENT_LANE_FOLLOW' and any('RETURN_REJECTED' in x for x in r['rejection_reasons'])


def test_moving_blocker_stops_and_stale_never_replays_selected_path():
    p,_=outgoing();f=frame(101);f['fusion']['tracks'][0]['pedestrian_risk']['motion']='MOVING'
    assert p.evaluate(f)['state']=='STOP'
    f=frame(102);f['stamps']['lane']=100.;r=p.evaluate(f)
    assert r['state']=='UNKNOWN' and not r['selected_points']


def test_route_change_and_clock_reset_invalidate_epoch():
    for change in ['route','clock']:
        p,_=outgoing();f=frame(99 if change=='clock' else 101)
        if change=='route':f['global_path'][-1][1]=1.
        r=p.evaluate(f);assert r['state']=='UNKNOWN'
        assert p.evaluate(frame(102))['state']=='UNKNOWN'


def test_repeated_pose_cannot_complete_lane_change():
    p,_=outgoing()
    for now in [101.,101.02,101.04]:
        f=frame(now,25,4.5);f['stamps']['odom']=101.
        r=p.evaluate(f)
    assert r['state']=='LANE_CHANGE_OUT'


def test_bad_connection_and_short_horizon_rejected():
    with pytest.raises(ValueError):connect(center(0),center(4.5),[0.,0.,1.])
    with pytest.raises(ValueError):connect(center(0)[:20],center(4.5),[0.,0.,0.])


def calibration(verified=False):
    return dict(schema=1,evidence='SYNTHETIC_CAMERA',verified=verified,valid_until_s=1000.,intrinsic=[[320.,0,320],[0,320,240],[0,0,1]],optical_from_camera=[[0,-1,0],[0,0,-1],[1,0,0]],base_from_camera=[[1,0,0,0],[0,1,0,0],[0,0,1,1],[0,0,0,1]],image_width=640,image_height=480,camera_frame='Camera-1',distortion=[0.,0.,0.])

def pixels():
    return dict(image_size=[640,480],image_frame_id='Camera-1',source_stamp_s=100.,fresh=True,**{side:dict(observed=True,points_px=[[x,y] for y in range(270,330,5)]) for side,x in [('left',250),('right',390)]})


def test_ground_projection_numeric_recovery_and_uncalibrated_separation():
    plane=dict(normal=[0,0,1],offset_m=0.,stamp_s=100.,verified=True,evidence='SYNTHETIC_PLANE')
    r=project_boundaries(pixels(),calibration(),plane,[0,0,0],100.)
    assert r['status']=='UNCALIBRATED' and not r['boundaries']['left']['map_points_m']
    r=project_boundaries(pixels(),calibration(True),plane,[10,20,0],100.)
    assert r['status']=='VERIFIED'
    p=r['boundaries']['left'];assert p['candidate_base_points_m'][0]==pytest.approx([320/30,70/30,0.])
    assert p['map_points_m'][0]==pytest.approx([10+320/30,20+70/30])
    bad=calibration(True);bad['intrinsic'][0][0]=0
    assert project_boundaries(pixels(),bad,plane,[0,0,0],100.)['status']=='UNCALIBRATED'
    assert project_boundaries(pixels(),calibration(True),plane,[0,0,0],101.)['status']=='UNCALIBRATED'


def test_map_context_requires_camera_alignment_and_reciprocal_neighbors(tmp_path):
    from edgenode_perception.lane_maneuver_context import LaneMapContext
    links=[dict(idx='A',from_node_idx='a',to_node_idx='b',points=[[0,0,0],[160,0,0]],left_lane_change_dst_link_idx='B'),dict(idx='B',from_node_idx='c',to_node_idx='d',points=[[0,4.5,0],[160,4.5,0]],right_lane_change_dst_link_idx='A')]
    (tmp_path/'link_set.json').write_text(json.dumps(links));(tmp_path/'global_info.json').write_text('{}')
    context=LaneMapContext(tmp_path)
    observation=lambda left,right:dict(status='VERIFIED',stamp_s=100.,boundaries={side:dict(map_points_m=[[x,y] for x in [5,6,7,8,9]]) for side,y in [('left',left),('right',right)]})
    projected=observation(2.2,-2.2);adjacent=observation(6.7,2.3)
    lane=dict(lane_status='CONFIRMED_PIXEL_PAIR',confidence=.8,adjacent_projections=dict(left=adjacent))
    evidence=dict(map_hash=context.map_hash,alignment_verified=True,evidence='SYNTHETIC',valid_until_s=200.,corridors={i:dict(verified=True,evidence='SYNTHETIC',frame_id='map',left_boundary_m=[[0,y1],[160,y1]],right_boundary_m=[[0,y0],[160,y0]]) for i,y0,y1 in [('A',-2.2,2.2),('B',2.3,6.7)]})
    r=context.resolve([1,0,0],lane,projected,evidence,100.)
    assert r['current_lane_id']=='A' and r['neighbors']['left']['status']=='VERIFIED'
    assert r['neighbors']['left']['permission']=='UNKNOWN'
    bad=copy.deepcopy(projected);bad['boundaries']['right']['map_points_m']=[[x,0] for x in [5,6,7,8,9]]
    assert context.resolve([1,0,0],lane,bad,evidence,100.)['status']=='UNKNOWN'
    assert context.resolve([1,0,0],lane,projected,{},100.)['current_lane_id'] is None
    context.matcher.links_by_id['B']['right_lane_change_dst_link_idx']='other'
    r=context.resolve([1,0,0],lane,projected,evidence,100.)
    assert r['neighbors']['left']['status']=='UNKNOWN'


def test_vehicle_model_and_wrong_map_epoch_block_candidates():
    for which in ['model','map']:
        f=frame()
        if which=='model':f['evidence']['vehicle_model']={}
        else:f['map_hash']='other'
        assert LaneManeuverPolicy().evaluate(f)['state']=='UNKNOWN'


def test_return_phase_survives_unknown_hold_without_new_outgoing_change():
    p,_=adjacent();assert p.evaluate(frame(102.,50,4.5))['state']=='LANE_RETURN'
    stale=frame(102.1,55,3.5);stale['projection']={}
    assert p.evaluate(stale)['state']=='UNKNOWN'
    r=p.evaluate(frame(102.2,80,0))
    assert r['state']=='LANE_RETURN'


def test_synthetic_curved_lane_change_uses_map_center_and_curvature_checks():
    f=frame();r=330.
    def curve(stations,offset=0.):
        t=np.asarray(stations)/r
        q=np.c_[r*np.sin(t),r*(1-np.cos(t))]
        return (q+offset*np.c_[-np.sin(t),np.cos(t)]).tolist()
    def corridor(low,high):return curve(range(-10,181),low)+curve(range(180,-11,-1),high)
    f['global_path']=curve(range(161));f['local_path']=f['global_path'][:61]
    f['context']['neighbors']['left']['center_path_m']=curve(range(161),4.5)
    f['fusion']['tracks'][0]['observed_map_xy_m']=curve([35])[0]
    road=corridor(-7,7);f['evidence']['road']['polygon_m']=road;f['occupancy']['coverage_polygon_m']=road
    f['evidence']['corridors']['A']['polygon_m']=corridor(-2.2,2.2)
    f['evidence']['corridors']['B']['polygon_m']=corridor(2.3,6.7)
    for permission in f['evidence']['permissions']:permission['region_polygon_m']=road
    p=LaneManeuverPolicy();assert p.evaluate(f)['state']=='AVOIDANCE_CHECK'
    f['now']+=.1
    for key in f['stamps']:f['stamps'][key]=f['now']
    result=p.evaluate(f)
    assert result['state']=='LANE_CHANGE_OUT',result['rejection_reasons']
    assert result['candidates']['left']['max_curvature_1pm']<.16


def test_short_sharp_connection_and_backward_progress_rejected():
    p=LaneManeuverPolicy();f=frame()
    q=connect(center(0),center(4.5),f['ego'],length=2)
    assert 'STEERING_LIMIT' in p.check_path(q,f,'A','B')['rejection_reasons']
    q=np.asarray([[float(x),0.] for x in range(20,-1,-1)])
    assert 'NO_FORWARD_PROGRESS' in p.check_path(q,f)['rejection_reasons']


def test_long_global_route_reuses_bounded_apf_preview():
    f=frame();f['global_path']=[[float(x),0.] for x in range(301)]
    p=LaneManeuverPolicy();assert p.evaluate(f)['state']=='AVOIDANCE_CHECK'
    f['now']+=.1
    for key in f['stamps']:f['stamps'][key]=f['now']
    assert p.evaluate(f)['state']=='LANE_CHANGE_OUT'


def test_nonfinite_expiry_confidence_and_prediction_do_not_unlock():
    for which in ['expiry','confidence','prediction']:
        f=frame()
        if which=='expiry':f['evidence']['valid_until_s']=float('nan')
        elif which=='confidence':f['lane']['confidence']=float('nan')
        else:f['occupancy']['prediction_horizon_s']=float('nan')
        p=LaneManeuverPolicy();r=p.evaluate(f)
        if r['state']=='AVOIDANCE_CHECK':r=p.evaluate(f)
        assert r['state'] in ('UNKNOWN','STOP') and not r['selected_points']


def test_both_sides_ranked_by_existing_repulsion_and_hold_target_id():
    f=frame();f['fusion']['tracks'][0]['observed_map_xy_m'][1]=.9
    f['context']['neighbors']['right']=dict(lane_id='C',status='VERIFIED',permission='EVIDENCED_REGION_REQUIRED',reasons=[],center_path_m=center(-4.5))
    f['evidence']['corridors']['C']=dict(verified=True,evidence='SYNTHETIC',frame_id='map',polygon_m=polygon(-6.7,-2.3))
    f['evidence']['permissions'].append(dict(from_lane='A',to_lane='C',verified=True,allowed=True,evidence='SYNTHETIC',valid_until_s=1e6,region_polygon_m=polygon()))
    p=LaneManeuverPolicy();p.evaluate(f);f['now']+=.1
    for key in f['stamps']:f['stamps'][key]=f['now']
    result=p.evaluate(f)
    assert result['state']=='LANE_CHANGE_OUT' and set(result['candidates'])=={'left','right'}
    assert result['target_lane_id']=='C'
    assert result['candidates']['right']['apf_side_cost']<result['candidates']['left']['apf_side_cost']


def test_extra_observed_boundaries_associate_adjacent_lane_without_inventing_edge():
    # The method operates on measured/projected candidates, never default width.
    context=object.__new__(LaneMapContext)
    ctx=dict(status='VERIFIED',neighbors=dict(left=dict(lane_id='B')))
    evidence=dict(corridors=dict(B=dict(verified=True,evidence='SYNTHETIC',frame_id='map',left_boundary_m=[[0,6.7],[20,6.7]],right_boundary_m=[[0,2.3],[20,2.3]])))
    candidates=[dict(candidate_id=i,map_points_m=[[x,y] for x in range(5,15)]) for i,y in enumerate([-2.2,2.3,6.7])]
    assert not context.associate_adjacent_candidates(ctx,candidates[:2],evidence,100.)
    result=context.associate_adjacent_candidates(ctx,candidates,evidence,100.)
    assert result['left']['status']=='VERIFIED'
    assert result['left']['boundaries']['left']['candidate_id']==2
    assert result['left']['boundaries']['right']['candidate_id']==1
    assert not context.associate_adjacent_candidates(dict(ctx,status='UNKNOWN'),candidates,evidence,100.)


def test_short_operating_local_path_is_preserved_with_global_lookahead():
    f=frame();f['local_path']=f['local_path'][:21]
    original=copy.deepcopy(f['local_path']);p=LaneManeuverPolicy()
    assert p.evaluate(f)['state']=='AVOIDANCE_CHECK'
    f['now']+=.1
    for key in f['stamps']:f['stamps'][key]=f['now']
    assert p.evaluate(f)['state']=='LANE_CHANGE_OUT'
    assert p.origin.local_points==tuple(map(tuple,original))
    bad=frame(101.);bad['local_path']=[[x,y+1] for x,y in bad['local_path']]
    assert 'LOCAL_GLOBAL_REFERENCE_MISMATCH' in LaneManeuverPolicy().evaluate(bad)['rejection_reasons']

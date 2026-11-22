import copy
import math
import numpy as np
import pytest
from edgenode_perception.person_fusion import (validate_calibration, validate_detections, ground_clusters,
    associate_clusters, relative_ttc, pedestrian_risk)
from edgenode_perception.pedestrian_logic import Track, Tracker


def calibration():
    return dict(schema=1, verified=False, evidence='synthetic test only', image_width=640, image_height=480,
                intrinsic=[[320, 0, 320], [0, 320, 240], [0, 0, 1]], camera_frame='Camera-1',
                optical_from_camera=[[0,-1,0],[0,0,-1],[1,0,0]], distortion=[0,0,0])


def payload():
    return dict(schema=1,status='OK',model_connected=True,source_stamp_ns=1,frame_id='Camera-1',
                image_size=[640,480],detections=[dict(class_id=0,class_name='person',box_xyxy=[300,200,340,280],confidence=.7)])


def test_model_detection_schema_and_confidence():
    assert validate_detections(payload())['detections'][0]['confidence'] == .7
    p = payload();p['detections'][0]['confidence']=float('nan')
    with pytest.raises(ValueError):validate_detections(p)
    p = payload();p['detections'][0]['box_xyxy']=[340,200,300,280]
    with pytest.raises(ValueError):validate_detections(p)


def test_empty_detection_is_valid_but_model_failure_is_not():
    p=payload();p.update(status='NO_DETECTIONS',detections=[])
    validate_detections(p)
    p['status']='MODEL_UNAVAILABLE'
    with pytest.raises(ValueError):validate_detections(p)


def test_invalid_calibration_never_accepted():
    c=calibration();validate_calibration(c)
    c['intrinsic'][0][0]=0
    with pytest.raises(ValueError):validate_calibration(c)
    c=calibration();c['optical_from_camera'][0][1]=1
    with pytest.raises(ValueError):validate_calibration(c)
    c=calibration();c['distortion']=[.1,0,0]
    with pytest.raises(ValueError):validate_calibration(c)


def test_projection_unique_and_ambiguous():
    c=calibration();k,o=validate_calibration(c);m=np.eye(4);m[:3,:3]=o
    objects=[dict(center=[10,0,0],size=[.5,.5,1.8])]
    matches,_=associate_clusters(objects,payload()['detections'],m,k)
    assert len(matches)==1
    assert not associate_clusters(objects*2,payload()['detections'],m,k)[0]
    assert not associate_clusters(objects,payload()['detections']*2,m,k)[0]
    objects[0]['center']=[-10,0,0]
    assert not associate_clusters(objects,payload()['detections'],m,k)[0]


def test_ground_plane_removal_and_person_cluster():
    road=np.array([[x,y,-.3] for x in np.linspace(3,29,80) for y in np.linspace(-8,8,40)])
    person=np.array([[10+x,y,-.1+z] for x in np.linspace(-.15,.15,4)
                     for y in np.linspace(-.2,.2,4) for z in np.linspace(0,1.6,14)])
    objects,report=ground_clusters(np.r_[road,person])
    assert report['status']=='PLANE_ESTIMATED' and len(objects)==1
    assert objects[0]['size'][2] > 1.3
    assert ground_clusters(np.zeros((4,3)))[1]['status']=='GROUND_UNKNOWN'


@pytest.mark.parametrize('position,velocity,expected', [((10,0),(-2,0),3.1),((10,0),(2,0),None),
    ((10,0),(0,0),None),((0,5),(0,-1),3.05),((0,0),(0,0),0.)])
def test_relative_speed_collision_ttc(position,velocity,expected):
    value=relative_ttc(position,velocity,1.)
    assert value == pytest.approx(expected) if expected is not None else value is None


def test_motion_and_unknown_gates():
    path=[(float(x),0.) for x in range(40)]
    t=Track(1,10.,0.,.35,10.,pedestrian=True,hits=3,uncertainty=.35)
    result=pedestrian_risk(t,(0,0),0,(5,0),0,path,10.,True)
    assert result['motion']=='STATIONARY' and result['ttc_s'] is not None
    t.vy=-1.
    assert pedestrian_risk(t,(0,0),0,(5,0),0,path,10.,True)['motion']=='MOVING'
    assert pedestrian_risk(t,(0,0),0,(5,0),0,path,10.,False)['status']=='UNKNOWN'
    assert pedestrian_risk(t,(0,0),0,(5,0),.2,path,10.,True)['status']=='UNKNOWN'


def test_track_dropout_retains_id_but_not_fresh_evidence():
    tracker=Tracker()
    t=tracker.update([(10,0,.35,True)],1.)[0]
    retained=tracker.update([],1.1)[0]
    assert retained.id==t.id and retained.seen==1.
    assert not tracker.update([],3.1)


def test_ttc_accounts_for_age_of_last_observation():
    path=[(float(x),0.) for x in range(40)]
    t=Track(1,10.,0.,.35,10.,vx=-1.,pedestrian=True,hits=3,uncertainty=.35)
    fresh=pedestrian_risk(t,(0,0),0,(0,0),0,path,10.,True)
    aged=pedestrian_risk(t,(0,0),0,(0,0),0,path,10.2,True)
    assert aged['ttc_s']==pytest.approx(fresh['ttc_s']-.2)


def test_window_velocity_rejects_jitter_and_keeps_moving_direction():
    from edgenode_perception.person_fusion import fit_velocity
    static=[(i*.1,10.+(.02 if i%2 else -.02),0.) for i in range(8)]
    result=fit_velocity(static)
    assert result['valid'] and math.hypot(*result['map_velocity_mps']) < .1
    moving=[(i*.1,10.+i*.1,2.-2*i*.1) for i in range(8)]
    result=fit_velocity(moving)
    assert result['valid'] and result['map_velocity_mps']==pytest.approx([1.,-2.])
    assert not fit_velocity(moving[:3])['valid']
    assert not fit_velocity([(0.,0.,0.),(.1,0.,0.),(.2,0.,0.),(.3,10.,0.)])['valid']

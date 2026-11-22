"""SYNTHETIC fixture data only. Never load as live evidence."""
def polygon(y0=-7,y1=7):return [[-10,y0],[180,y0],[180,y1],[-10,y1]]
def center(y):return [[float(x),float(y)] for x in range(161)]
def actor(x=35,y=0,motion='STATIONARY',id=1):
    return dict(id=id,pedestrian=True,observed_map_xy_m=[x,y],uncertainty_m=.1,radius_m=.35,
        map_velocity_mps=[0.,0.],uncertainty_growth_mps=.01,age_s=0.,measurement_valid=True,
        velocity_valid=True,distance_accuracy_validated=True,velocity_accuracy_validated=True,pedestrian_risk=dict(motion=motion))

def frame(now=100.,x=0,y=0,tracks=None):
    route=center(0);a=dict(verified=True,evidence='SYNTHETIC_ONLY',frame_id='map',polygon_m=polygon(-2.2,2.2));b=dict(verified=True,evidence='SYNTHETIC_ONLY',frame_id='map',polygon_m=polygon(2.3,6.7))
    e=dict(map_hash='synthetic',alignment_verified=True,evidence='SYNTHETIC_ONLY',valid_until_s=1e6,
        vehicle_model=dict(verified=True,evidence='SYNTHETIC_ONLY',half_length_m=2.9,half_width_m=1.4,wheelbase_m=2.84),
        road=dict(verified=True,evidence='SYNTHETIC_ONLY',frame_id='map',polygon_m=polygon()),corridors={'A':a,'B':b},
        permissions=[dict(from_lane=p,to_lane=q,verified=True,allowed=True,evidence='SYNTHETIC_ONLY',valid_until_s=1e6,region_polygon_m=polygon()) for p,q in [('A','B'),('B','A')]])
    n=dict(lane_id='B',status='VERIFIED',permission='EVIDENCED_REGION_REQUIRED',reasons=[],center_path_m=center(4.5))
    return dict(now=now,provenance='SYNTHETIC',frame_id='map',map_hash='synthetic',ego=[x,y,0.],speed_mps=2.,
        stamps={k:now for k in ['odom','local_path','global_path','lane','fusion','occupancy']},
        receive_fresh={k:True for k in ['odom','local_path','global_path','lane','fusion','occupancy']},
        global_path=route,local_path=route[int(x):int(x)+61],lane=dict(lane_status='CONFIRMED_PIXEL_PAIR',confidence=.8),
        projection=dict(status='VERIFIED'),context=dict(status='VERIFIED',current_lane_id='A' if y<2 else 'B',map_hash='synthetic',neighbors=dict(left=n)),
        fusion=dict(risk_valid=True,calibration_verified=True,tracks=[actor()] if tracks is None else tracks),
        occupancy=dict(verified=True,evidence='SYNTHETIC_ONLY',frame_id='map',map_hash='synthetic',coverage_polygon_m=polygon(),prediction_horizon_s=100.,tracks=[]),evidence=e)

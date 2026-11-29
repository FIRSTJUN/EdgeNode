from copy import deepcopy
import numpy as np
import pytest
from edgenode_dynamic_overtake.reported_time import reported_time_view,projected_moments
from edgenode_dynamic_overtake.kinematic_time import BASIS


def fixture(rate=.75,std=.04):
    return dict(ready=True,source_stamp_ns=1_000_000_000,
                kinematic_time=dict(basis=BASIS,last_source_ns=1_000_000_000,rate=rate,rate_std=std),
                tracks=[dict(id=1,center_xy=[20.,0.],velocity_xy_mps=[1.5,0.],
                             covariance=np.diag([.02,.02,.04,.04]).tolist(),
                             motion_sigma_mps=.2,heading_rad=0.,road_motion_conditioned=True)])


def old_moments(track,t,age):
    elapsed=t+age;H=np.array(((1.,0.,elapsed,0.),(0.,1.,0.,elapsed)))
    covariance=H@np.asarray(track['covariance'])@H.T
    covariance+=(elapsed**2/2)**2*np.diag([1.5**2,.15**2])
    return np.asarray(track['center_xy'])+elapsed*np.asarray(track['velocity_xy_mps']),covariance


def test_input_source_track_covariance_and_timestamps_remain_byte_value_exact():
    raw=fixture();original=deepcopy(raw);converted=reported_time_view(raw)
    assert raw==original
    assert converted['source_stamp_ns']==raw['source_stamp_ns']
    assert converted['tracks'][0]['velocity_xy_mps']==[2.,0.]
    assert converted['tracks'][0]['motion_sigma_mps']>.2
    assert converted['tracks'][0]['d_source_motion']['covariance']==raw['tracks'][0]['covariance']


def test_source_identity_sigma_survives_reported_time_warmup_inflation():
    raw=fixture(.75,.15);original=deepcopy(raw)
    track=reported_time_view(raw)['tracks'][0]

    assert raw==original and 'reported_motion_confidence' not in raw['tracks'][0]
    assert track['motion_sigma_mps']>.3
    assert track['d_source_motion']['motion_sigma_source_mps']==pytest.approx(.2)
    assert 'd_motion_sigma_basis' not in track


@pytest.mark.parametrize('sigma',[None,True,-.1,float('nan'),float('inf'),'bad'])
def test_invalid_source_identity_sigma_is_never_preserved(sigma):
    raw=fixture();raw['tracks'][0]['motion_sigma_mps']=sigma
    track=reported_time_view(raw)['tracks'][0]
    assert 'motion_sigma_source_mps' not in track['d_source_motion']


def test_relative_velocity_uses_actual_nested_source_pose_contract():
    raw=fixture();raw['ego_source_pose']=[[0.,0.,0.],1.]
    raw['kinematic_time']['reported_ego_speed_mps_at_source']=3.
    original=deepcopy(raw);converted=reported_time_view(raw)
    assert raw==original
    assert converted['tracks'][0]['relative_forward_mps']==pytest.approx(-1.)
    assert converted['tracks'][0]['relative_left_mps']==pytest.approx(0.)


@pytest.mark.parametrize('age',[0.,.1,.3,.6])
def test_current_projection_preserves_entire_original_source_age_uncertainty(age):
    raw=fixture();track=reported_time_view(raw)['tracks'][0]
    actual=projected_moments(track,0.,age,1.5,.15)
    expected=old_moments(raw['tracks'][0],0.,age)
    assert np.allclose(actual[0],expected[0],atol=1e-12)
    assert np.allclose(actual[1],expected[1],atol=1e-12)


@pytest.mark.parametrize('t',[0.,.5,1.,2.3])
def test_unit_rate_without_conversion_uncertainty_is_original_forecast(t):
    raw=fixture(1.,0.);track=reported_time_view(raw)['tracks'][0]
    actual=projected_moments(track,t,.3,1.5,.15)
    expected=old_moments(raw['tracks'][0],t,.3)
    assert np.allclose(actual[0],expected[0],atol=1e-12)
    assert np.allclose(actual[1],expected[1],atol=1e-12)


def test_conversion_uncertainty_increases_future_covariance_without_clipping():
    exact=reported_time_view(fixture(.75,0.))['tracks'][0]
    uncertain=reported_time_view(fixture(.75,.05))['tracks'][0]
    a=projected_moments(exact,2.,.3,1.5,.15)
    b=projected_moments(uncertain,2.,.3,1.5,.15)
    assert np.allclose(a[0],b[0]) and np.linalg.eigvalsh(b[1]-a[1]).min()>=-1e-12


def test_converted_position_uncertainty_never_narrows_original_ellipse():
    rng=np.random.default_rng(2026112185)
    for rate in (.5,.75,1.,1.2):
        for _ in range(20):
            raw=fixture(rate,.04);matrix=rng.normal(size=(4,4))
            raw['tracks'][0]['covariance']=(matrix@matrix.T).tolist()
            track=reported_time_view(raw)['tracks'][0]
            for t in (0.,.5,2.3):
                actual=projected_moments(track,t,.3,1.5,.15)[1]
                legacy=old_moments(raw['tracks'][0],t,.3)[1]
                assert np.linalg.eigvalsh(actual-legacy).min()>=-1e-10


@pytest.mark.parametrize('change',[dict(last_source_ns=2_000_000_000),dict(rate=0.),dict(rate=float('nan')),dict(rate_std=.16)])
def test_unpaired_or_invalid_time_evidence_cannot_create_reported_time_view(change):
    raw=fixture();raw['kinematic_time'].update(change)
    assert reported_time_view(raw)is None

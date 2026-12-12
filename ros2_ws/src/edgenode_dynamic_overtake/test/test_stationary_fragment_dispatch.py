import pytest
from shapely.geometry import Polygon

from edgenode_dynamic_overtake.planner import (
    stationary_fragment_partition,stationary_identity_snapshot,
    stationary_identity_continuity,stationary_body_envelopes,
    committed_static_traffic_envelope,committed_static_track_is_owned,
    DynamicPlanner)


def track(identity,motion,center,**extra):
    row=dict(id=identity,motion=motion,center_xy=center,observed_ns=100,
        lane={'link_id':'lane'},missed=False,usable=motion=='STATIC',frames=30,
        velocity_valid=motion=='STATIC',stationary_partial_view_hypothesis=motion=='STATIC',
        motion_sigma_mps=.1 if motion=='STATIC' else None,
        age_s=.1,speed_mps=0.,
        heading_rad=0.,vehicle_length_model_m=4.93,vehicle_width_model_m=2.12)
    row.update(extra)
    return row


def test_same_source_unknown_far_face_stays_with_stable_static_body():
    stable=track(1,'STATIC',(0.,0.))
    fragment=track(2,'UNKNOWN',(2.4,.1),usable=False,frames=1,
        velocity_valid=False,stationary_partial_view_hypothesis=False)
    result=stationary_fragment_partition([stable,fragment])
    assert result['stable_ids']==[1]
    assert result['shadowed_unknown']==[
        {'id':2,'owner_id':1,'source_ns':100,'lane':'lane'}]
    assert result['unresolved_unknown']==[]
    assert result['raw_obstacle_geometry_preserved'] is True


def test_separate_or_unstable_unknown_remains_motion_uncertainty():
    stable=track(1,'STATIC',(0.,0.))
    separate=track(2,'UNKNOWN',(3.0,.1),usable=False,frames=1,
        velocity_valid=False,stationary_partial_view_hypothesis=False)
    different_source=track(3,'UNKNOWN',(2.4,.1),usable=False,frames=1,
        observed_ns=101,velocity_valid=False,
        stationary_partial_view_hypothesis=False)
    result=stationary_fragment_partition([stable,separate,different_source])
    assert result['shadowed_unknown']==[]
    assert [row['id'] for row in result['unresolved_unknown']]==[2,3]


def test_moving_track_is_never_coalesced_with_static_vehicle():
    stable=track(1,'STATIC',(0.,0.))
    moving=track(2,'MOVING',(2.4,.1),usable=True,frames=30,
        velocity_valid=True,stationary_partial_view_hypothesis=False,
        motion_sigma_mps=.1)
    result=stationary_fragment_partition([stable,moving])
    assert result['shadowed_unknown']==result['unresolved_unknown']==[]
    assert result['stable_ids']==[1]


def test_short_missed_fragment_remains_owned_until_bounded_expiry():
    stable=track(1,'STATIC',(0.,0.),observed_ns=105)
    fragment=track(2,'UNKNOWN',(2.4,.1),usable=False,frames=6,
        observed_ns=100,missed=True,age_s=.8,speed_mps=.1,lane=None,
        velocity_valid=False,stationary_partial_view_hypothesis=False)
    result=stationary_fragment_partition([stable,fragment])
    assert result['shadowed_unknown'][0]['owner_id']==1
    expired=dict(fragment,age_s=1.21)
    result=stationary_fragment_partition([stable,expired])
    assert result['shadowed_unknown']==[]
    assert result['unresolved_unknown'][0]['id']==2


def test_phase_e_recent_missed_static_body_owns_only_immediate_new_surface():
    owner=track(1,'STATIC',(0.,0.),observed_ns=1_000_000_000,
        missed=True,age_s=.26,frames=245,
        stationary_support_tolerance_m=.6,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.48)
    surface=track(2,'UNKNOWN',(.34,-.67),observed_ns=1_230_000_000,
        usable=False,frames=2,age_s=.15,speed_mps=.225,
        velocity_valid=False,stationary_partial_view_hypothesis=False,
        motion_sigma_mps=None,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.65)
    default=stationary_fragment_partition([owner,surface])
    assert default['shadowed_unknown']==[]
    assert default['unresolved_unknown'][0]['id']==2
    bridged=stationary_fragment_partition([owner,surface],
        phase_e_fragment_bridge=True)
    assert bridged['recent_missed_static_owner_ids']==[1]
    assert bridged['shadowed_unknown']==[
        {'id':2,'owner_id':1,'source_ns':1_230_000_000,'lane':'lane'}]
    assert bridged['unresolved_unknown']==[]
    rejected=(dict(owner,age_s=.601),
        dict(owner,speed_mps=.301),dict(owner,motion_sigma_mps=.301))
    assert all(stationary_fragment_partition([row,surface],
        phase_e_fragment_bridge=True)['unresolved_unknown'] for row in rejected)
    late=dict(surface,observed_ns=1_600_000_001)
    assert stationary_fragment_partition([owner,late],
        phase_e_fragment_bridge=True)['unresolved_unknown']


def test_phase_e_keeps_bounded_eight_frame_surface_with_current_static_body():
    owner=track(1,'STATIC',(0.,0.),observed_ns=1_563_000_000,
        frames=276,stationary_support_tolerance_m=.6,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.48)
    surface=track(2,'UNKNOWN',(.31,.31),observed_ns=1_000_000_000,
        usable=False,missed=True,frames=7,age_s=.67,speed_mps=.451,
        velocity_valid=False,stationary_partial_view_hypothesis=False,
        motion_sigma_mps=.828,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.48)
    default=stationary_fragment_partition([owner,surface])
    assert default['shadowed_unknown']==[]
    assert default['unresolved_unknown'][0]['id']==2
    bridged=stationary_fragment_partition([owner,surface],
        phase_e_fragment_bridge=True)
    assert bridged['shadowed_unknown']==[
        {'id':2,'owner_id':1,'source_ns':1_000_000_000,'lane':'lane'}]
    assert bridged['unresolved_unknown']==[]
    rejected=(dict(surface,frames=9),dict(surface,speed_mps=3.001),
        dict(surface,center_xy=(4.2,0.)),
        dict(surface,observed_ns=362_999_999))
    assert all(stationary_fragment_partition([owner,row],
        phase_e_fragment_bridge=True)['unresolved_unknown'] for row in rejected)


def test_mature_static_component_can_survive_one_frame_unknown_demotion():
    stable=track(2,'STATIC',(.12,.11),frames=154)
    demoted=track(1,'UNKNOWN',(0.,0.),usable=False,frames=154,
        velocity_valid=False,stationary_partial_view_hypothesis=False,
        motion_sigma_mps=.11,speed_mps=.094)
    result=stationary_fragment_partition([demoted,stable])
    assert result['stable_ids']==[2]
    assert result['shadowed_unknown']==[
        {'id':1,'owner_id':2,'source_ns':100,'lane':'lane'}]
    assert result['unresolved_unknown']==[]


def test_mature_unknown_requires_overlap_and_stationary_uncertainty_bound():
    stable=track(2,'STATIC',(0.,0.),frames=154)
    separate=track(1,'UNKNOWN',(3.,0.),usable=False,frames=154,
        velocity_valid=False,stationary_partial_view_hypothesis=False,
        motion_sigma_mps=.11,speed_mps=.094)
    uncertain=track(3,'UNKNOWN',(.1,0.),usable=False,frames=154,
        velocity_valid=False,stationary_partial_view_hypothesis=False,
        motion_sigma_mps=.31,speed_mps=.094)
    missed=track(4,'UNKNOWN',(.1,0.),usable=False,frames=154,missed=True,
        velocity_valid=False,stationary_partial_view_hypothesis=False,
        motion_sigma_mps=.11,speed_mps=.094)
    result=stationary_fragment_partition([stable,separate,uncertain,missed])
    assert result['shadowed_unknown']==[]
    assert [row['id'] for row in result['unresolved_unknown']]==[1,3,4]


def test_fresh_surface_reacquisition_ignores_unproven_centroid_velocity_only():
    stable=track(1,'STATIC',(0.,0.))
    surface=track(2,'UNKNOWN',(.7,.1),usable=False,frames=2,speed_mps=1.8,
        velocity_valid=False,stationary_partial_view_hypothesis=False)
    result=stationary_fragment_partition([stable,surface])
    assert result['shadowed_unknown'][0]['owner_id']==1
    valid_velocity=dict(surface,velocity_valid=True)
    too_fast=dict(surface,speed_mps=3.01)
    result=stationary_fragment_partition([stable,valid_velocity,too_fast])
    assert result['shadowed_unknown']==[]
    assert [row['id'] for row in result['unresolved_unknown']]==[2,2]


def test_mature_static_id_has_bounded_unknown_continuity():
    stable=track(1,'STATIC',(0.,0.),frames=170,observed_ns=1_000_000_000,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.48)
    history={1:stationary_identity_snapshot(stable,'session')}
    unknown=track(1,'UNKNOWN',(.03,.01),usable=False,frames=173,
        observed_ns=1_200_000_000,age_s=.1,speed_mps=.19,
        motion_sigma_mps=.096,velocity_valid=False,
        stationary_partial_view_hypothesis=False,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.48)
    assert stationary_identity_continuity([unknown],history,'session')==[
        {'id':1,'last_static_source_ns':1_000_000_000,
         'unknown_source_ns':1_200_000_000,'grace_s':.2}]


def test_committed_static_body_owns_only_fresh_raw_footprints_it_covers():
    envelope=committed_static_traffic_envelope([
        ((-2.,-1.),(2.,-1.),(2.,1.),(-2.,1.))])
    inside=[(-1.9,-.8),(-.5,-.8),(1.9,-.8),(1.9,0.),
        (1.9,.8),(.5,.8),(-1.9,.8),(-1.9,0.)]
    moving=track(2,'MOVING',(0.,0.),usable=True,velocity_valid=True,
        observed_ns=1_000_000_000,age_s=.1,
        source_footprints_raw=[inside])
    assert committed_static_track_is_owned(moving,envelope,1_100_000_000)
    outside=[(x+1.,y) for x,y in inside]
    rejected=(dict(moving,source_footprints_raw=[outside]),
        dict(moving,source_footprints_raw=[]),
        dict(moving,observed_ns=499_999_999),dict(moving,age_s=.601))
    assert all(not committed_static_track_is_owned(
        row,envelope,1_100_000_000) for row in rejected)


def test_committed_static_alias_grace_expires_and_outside_geometry_revokes_now():
    envelope=committed_static_traffic_envelope([
        ((-2.,-1.),(2.,-1.),(2.,1.),(-2.,1.))])
    inside=[(-1.9,-.8),(-.5,-.8),(1.9,-.8),(1.9,0.),
        (1.9,.8),(.5,.8),(-1.9,.8),(-1.9,0.)]
    moving=track(2,'MOVING',(0.,0.),usable=True,velocity_valid=True,
        observed_ns=1_000_000_000,age_s=.1,
        source_footprints_raw=[inside])
    planner=DynamicPlanner.__new__(DynamicPlanner)
    planner.state='AVOID_ENTRY';planner.dynamic=None;planner.dynamic_debug={}
    planner._committed_static_traffic_envelope=envelope
    planner._committed_static_traffic_session='session'
    planner._committed_static_alias_sources={}
    value=dict(tracker_session_id='session',source_stamp_ns=1_100_000_000)
    assert planner._committed_static_owned_ids([moving],value)=={2}
    value['source_stamp_ns']=1_500_000_000
    assert planner._committed_static_owned_ids([],value)=={2}
    outside=dict(moving,observed_ns=1_500_000_000,age_s=0.,
        source_footprints_raw=[[(x+1.,y) for x,y in inside]])
    assert planner._committed_static_owned_ids([outside],value)==set()
    assert planner._committed_static_alias_sources=={}


def test_retained_static_alias_requires_same_session_fresh_covered_shape():
    envelope=committed_static_traffic_envelope([
        ((-2.,-1.),(2.,-1.),(2.,1.),(-2.,1.))])
    inside=[(-1.9,-.8),(-.5,-.8),(1.9,-.8),(1.9,0.),
        (1.9,.8),(.5,.8),(-1.9,.8),(-1.9,0.)]
    planner=DynamicPlanner.__new__(DynamicPlanner)
    planner.state='AVOID_ENTRY';planner.dynamic=None
    planner._committed_static_traffic_envelope=envelope
    planner._committed_static_traffic_session='session'
    record=dict(motion='UNKNOWN',observed_ns=1_000_000_000,
        shape=Polygon(inside))
    value=dict(tracker_session_id='session',source_stamp_ns=1_100_000_000)
    assert planner._committed_static_retained_owned_ids(
        [(('session',2),record)],value)=={2}
    stale=dict(value,source_stamp_ns=1_600_000_001)
    outside=dict(record,shape=Polygon([(x+1.,y) for x,y in inside]))
    assert not planner._committed_static_retained_owned_ids(
        [(('session',2),record)],stale)
    assert not planner._committed_static_retained_owned_ids(
        [(('session',2),outside)],value)
    assert not planner._committed_static_retained_owned_ids(
        [(('other',2),record)],value)


def test_expired_missed_unknown_inside_committed_body_is_not_revalidated():
    envelope=committed_static_traffic_envelope([
        ((-2.,-1.),(2.,-1.),(2.,1.),(-2.,1.))])
    inside=[(-.4,-.2),(-.2,-.2),(.4,-.2),(.4,0.),
        (.4,.2),(.2,.2),(-.4,.2),(-.4,0.)]
    planner=DynamicPlanner.__new__(DynamicPlanner)
    planner.state='AVOID_ENTRY';planner.dynamic=None
    planner._committed_static_traffic_envelope=envelope
    planner._committed_static_traffic_session='session'
    stale=track(2,'UNKNOWN',(0.,0.),usable=False,missed=True,
        velocity_valid=False,age_s=.892,observed_ns=100,
        source_footprints_raw=[inside])
    value=dict(tracker_session_id='session',source_stamp_ns=1_000_000_000)
    assert planner._committed_static_stale_unknown_ids([stale],value)=={2}
    outside=dict(stale,source_footprints_raw=[[(x+3.,y) for x,y in inside]])
    rejected=(dict(stale,age_s=.6),dict(stale,age_s=1.201),
        dict(stale,motion='MOVING'),dict(stale,missed=False),
        dict(stale,velocity_valid=True),outside)
    assert all(not planner._committed_static_stale_unknown_ids(
        [row],value) for row in rejected)
    assert stale['source_footprints_raw']==[inside]


def test_static_id_continuity_never_hides_motion_expiry_or_geometry_change():
    stable=track(1,'STATIC',(0.,0.),frames=170,observed_ns=1_000_000_000,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.48)
    history={1:stationary_identity_snapshot(stable,'session')}
    base=track(1,'UNKNOWN',(.03,.01),usable=False,frames=173,
        observed_ns=1_200_000_000,age_s=.1,speed_mps=.19,
        motion_sigma_mps=.096,velocity_valid=False,
        stationary_partial_view_hypothesis=False,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.48)
    rejected=[dict(base,speed_mps=.31),dict(base,missed=True),
        dict(base,observed_ns=1_600_000_001),dict(base,center_xy=(4.3,0.)),
        dict(base,motion='MOVING',velocity_valid=True)]
    assert all(not stationary_identity_continuity([row],history,'session')
        for row in rejected)
    assert not stationary_identity_continuity([base],history,'other-session')


def test_phase_e_bridges_only_one_partial_view_centroid_jitter_frame():
    stable=track(1,'STATIC',(0.,0.),frames=259,observed_ns=1_000_000_000,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.48)
    history={1:stationary_identity_snapshot(stable,'session')}
    jitter=track(1,'UNKNOWN',(.06,-.47),usable=False,frames=260,
        observed_ns=1_138_000_000,age_s=.21,speed_mps=.324,
        motion_sigma_mps=.105,velocity_valid=False,
        stationary_partial_view_hypothesis=True,
        stationary_support_tolerance_m=.6,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.61)
    assert stationary_identity_continuity([jitter],history,'session')==[]
    assert stationary_identity_continuity([jitter],history,'session',
        phase_e_partial_view_bridge=True)==[
            {'id':1,'last_static_source_ns':1_000_000_000,
             'unknown_source_ns':1_138_000_000,'grace_s':.138,
             'uncertainty_basis':'RECENT_STATIC_ACTIVE_FIXED_BODY_CENTROID_JITTER'}]
    rejected=(dict(jitter,speed_mps=.351),dict(jitter,motion_sigma_mps=.151),
        dict(jitter,observed_ns=1_200_000_001),
        dict(jitter,stationary_partial_view_hypothesis=False),
        dict(jitter,stationary_support_tolerance_m=None))
    assert all(not stationary_identity_continuity([row],history,'session',
        phase_e_partial_view_bridge=True) for row in rejected)


def test_active_stationary_hypothesis_owns_mature_unknown_without_peer_track():
    anchored=track(1,'UNKNOWN',(0.,0.),usable=False,frames=173,
        age_s=.1,speed_mps=.19,motion_sigma_mps=.096,velocity_valid=False,
        stationary_partial_view_hypothesis=True,
        stationary_support_tolerance_m=.6,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.48)
    result=stationary_fragment_partition([anchored])
    assert result['stationary_hypothesis_ids']==[1]
    assert result['shadowed_unknown']==[
        {'id':1,'owner_id':1,'source_ns':100,'lane':'lane'}]
    assert result['unresolved_unknown']==[]


def test_stationary_hypothesis_loss_or_motion_bound_restores_uncertainty():
    base=track(1,'UNKNOWN',(0.,0.),usable=False,frames=173,
        age_s=.1,speed_mps=.19,motion_sigma_mps=.096,velocity_valid=False,
        stationary_partial_view_hypothesis=True,
        stationary_support_tolerance_m=.6,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.48)
    for changed in (dict(base,stationary_partial_view_hypothesis=False),
                    dict(base,speed_mps=.301),dict(base,motion_sigma_mps=.301),
                    dict(base,missed=True)):
        result=stationary_fragment_partition([changed])
        assert result['stationary_hypothesis_ids']==[]
        assert result['unresolved_unknown'][0]['id']==1


def test_recent_static_active_body_bridges_only_partial_axis_sigma_gap():
    stable=track(1,'STATIC',(0.,0.),frames=239,observed_ns=1_000_000_000,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.48)
    history={1:stationary_identity_snapshot(stable,'session')}
    gap=track(1,'UNKNOWN',(.02,.01),usable=False,frames=240,
        observed_ns=1_100_000_000,age_s=.15,speed_mps=.097,
        motion_sigma_mps=None,velocity_valid=False,
        stationary_partial_view_hypothesis=True,
        stationary_support_tolerance_m=.6,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.48)
    assert stationary_identity_continuity([gap],history,'session')==[
        {'id':1,'last_static_source_ns':1_000_000_000,
         'unknown_source_ns':1_100_000_000,'grace_s':.1,
         'uncertainty_basis':'RECENT_STATIC_ACTIVE_FIXED_BODY_PARTIAL_AXIS'}]
    rejected=(dict(gap,stationary_partial_view_hypothesis=False),
        dict(gap,stationary_support_tolerance_m=None),
        dict(gap,speed_mps=.301),dict(gap,missed=True),
        dict(gap,observed_ns=1_600_000_001))
    assert all(not stationary_identity_continuity([row],history,'session')
        for row in rejected)


def test_phase_e_partial_axis_bridge_covers_one_skipped_static_source_only():
    stable=track(1,'STATIC',(0.,0.),frames=199,observed_ns=1_000_000_000,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.48)
    history={1:stationary_identity_snapshot(stable,'session')}
    gap=track(1,'UNKNOWN',(.1,.1),usable=False,frames=205,
        observed_ns=1_695_000_000,age_s=.14,speed_mps=.22,
        motion_sigma_mps=None,velocity_valid=False,
        stationary_partial_view_hypothesis=True,
        stationary_support_tolerance_m=.6,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.48)
    assert stationary_identity_continuity([gap],history,'session')==[]
    assert stationary_identity_continuity([gap],history,'session',
        phase_e_partial_view_bridge=True)[0]['uncertainty_basis']==(
            'RECENT_STATIC_ACTIVE_FIXED_BODY_PARTIAL_AXIS')
    expired=dict(gap,observed_ns=1_800_000_001)
    assert stationary_identity_continuity([expired],history,'session',
        phase_e_partial_view_bridge=True)==[]


def test_phase_e_static_body_envelope_reserves_full_partial_view_support():
    bus=track(1,'STATIC',(10.,20.),heading_rad=0.,
        stationary_support_tolerance_m=.6,
        vehicle_length_model_m=7.75,vehicle_width_model_m=3.48)
    rows=stationary_body_envelopes([bus],{1})
    assert len(rows)==1 and rows[0]['id']==1
    polygon=rows[0]['polygon']
    assert max(x for x,y in polygon)-min(x for x,y in polygon)==pytest.approx(8.95)
    assert max(y for x,y in polygon)-min(y for x,y in polygon)==pytest.approx(4.68)
    assert rows[0]['support_tolerance_m']==.6


def test_body_envelope_requires_admitted_active_hypothesis_and_keeps_raw_separate():
    base=track(1,'STATIC',(0.,0.),stationary_support_tolerance_m=.6)
    assert stationary_body_envelopes([base],set())==[]
    assert stationary_body_envelopes(
        [dict(base,stationary_partial_view_hypothesis=False)],{1})==[]
    assert stationary_body_envelopes(
        [dict(base,stationary_support_tolerance_m=.61)],{1})==[]
    raw=((-.1,-.1),(.1,-.1),(.1,.1),(-.1,.1))
    envelope=stationary_body_envelopes([base],{1})[0]['polygon']
    assert raw not in (envelope,) and raw==((-.1,-.1),(.1,-.1),(.1,.1),(-.1,.1))

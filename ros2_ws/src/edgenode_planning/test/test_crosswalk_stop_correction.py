import json
import math
import pytest
from edgenode_planning.crosswalk_stop_correction import CrosswalkStopCorrection,CrosswalkCorrectionConfig
from edgenode_planning.traffic_light_gate import TrafficLightGate
from test_route_stopline_fallback import config,sample,ROUTE,WAYPOINTS


def status(now,distance=14.,detected=True,stable=True):
    return dict(schema=1,source_stamp_ns=now,detected=detected,stable=stable,distance_m=distance,
        score=.9,source_topic='/camera/image/compressed',frame_id='Camera-1',image_size=[640,480],
        distance_method='NOMINAL_GROUND_PLANE_APPROX')


def corrector():
    c=CrosswalkStopCorrection();c.config=CrosswalkCorrectionConfig(enabled=True);return c


def apply(c,now=1_000_000_000,**kwargs):
    return c.apply(now=now,state=kwargs.get('state','RED'),red_confirmed=kwargs.get('confirmed',True),
        reference_distance=kwargs.get('reference',15.),front_offset=0.,buffer=5.)


def test_stable_red_uses_consistent_earlier_target_with_existing_buffer():
    c=corrector();c.observe(status(1_000_000_000),1_000_000_000);r=apply(c)
    assert r['stop_distance_source']=='CROSSWALK_CORRECTED'
    assert r['mgeo_stopline_distance']==15 and r['mgeo_stop_distance']==10
    assert r['crosswalk_distance']==14 and r['final_stop_distance']==9


@pytest.mark.parametrize('payload',[None,dict(detected=False),dict(stable=False),dict(distance_m=2.),dict(distance_m=math.nan),dict(distance_m=-1.),dict(distance_m=16.),dict(score=.1),dict(frame_id='other')])
def test_missing_invalid_unstable_inconsistent_or_later_camera_preserves_mgeo(payload):
    c=corrector()
    if payload is not None:
        p=status(1_000_000_000);p.update(payload);c.observe(p,1_000_000_000)
    r=apply(c);assert r['stop_distance_source']=='MGEO_FALLBACK' and r['final_stop_distance']==10.
    json.dumps(r,allow_nan=False)


@pytest.mark.parametrize('state',['GREEN','YELLOW','UNKNOWN'])
def test_non_red_cannot_use_camera_correction(state):
    c=corrector();c.observe(status(1_000_000_000),1_000_000_000)
    assert apply(c,state=state)['stop_distance_source']=='MGEO_FALLBACK'


def test_unconfirmed_red_far_line_stale_status_and_unpaired_scalar_topics_fall_back():
    c=corrector();c.observe(status(1_000_000_000),1_000_000_000)
    assert apply(c,confirmed=False)['stop_distance_source']=='MGEO_FALLBACK'
    assert apply(c,reference=50.)['stop_distance_source']=='MGEO_FALLBACK'
    assert apply(c,now=2_000_000_000)['stop_distance_source']=='MGEO_FALLBACK'
    c=corrector();c.observe_detected(True,1_000_000_000);c.observe_distance(14.,1_000_000_000)
    assert apply(c)['stop_distance_source']=='MGEO_FALLBACK'


def gate_tick(g,now,color='red',progress=85.,crosswalk=True):
    if crosswalk:g.crosswalk.observe(status(now),now)
    g.observe_detector(sample(now,color),now)
    return g.decision(True,ROUTE,progress,0.,now,route_node_ids=WAYPOINTS)


def test_gate_red_camera_correction_then_green_release_no_camera_stop():
    g=TrafficLightGate(config());g.crosswalk.config.enabled=True
    for i in range(3):
        r=gate_tick(g,1_000_000_000+i*150_000_000)
        if i<2:assert r['stop_distance_source']=='MGEO_FALLBACK'
    assert r['stop_requested'] and r['stop_distance_source']=='CROSSWALK_CORRECTED'
    assert r['final_stop_distance']==9.
    for i in range(3):r=gate_tick(g,1_450_000_000+i*150_000_000,'green')
    assert not r['stop_requested'] and r['speed_cap_kmh'] is None
    assert r['stop_distance_source']=='MGEO_FALLBACK'


def test_crosswalkless_stopline_keeps_original_mgeo_stop_exactly():
    g=TrafficLightGate(config());g.crosswalk.config.enabled=True
    for i in range(3):r=gate_tick(g,1_000_000_000+i*150_000_000,progress=95.,crosswalk=False)
    assert r['hold'] and r['speed_cap_kmh']==0.
    assert r['stop_distance_source']=='MGEO_FALLBACK' and r['final_stop_distance']==0.


def test_already_passed_stopline_cannot_stop_for_crosswalk():
    g=TrafficLightGate(config());g.crosswalk.config.enabled=True
    r=gate_tick(g,1_000_000_000,progress=101.)
    assert not r['stop_requested'] and r['final_stop_distance'] is None

"""Protect scene ownership and mixed static/moving post-run classification."""
import copy
import sys
from pathlib import Path

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from s4_d_actor_identity import resolve_spawned_actor
from s4_d_tracking_analysis import stationary_actor_expectations


def actor(name):
    return dict(id=dict(value=name),object_type='OBJECT_TYPE_VEHICLE')


def state(name):
    return dict(actor_info=actor(name),transform=dict(location=dict(x=10.,y=20.)),velocity={})


def test_pooled_actual_id_is_required_for_audit_and_cleanup():
    requested=actor('requested');actual=state('pooled')
    resolved,proof=resolve_spawned_actor(requested,dict(states=[state('Ego'),actual]),{'Ego'},actual['transform'])
    assert resolved==actor('pooled') and proof['pooled_identity_reused']
    assert proof['requested']==requested and proof['actual_state']==actual


@pytest.mark.parametrize('fault',['missing','two','original_only','wrong_placement','moving','not_vehicle'])
def test_ambiguous_or_invalid_actor_cannot_admit_scene(fault):
    actual=state('new');states=[actual]
    if fault=='missing':states=[]
    elif fault=='two':states.append(state('other'))
    elif fault=='original_only':states=[state('Ego')]
    elif fault=='wrong_placement':actual['transform']['location']['x']=20.
    elif fault=='moving':actual['velocity']={'x':.2}
    elif fault=='not_vehicle':actual['actor_info']['object_type']='OBJECT_TYPE_OBSTACLE'
    with pytest.raises(RuntimeError):
        resolve_spawned_actor(actor('new'),dict(states=states),{'Ego'},dict(location=dict(x=10.,y=20.)))


def test_moving_lead_and_uncommanded_static_blocker_have_separate_expectations():
    summary=dict(obstacle_state=state('lead'),additional_obstacles=[dict(state=state('blocker'))],trial_spec=dict(stationary_npc=False))
    assert stationary_actor_expectations(summary)=={'lead':False,'blocker':True}
    moving=copy.deepcopy(summary);moving['trial_spec']['additional_motion_kmh']=[10.]
    assert stationary_actor_expectations(moving)=={'lead':False,'blocker':False}
    stopped=copy.deepcopy(summary);stopped['trial_spec']['stationary_npc']=True
    assert stationary_actor_expectations(stopped)=={'lead':True,'blocker':True}

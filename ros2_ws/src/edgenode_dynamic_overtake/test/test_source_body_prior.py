import copy
import json
from pathlib import Path

import pytest
from shapely.geometry import Polygon

from edgenode_dynamic_overtake.ancillary_surfaces import add_source_body_parts
from edgenode_dynamic_overtake.source_body_prior import observed_body_priors
from edgenode_dynamic_overtake.traffic import rectangle


def actual():
    return json.loads((Path(__file__).parent/'data/d100-r9-source-fragment.json').read_text())['rows']


@pytest.mark.parametrize('row,offset', ((0,248),(1,224)))
def test_actual_r9_fragment_uses_same_source_observed_body_without_expansion(row,offset):
    value=actual()[row]['value'];before=copy.deepcopy(value)
    track=value['tracks'][0];piece=value['observation_scene']['points'][offset:offset+8]
    filtered=Polygon(rectangle(track['center_xy'],track['heading_rad'],
        track['vehicle_length_model_m'],track['vehicle_width_model_m']))
    assert not filtered.covers(Polygon(piece))
    assert all(piece!=p for p in track['source_footprints_raw'])
    legacy=copy.deepcopy(value);legacy.pop('observation_models')
    add_source_body_parts(legacy)
    assert all(piece!=p for p in legacy['tracks'][0]['source_footprints_raw'])
    add_source_body_parts(value)
    assert piece in track['source_footprints_raw']
    proof=next(p['observed_body_prior'] for p in track['source_body_part_evidence']
        if p['scene_point_offset']==offset)
    assert proof['source_ns']==value['source_stamp_ns'] and proof['prior_expansion_m']==0.
    assert proof['all_current_raw_support_contained'] and proof['observed_position_axes']==2
    assert value['observation_scene']==before['observation_scene']
    assert {k:v for k,v in track.items() if k not in
        ('source_footprints_raw','base_source_footprints_raw','source_body_part_evidence')}=={
        k:v for k,v in before['tracks'][0].items() if k not in
        ('source_footprints_raw','base_source_footprints_raw','source_body_part_evidence')}


@pytest.mark.parametrize('change', (
    {'observed_position_axes':1}, {'unobserved_position_intervals':1},
    {'raw_support_owner':999}, {'width_prior_m':2.13},
    {'stationary_hypothesis':True}, {'fitted_center_xy':[0.,0.]},
))
def test_partial_unowned_expanded_or_unsupported_prior_never_grants_ownership(change):
    value=actual()[0]['value']
    value['observation_models']=[dict(value['observation_models'][0],**change)]
    assert observed_body_priors(value,value['tracks'][0])==[]


@pytest.mark.parametrize('change', (
    {'missed':True}, {'usable':False}, {'motion':'UNKNOWN'},
    {'observed_ns':1}, {'state_source_ns':1}, {'road_motion_conditioned':False},
))
def test_stale_or_uncertain_track_never_uses_an_observed_prior(change):
    value=actual()[0]['value'];value['tracks'][0].update(change)
    assert observed_body_priors(value,value['tracks'][0])==[]

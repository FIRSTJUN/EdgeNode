import itertools
import numpy as np
import pytest
from edgenode_perception.near_return_diagnostics import saved_collider_membership

CUBE=np.array(list(itertools.product((-1.,1.),repeat=3)))
PART=dict(name='saved-part',saved_enabled=True,trigger=False,saved_convex=True)


def test_part_union_preserves_gap_between_colliders_and_external_points():
    vertices=np.vstack((CUBE+[-2.,0.,0.],CUBE+[2.,0.,0.]))
    r=saved_collider_membership([[-2.,0.,0.],[0.,0.,0.],[2.,0.,0.],[4.,0.,0.]],
        vertices,[0,8,16],[PART,dict(PART,name='right')])
    assert r['inside_saved_convex_union']==2
    assert r['outside_saved_convex_union']==2
    assert not r['runtime_verified'] and not r['filter_change_allowed']


@pytest.mark.parametrize('change',[dict(trigger=True),dict(saved_enabled=False),dict(saved_convex=False)])
def test_trigger_disabled_and_nonconvex_parts_do_not_confirm_body_membership(change):
    r=saved_collider_membership([[0.,0.,0.]],CUBE,[0,8],[dict(PART,**change)])
    assert r['inside_saved_convex_union']==0
    assert not r['self_reflection_confirmed']


def test_frame_hypothesis_changes_geometry_but_never_runtime_verification():
    r=saved_collider_membership([[3.,0.,0.]],CUBE,[0,8],[PART],offset=[3.,0.,0.])
    assert r['inside_saved_convex_union']==1
    assert not r['filter_change_allowed']


def test_invalid_offsets_are_rejected():
    with pytest.raises(ValueError):saved_collider_membership([[0.,0.,0.]],CUBE,[0,9],[PART])

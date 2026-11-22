import json,math
from edgenode_control.tracking_diagnostics import path_summary


def test_path_summary_distinguishes_spacing_corner_and_duplicate_geometry():
    points=[[0.,0.,0.],[1.,0.,0.],[1.,0.,0.],[1.,2.,0.]]
    result=path_summary(points)
    assert result['duplicate_segments']==1
    assert result['max_spacing_m']==2
    assert result['max_heading_step_deg']==90
    assert points[-1]==[1.,2.,0.]
    bad=path_summary([[0.,0.,0.],[math.nan,1.,0.]])
    assert bad['finite_geometry'] is False
    json.dumps(bad,allow_nan=False)

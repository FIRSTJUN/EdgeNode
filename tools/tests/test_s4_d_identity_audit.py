import sys
from pathlib import Path
from shapely.geometry import Polygon
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from s4_d_identity_audit import owned_observed_tracks


def track(identifier,x,motion='MOVING',missed=False,source=1_000_000_000):
    return dict(id=identifier,center_xy=(x,0.),motion=motion,missed=missed,observed_ns=source,
        source_footprints_raw=[[(19.,-.5),(21.,-.5),(21.,.5),(19.,.5)]])


def test_unknown_duplicate_raw_vehicle_identity_is_detected_even_with_one_dominant_moving_id():
    shape=Polygon([(18.,-1.),(22.,-1.),(22.,1.),(18.,1.)])
    result=owned_observed_tracks([track(1,20.),track(2,22.7,'UNKNOWN')],1_000_000_000,shape,(20.,0.))
    assert [row[0]['id']for row in result]==[1,2]


def test_old_or_missed_or_spatially_separate_track_is_not_a_current_duplicate():
    shape=Polygon([(18.,-1.),(22.,-1.),(22.,1.),(18.,1.)])
    result=owned_observed_tracks([track(1,20.),track(2,20.,source=900_000_000),track(3,20.,missed=True),track(4,30.)],1_000_000_000,shape,(20.,0.))
    assert [row[0]['id']for row in result]==[1]

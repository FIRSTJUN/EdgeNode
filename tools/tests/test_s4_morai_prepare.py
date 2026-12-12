from s4_morai_prepare import active_mission_matches


FULL=[(float(index),0.,0.) for index in range(6)]


def test_raw_saved_mission_still_matches_exactly():
    assert active_mission_matches(FULL,FULL,FULL)


def test_certified_interior_corrections_keep_route_identity_by_waypoints():
    corrected=[FULL[0],(.5,.2,0.),FULL[2],(3.,-.2,0.),FULL[4],FULL[5]]
    assert active_mission_matches(FULL,FULL,corrected,(FULL[2],FULL[4],FULL[5]))


def test_missing_or_reordered_waypoint_cannot_authorize_motion():
    missing=[FULL[0],FULL[4],FULL[5]]
    reordered=[FULL[0],FULL[4],FULL[2],FULL[5]]
    required=(FULL[2],FULL[4],FULL[5])
    assert not active_mission_matches(FULL,FULL,missing,required)
    assert not active_mission_matches(FULL,FULL,reordered,required)


def test_corrected_path_must_keep_an_allowed_prefix_start_and_final_goal():
    required=(FULL[4],FULL[5])
    assert active_mission_matches(FULL,FULL[2:],FULL[1:],required)
    assert not active_mission_matches(FULL,FULL[2:],[(9.,0.,0.),*FULL[4:]],required)
    assert not active_mission_matches(FULL,FULL[2:],[FULL[1],FULL[4]],required)

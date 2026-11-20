import sys
from pathlib import Path
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from s4_d_transport_profiles import expected_profile


def test_only_explicit_original_fallback_receiver_gets_the_diverse_profile():
    main='/workspace/config/s4_d/dds_shm64m_udp208k.xml';fallback='/workspace/config/s4_d/dds_udp_only_208k.xml'
    assert expected_profile(['/usr/bin/python3','/install/D/rear_original_fallback_node'],main,fallback)==fallback
    for role in ['rear_raw_transport_node','three_view_cloud_coordinator_node','dynamic_planning_node','guarded_control_node']:
        assert expected_profile(['/install/D/'+role],main,fallback)==main


def test_unspecified_diversity_preserves_original_profile_and_undeclared_primary_is_rejected():
    assert expected_profile(['/install/D/rear_original_fallback_node'],'original.xml')=='original.xml'
    assert expected_profile(['/install/D/dynamic_planning_node'],None) is None
    with pytest.raises(ValueError):expected_profile(['/install/D/rear_original_fallback_node'],None,'fallback.xml')

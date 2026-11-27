"""D-only runtime reductions preserve completed provenance and stop safety."""
import hashlib
import json


def test_frozen_provenance_reads_once_and_returns_defensive_manifest_copy():
    from edgenode_dynamic_overtake.completed_provenance_cache import (
        freeze_provenance)

    source={'/completed/a.py':'1'*64,'/completed/b.py':'2'*64}
    expected=hashlib.sha256(json.dumps(source,sort_keys=True).encode()).hexdigest()
    class Provenance:
        manifest_calls=0
        identity_calls=0
        def manifest(self):
            self.manifest_calls+=1
            return dict(source)
        def implementation_sha256(self):
            self.identity_calls+=1
            return expected
    provenance=Provenance();frozen=freeze_provenance(provenance,'test')
    assert (provenance.manifest_calls,provenance.identity_calls)==(1,1)
    assert frozen.implementation_sha256()==expected
    first=frozen.manifest();first['/completed/a.py']='0'*64
    assert frozen.manifest()==source
    assert (provenance.manifest_calls,provenance.identity_calls)==(1,1)


def test_d_process_cache_serves_a_b_c_without_reopening_completed_sources(
        monkeypatch):
    import edgenode_normal_experiment.provenance as a_provenance
    import edgenode_normal_experiment.normal_safety as a_safety
    import edgenode_static20_experiment.provenance as b_provenance
    import edgenode_static20_experiment.static20_planner as b_planner
    import edgenode_static20_experiment.static20_node as b_node
    import edgenode_dynamic_tracking.provenance as c_provenance
    import edgenode_dynamic_tracking.node as c_node
    from edgenode_dynamic_overtake.completed_provenance_cache import (
        install_completed_planning_provenance_cache,
        install_completed_tracking_provenance_cache)

    phase_a,phase_b=install_completed_planning_provenance_cache()
    phase_c=install_completed_tracking_provenance_cache()
    def unexpected_source_read():
        raise AssertionError('completed source provenance was reopened')
    for module in (a_provenance,b_provenance,c_provenance):
        monkeypatch.setattr(module,'manifest',unexpected_source_read)
        monkeypatch.setattr(module,'implementation_sha256',unexpected_source_read)
    for _ in range(20):
        assert a_safety.implementation_sha256()==phase_a.sha256
        assert b_planner.implementation_sha256()==phase_b.sha256
        assert b_node.a_sha()==phase_a.sha256
        assert b_node.implementation_sha256()==phase_b.sha256
        assert b_node.manifest()==phase_b.manifest()
        assert c_node.implementation_sha256()==phase_c.sha256
        assert c_node.manifest()==phase_c.manifest()

"""Permanent retirement stays inside explicit completed baseline bag paths."""
import json
from pathlib import Path
import sys
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import s4_retire_completed_evidence as retirement


def fixture(tmp_path,monkeypatch,success=True,error=None):
    name='completed';monkeypatch.setattr(retirement,'ROOT',tmp_path)
    monkeypatch.setattr(retirement,'BASELINES',{name:('final-package','completed-commit')})
    monkeypatch.setattr(retirement,'REPORTS',{name:'completed.md'})
    monkeypatch.setattr(retirement.subprocess,'run',lambda *args,**kwargs:None)
    root=tmp_path/'local_data'/name;package=root/'final-package';package.mkdir(parents=True)
    (package/'commit-receipt.json').write_text(json.dumps(dict(commit='completed-commit')))
    (package/'evidence-index.json').write_text('{}');(tmp_path/'docs').mkdir();(tmp_path/'docs/completed.md').write_text('Final measured performance retained')
    trial=root/'trial';bag=trial/'bag';bag.mkdir(parents=True)
    summary=dict(success=success,error=error,rosbag_exit_code=0,final_stop_confirmed=True)
    (trial/'summary.json').write_text(json.dumps(summary));(bag/'metadata.yaml').write_text('closed native metadata')
    (bag/'bag_0.db3').write_bytes(b'used raw bytes');(bag/'bag_1.db3.zst').write_bytes(b'used archive bytes')
    resource=root/'surveyed-road.json';resource.write_text('Executable map resource')
    return root,trial,bag,resource


def test_delete_only_listed_used_bags_preserving_code_map_reports_results(tmp_path,monkeypatch):
    root,trial,bag,resource=fixture(tmp_path,monkeypatch);plan=tmp_path/'plan.json';receipt=tmp_path/'receipt.json'
    proposed=retirement.plan(plan);assert len(proposed['files'])==2
    result=retirement.apply(plan,receipt);assert result['all_listed_files_absent']and result['deleted_files']==2
    assert resource.read_text()=='Executable map resource'
    assert (trial/'summary.json').exists()and(bag/'metadata.yaml').exists()
    assert json.loads((bag/'RAW_DATA_RETIRED.json').read_text())['raw_data_available']is False
    assert (tmp_path/'docs/completed.md').exists()


def test_unresolved_outcome_is_not_listed_and_open_source_blocks_retirement(tmp_path,monkeypatch):
    root,trial,bag,resource=fixture(tmp_path,monkeypatch,success=None)
    p=tmp_path/'unresolved.json';value=retirement.plan(p);assert not value['files']and value['excluded']
    (trial/'summary.json').write_text(json.dumps(dict(success=False,error='terminal failure',rosbag_exit_code=0)))
    with (bag/'bag_0.db3').open('rb'):
        with pytest.raises(ValueError,match='in use'):retirement.plan(tmp_path/'open.json')
    assert (bag/'bag_0.db3').exists()


def test_modified_source_or_final_report_refuses_deletion(tmp_path,monkeypatch):
    root,trial,bag,resource=fixture(tmp_path,monkeypatch);p=tmp_path/'plan.json';retirement.plan(p)
    (tmp_path/'docs/completed.md').write_text('changed')
    with pytest.raises(ValueError,match='Final results'):retirement.apply(p,tmp_path/'receipt.json')
    assert (bag/'bag_0.db3').exists()


def test_injected_outside_or_resource_path_refuses_deletion(tmp_path,monkeypatch):
    root,trial,bag,resource=fixture(tmp_path,monkeypatch);p=tmp_path/'plan.json';value=retirement.plan(p)
    value['files'][0]['path']=str(resource);p.write_text(json.dumps(value))
    with pytest.raises(ValueError,match='Unapproved deletion'):retirement.apply(p,tmp_path/'receipt.json')
    assert resource.exists()and(bag/'bag_0.db3').exists()

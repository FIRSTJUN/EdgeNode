from pathlib import Path
import sys
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import s4_retire_legacy_static_bags as retire


def make_source(tmp_path,monkeypatch,name='s4_followup_20261118',filename='bag_0.db3'):
    monkeypatch.setattr(retire,'ROOT',tmp_path)
    root=tmp_path/'local_data'/name;bag=root/'closed_trial/bag';bag.mkdir(parents=True)
    path=bag/filename;path.write_bytes(b'preserved test payload');s=path.stat()
    return path,dict(path=str(path),root=str(root),bag=str(bag),bytes=s.st_size,
        device=s.st_dev,inode=s.st_ino,mtime_ns=s.st_mtime_ns)


@pytest.mark.parametrize('name',['s4_d_fixed_sensor_20261120','user_documents'])
def test_d_and_unrelated_roots_are_never_accepted(tmp_path,monkeypatch,name):
    p,row=make_source(tmp_path,monkeypatch,name=name)
    with pytest.raises(ValueError):retire.validate_source(row)
    assert p.exists()


@pytest.mark.parametrize('filename',['map.bin','route.yaml','summary.json','model.mcap.resource'])
def test_execution_resources_and_results_are_never_raw_bag_targets(tmp_path,monkeypatch,filename):
    p,row=make_source(tmp_path,monkeypatch,filename=filename)
    with pytest.raises(ValueError):retire.validate_source(row)
    assert p.exists()


def test_replaced_or_modified_source_is_protected(tmp_path,monkeypatch):
    p,row=make_source(tmp_path,monkeypatch);p.write_bytes(b'changed')
    with pytest.raises(ValueError):retire.validate_source(row)
    assert p.read_bytes()==b'changed'


def test_symlink_to_other_data_is_protected(tmp_path,monkeypatch):
    p,row=make_source(tmp_path,monkeypatch);other=tmp_path/'private.db3';other.write_bytes(b'never delete')
    p.unlink();p.symlink_to(other)
    with pytest.raises(ValueError):retire.validate_source(row)
    assert other.read_bytes()==b'never delete'


def test_valid_explicit_original_is_only_inspected(tmp_path,monkeypatch):
    p,row=make_source(tmp_path,monkeypatch);retire.validate_source(row)
    assert p.read_bytes()==b'preserved test payload'

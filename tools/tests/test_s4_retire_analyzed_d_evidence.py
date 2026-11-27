"""Destructive retirement must never reach code, current D or open evidence."""
import os
from pathlib import Path

import pytest

import s4_retire_analyzed_d_evidence as retire


def test_current_nested_or_outside_trials_are_protected(tmp_path,monkeypatch):
    monkeypatch.setattr(retire,'ROOT',tmp_path)
    for name in ['d100_current','../outside','d40_old/nested','d85_unresolved']:
        with pytest.raises(ValueError):retire.trial_path(name)


def test_symlink_trial_is_rejected(tmp_path,monkeypatch):
    monkeypatch.setattr(retire,'ROOT',tmp_path);(tmp_path/'real').mkdir()
    (tmp_path/'d40_old').symlink_to(tmp_path/'real',target_is_directory=True)
    with pytest.raises(ValueError):retire.trial_path('d40_old')


def test_only_explicit_binary_categories_are_selected(tmp_path):
    files=['bag/bag_0.db3.zst','failed-ray-archive-cas/blobs/a.zst',
        'ray-source-archive.tar.gz','summary.json','bag/metadata.yaml',
        'ray-source-archive/manifest.json','runtime-d-source.tar.gz','runtime/model.bin','code.py']
    for name in files:
        p=tmp_path/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes(b'data')
    assert [name for name in files if retire.allowed(tmp_path/name,tmp_path)]==files[:3]


def test_open_source_inode_blocks_retirement(tmp_path):
    p=tmp_path/'bag.db3';p.write_bytes(b'data');s=p.stat()
    with p.open('rb')as held:
        assert held.fileno()>=0
        with pytest.raises(AssertionError,match='in use'):
            retire.unused([tmp_path],[dict(device=s.st_dev,inode=s.st_ino)])
    assert p.read_bytes()==b'data'

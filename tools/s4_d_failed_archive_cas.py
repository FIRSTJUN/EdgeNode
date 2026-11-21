#!/usr/bin/env python3
"""Repack CLOSED FAILED D ray archives, preserving even the original gzip SHA.

All original member bytes and the complete old gzip are reconstructed and
verified BEFORE its redundant representation can be released. Successful D
and all v61/A/B/C evidence are explicitly excluded.
"""
import argparse
import base64
import gzip
import hashlib
import json
import os
import io
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
import zlib
from s4_d_cas_evidence import put,get
from s4_d_closed_ray_preservation import ROOTS,no_open_files,file_digest
from s4_d_closed_transport_preservation import stopped


def closed_failed(trial):
    if trial.parent not in ROOTS:raise ValueError('Only D result roots permitted')
    stopped();summary=json.loads((trial/'summary.json').read_text())
    if summary.get('success')is True or not(summary.get('success')is False or summary.get('error')):raise ValueError('Successful/unclassified D evidence excluded')
    if summary.get('rosbag_exit_code')!=0 or not(trial/'bag/metadata.yaml').exists():raise ValueError('Closed bag evidence required')
    no_open_files(trial)


def header(path):
    with path.open('rb')as stream:
        value=bytearray(stream.read(10))
        if len(value)!=10 or value[:4]!=b'\x1f\x8b\x08\x08':raise ValueError('Unsupported original gzip header')
        for _ in range(4096):
            byte=stream.read(1)
            if not byte:raise ValueError('Truncated gzip header')
            value.extend(byte)
            if byte==b'\0':return bytes(value)
    raise ValueError('Unbounded gzip filename')


def raw_chunks(directory,recipe):
    for part in recipe['parts']:
        if 'literal' in part:yield base64.b64decode(part['literal'],validate=True)
        else:yield get(directory,part)


def reconstructed(directory,recipe,output=None):
    if zlib.ZLIB_RUNTIME_VERSION!=recipe['zlib_version']:raise ValueError('Use preserved zlib runtime for bit-exact gzip restoration')
    digest=hashlib.sha256();size=0;coder=zlib.compressobj(1,zlib.DEFLATED,-15)
    def emit(data):
        nonlocal size
        digest.update(data);size+=len(data)
        if output is not None:output.write(data)
    emit(base64.b64decode(recipe['gzip_header']))
    for chunk in raw_chunks(directory,recipe):emit(coder.compress(chunk))
    emit(coder.flush());emit(base64.b64decode(recipe['gzip_footer']))
    actual=(digest.hexdigest(),size)
    if actual!=(recipe['original_archive_sha256'],recipe['original_archive_bytes']):raise ValueError('Reconstructed COMPLETE original gzip differs')
    return actual


def repack(trial,release=False):
    trial=trial.resolve();closed_failed(trial)
    old=trial/'ray-source-archive.tar.gz';old_proof=trial/'lossless-ray-source-preservation.json'
    proof=json.loads(old_proof.read_text());original=file_digest(old)
    if original!=(proof['archive_sha256'],proof['archive_bytes'])or not proof['full_member_round_trip_verified']:raise ValueError('Original preservation seal mismatch')
    directory=trial/'failed-ray-archive-cas';directory.mkdir(exist_ok=False)
    parts=[]
    with gzip.open(old,'rb')as raw:
        while True:
            block=raw.read(512)
            if not block:break
            if len(block)!=512:raise ValueError('Truncated TAR block')
            parts.append(dict(literal=base64.b64encode(block).decode()))
            if block==bytes(512):
                while tail:=raw.read(1024*1024):parts.append(put(directory,tail))
                break
            member=tarfile.TarInfo.frombuf(block,'utf-8','surrogateescape')
            remaining=member.size
            while remaining:
                payload=raw.read(min(remaining,16*1024**2))
                if not payload:raise ValueError('Truncated TAR member')
                parts.append(put(directory,payload));remaining-=len(payload)
            padding=raw.read((-member.size)%512)
            if padding:parts.append(dict(literal=base64.b64encode(padding).decode()))
    # Preserve the exact zlib runtime needed for the old gzip bit stream.
    runtime=directory/'runtime';runtime.mkdir()
    extension=Path(getattr(zlib,'__file__',sys.executable))
    if hasattr(zlib,'__file__'):shutil.copyfile(extension,runtime/extension.name)
    linkage=subprocess.check_output(['ldd',str(extension)],text=True)
    library=next(Path(line.split('=>',1)[1].split('(',1)[0].strip())for line in linkage.splitlines()if 'libz.so.1 =>'in line)
    shutil.copyfile(library,runtime/'libz.so.1')
    with old.open('rb')as stream:stream.seek(-8,2);footer=stream.read()
    recipe=dict(scope='USER_AUTHORIZED_CLOSED_FAILED_D_EXACT_GZIP_AND_ALL_ORIGINAL_MEMBERS_RECONSTRUCTIBLE',original_archive_sha256=original[0],original_archive_bytes=original[1],original_receipt_sha256=file_digest(old_proof)[0],summary_sha256=file_digest(trial/'summary.json')[0],gzip_header=base64.b64encode(header(old)).decode(),gzip_footer=base64.b64encode(footer).decode(),zlib_version=zlib.ZLIB_RUNTIME_VERSION,runtime_files={p.name:file_digest(p)[0]for p in runtime.iterdir()},parts=parts,redundant_old_gzip_released=False,restore_gzip_command=f'LD_LIBRARY_PATH={runtime} python3 /workspace/tools/s4_d_failed_archive_cas.py restore-gzip {trial} --output NEW_ORIGINAL_ARCHIVE.tar.gz',restore_members_command=f'python3 /workspace/tools/s4_d_closed_ray_preservation.py restore {trial} --output NEW_EMPTY_DIRECTORY')
    reconstructed(directory,recipe)
    target=directory/'recipe.json'
    with target.open('x')as stream:json.dump(recipe,stream,indent=2);stream.flush();os.fsync(stream.fileno())
    # Independent reconstruction from the persisted recipe and encoded blobs.
    reconstructed(directory,json.loads(target.read_text()))
    encoded=sum(p.stat().st_size for p in directory.rglob('*')if p.is_file())
    if release:
        closed_failed(trial)
        if file_digest(old)!=original or file_digest(old_proof)[0]!=recipe['original_receipt_sha256']:raise ValueError('Source seal changed during repack')
        if encoded>=original[1]:raise ValueError('Replacement does not save space')
        old.unlink();recipe['redundant_old_gzip_released']=True
        with target.open('w')as stream:json.dump(recipe,stream,indent=2);stream.flush();os.fsync(stream.fileno())
    return dict(trial=str(trial),complete_old_gzip_sha_verified=original[0],old_bytes=original[1],encoded_bytes=encoded,released=release,recipe=str(target))


def restore_gzip(trial,output):
    directory=trial/'failed-ray-archive-cas';recipe=json.loads((directory/'recipe.json').read_text())
    if file_digest(trial/'lossless-ray-source-preservation.json')[0]!=recipe['original_receipt_sha256']:raise ValueError('Original preservation receipt changed')
    with output.open('xb')as stream:reconstructed(directory,recipe,stream)


def restore_members(trial,output):
    directory=trial/'failed-ray-archive-cas';recipe=json.loads((directory/'recipe.json').read_text())
    proof=json.loads((trial/'lossless-ray-source-preservation.json').read_text())
    if file_digest(trial/'lossless-ray-source-preservation.json')[0]!=recipe['original_receipt_sha256']or output.exists():raise ValueError('Original receipt mismatch or output exists')
    class Reader(io.RawIOBase):
        def __init__(self):self.parts=iter(raw_chunks(directory,recipe));self.pending=b''
        def readable(self):return True
        def readinto(self,buffer):
            if not self.pending:self.pending=next(self.parts,b'')
            size=min(len(buffer),len(self.pending));buffer[:size]=self.pending[:size];self.pending=self.pending[size:];return size
    output.mkdir(parents=True);seen=set()
    with io.BufferedReader(Reader())as raw,tarfile.open(fileobj=raw,mode='r|')as archive:
        for member in archive:
            if not member.isfile()or member.name not in proof['files']:raise ValueError('Unexpected original TAR member')
            target=(output/member.name).resolve()
            if not target.is_relative_to(output.resolve()):raise ValueError('Invalid original member path')
            target.parent.mkdir(parents=True,exist_ok=True)
            with target.open('xb')as stream:shutil.copyfileobj(archive.extractfile(member),stream,1024*1024)
            row=proof['files'][member.name]
            if file_digest(target)!=(row['sha256'],row['bytes']):raise ValueError('Restored member differs from original receipt')
            seen.add(member.name)
    if seen!=set(proof['files']):raise ValueError('Original members missing')
    return dict(restored=str(output),all_original_member_bytes_verified=True,representation='FAILED_D_EXACT_ARCHIVE_CAS')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('action',choices=('repack','restore-gzip'));p.add_argument('trial',type=Path);p.add_argument('--release-verified-redundant-archive',action='store_true');p.add_argument('--output',type=Path);a=p.parse_args()
    if a.action=='repack':print(json.dumps(repack(a.trial,a.release_verified_redundant_archive)),flush=True)
    else:restore_gzip(a.trial,a.output)

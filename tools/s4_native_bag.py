"""Verified split native rosbag2 FILE-zstd recordings, D opt-in only."""
import contextlib
import hashlib
import json
import os
from pathlib import Path
import sqlite3
import subprocess
import tempfile
import yaml
from s4_zstd_stream import decode

MAXIMUM_SQLITE_BYTES=128*1024**2


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def recorder_environment(directory,journal):
    source=Path(__file__).with_name('s4_bag_file_verification.c')
    root=Path('/workspace/local_data/s4_d_capture_native_builds')/sha(source)
    root.mkdir(exist_ok=True,parents=True);binary=root/'libbag_file_verification.so'
    if not binary.exists():
        subprocess.run(['cc','-O2','-std=c11','-Wall','-Wextra','-shared','-fPIC',str(source),'-o',str(binary),'-lcrypto','-lzstd','-ldl','-pthread'],check=True)
    receipt=root/'build.json'
    if not receipt.exists():receipt.write_text(json.dumps(dict(source=str(source),source_sha256=sha(source),binary=str(binary),binary_sha256=sha(binary),command='cc -O2 -std=c11 -Wall -Wextra -shared -fPIC tools/s4_bag_file_verification.c -o LIBRARY -lcrypto -lzstd -ldl -pthread'),indent=2))
    expected=json.loads(receipt.read_text())
    if expected['source_sha256']!=sha(source)or expected['binary_sha256']!=sha(binary):raise ValueError('Native recorder library identity changed')
    env=dict(os.environ,EDGENODE_D_NATIVE_BAG_DIRECTORY=str(directory),EDGENODE_D_NATIVE_BAG_JOURNAL=str(journal))
    env['LD_PRELOAD']=str(binary)+(':'+env['LD_PRELOAD']if env.get('LD_PRELOAD')else '')
    return env,expected


def native_info(directory):
    value=yaml.safe_load((Path(directory)/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    return value if value.get('compression_format')in ('zstd','edgenode_d_zstd')and str(value.get('compression_mode')).lower()=='file'else None


def preserved_original(directory,name):
    """Read a hook-rejected SQLite only with its original full-byte journal.

    This grants audit access, never a successful compressed recording seal.
    A failed archive and its original are both retained unchanged.
    """
    directory=Path(directory)
    if not name.endswith('.db3.zstd'):raise ValueError('Invalid native bag name')
    original=(directory/name.removesuffix('.zstd')).resolve()
    if not original.is_relative_to(directory.resolve()):raise ValueError('Invalid native original path')
    if not original.exists():return None
    journal=directory.parent/'native-sqlite-byte-verification.jsonl'
    rows=[r for r in map(json.loads,journal.read_text().splitlines()) if r['archive']==name]
    if len(rows)!=1:raise ValueError('Preserved original journal coverage mismatch')
    row=rows[0]
    if original.stat().st_size!=row['source_bytes'] or sha(original)!=row['source_sha256']:
        raise ValueError('Preserved original full-byte mismatch')
    return original


@contextlib.contextmanager
def databases(directory):
    """At most one bounded SQLite restored at a time, never overwrite evidence."""
    directory=Path(directory);info=native_info(directory)
    if info is None:raise ValueError('Not a native FILE-zstd bag')
    with tempfile.TemporaryDirectory(prefix='s4-d-native-bag-',dir='/tmp')as tmp:
        def files():
            for name in info['relative_file_paths']:
                source=(directory/name).resolve()
                if not source.is_relative_to(directory.resolve())or not name.endswith('.db3.zstd'):raise ValueError('Invalid native bag path')
                original=preserved_original(directory,name)
                if original is not None:
                    yield original
                    continue
                target=Path(tmp)/'source.db3';decode(source,target,maximum_bytes=MAXIMUM_SQLITE_BYTES)
                try:yield target
                finally:target.unlink(missing_ok=True)
        yield files()


def seal(directory,journal,build):
    directory=Path(directory);target=directory.parent/'native-bag-byte-verification.json'
    if target.exists():raise FileExistsError(target)
    info=native_info(directory)
    if info is None:raise ValueError('No closed native bag metadata')
    rows=[json.loads(line)for line in Path(journal).read_text().splitlines()]
    names=info['relative_file_paths']
    if len(rows)!=len(names)or len({r['archive']for r in rows})!=len(rows):raise ValueError('Native pre-removal verification coverage mismatch')
    expected={r['archive']:r for r in rows};counts={};checked=[]
    with databases(directory)as files:
        for name,database in zip(names,files):
            row=expected[name]
            if not row['success']or row['source_sha256']!=row['decoded_sha256']or sha(directory/name)!=row['archive_sha256']or sha(database)!=row['source_sha256']or database.stat().st_size!=row['source_bytes']:raise ValueError('Native full-byte verification mismatch')
            with sqlite3.connect(f'file:{database}?mode=ro',uri=True)as db:
                if db.execute('pragma quick_check').fetchone()[0]!='ok':raise ValueError('Native SQLite integrity failed')
                for topic,count in db.execute('select topics.name,count(*) from messages join topics on topics.id=messages.topic_id group by topics.name'):counts[topic]=counts.get(topic,0)+count
            checked.append(row)
    declared={r['topic_metadata']['name']:r['message_count']for r in info['topics_with_message_count']}
    if {k:v for k,v in declared.items()if v}!=counts or sum(counts.values())!=info['message_count']:raise ValueError('Native metadata/topic message counts mismatch')
    proof=dict(scope='NATIVE_D_RECORDING_ALL_SQLITE_ORIGINAL_BYTES_VERIFIED_BEFORE_TEMP_REMOVAL_AND_CLOSED_INDEPENDENT_DECODE',metadata_sha256=sha(directory/'metadata.yaml'),journal_sha256=sha(journal),build=build,files=checked,message_counts=counts,total_messages=sum(counts.values()),success=True,restore_command='python3 /workspace/tools/s4_native_bag.py '+str(directory)+' --output NEW_EMPTY_DIRECTORY')
    target.write_text(json.dumps(proof,indent=2));return proof


def restore(directory,output):
    directory=Path(directory);output=Path(output)
    if output.exists():raise FileExistsError(output)
    proof=json.loads((directory.parent/'native-bag-byte-verification.json').read_text())
    if not proof['success']or sha(directory/'metadata.yaml')!=proof['metadata_sha256']:raise ValueError('Native bag seal mismatch')
    info=native_info(directory);rows={row['archive']:row for row in proof['files']}
    output.mkdir(parents=True);names=[]
    for name in info['relative_file_paths']:
        row=rows[name];source=(directory/name).resolve()
        if not source.is_relative_to(directory.resolve())or sha(source)!=row['archive_sha256']:raise ValueError('Native archive mismatch')
        plain=name.removesuffix('.zstd');target=output/plain
        if not target.resolve().is_relative_to(output.resolve()):raise ValueError('Native output path mismatch')
        result=decode(source,target,maximum_bytes=MAXIMUM_SQLITE_BYTES)
        if result!=(row['source_sha256'],row['source_bytes']):raise ValueError('Restored native SQLite mismatch')
        names.append(plain)
    original=yaml.safe_load((directory/'metadata.yaml').read_text());restored=original['rosbag2_bagfile_information']
    restored.update(compression_format='',compression_mode='',relative_file_paths=names)
    for record in restored.get('files',[]):record['path']=record['path'].removesuffix('.zstd')
    (output/'metadata.yaml').write_text(yaml.safe_dump(original,sort_keys=False))
    (output/'original-compressed-metadata.yaml').write_bytes((directory/'metadata.yaml').read_bytes())


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args();restore(a.directory,a.output)

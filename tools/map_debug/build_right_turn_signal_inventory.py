#!/usr/bin/env python3
"""Index existing complete NGII signals; never generates stopline candidates."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

def map_digest(records):
    return hashlib.sha256(json.dumps(records, sort_keys=True, separators=(',', ':'),
                                    allow_nan=False).encode()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-dir', type=Path, required=True)
    parser.add_argument('--source-dir', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    spec = importlib.util.spec_from_file_location('ngii', ROOT/'tools/map_conversion/convert_ngii.py')
    reader = importlib.util.module_from_spec(spec); spec.loader.exec_module(reader)
    links = {r['idx']: r for r in json.loads((args.map_dir/'link_set.json').read_text())}
    nodes = {r['idx']: r for r in json.loads((args.map_dir/'node_set.json').read_text())}
    info = json.loads((args.map_dir/'global_info.json').read_text())
    digest = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    for name in ('A2_LINK.shp', 'A2_LINK.dbf', 'A1_NODE.shp', 'A1_NODE.dbf'):
        if digest(args.source_dir/name) != info['source_sha256'][name]:
            raise ValueError('RAW_SOURCE_DOES_NOT_MATCH_CONVERTED_MAP:'+name)
    rows = reader.read_dbf(args.source_dir/'C1_TRAFFICLIGHT.dbf', 'cp949')
    shapes, _ = reader.read_shapes(args.source_dir/'C1_TRAFFICLIGHT.shp', 11)
    if not rows or len(rows) != len(shapes) or len({r['ID'] for r in rows}) != len(rows):
        raise ValueError('INCOMPLETE_OR_DUPLICATE_SIGNAL_LAYER')
    if any(r['LinkID'] not in links for r in rows):
        raise ValueError('SIGNAL_LINK_UNRESOLVED')
    packet = dict(schema=1, coverage='FULL_C1_TRAFFICLIGHT_LAYER',
        record_count=len(rows), map_links_sha256=map_digest(links), map_nodes_sha256=map_digest(nodes),
        source_sha256={name: digest(args.source_dir/name)
                       for name in ('C1_TRAFFICLIGHT.shp', 'C1_TRAFFICLIGHT.dbf')},
        signals=[dict(signal_id=r['ID'], link_id=r['LinkID'], raw_type=r['Type']) for r in rows],
        limitations=['Static map policy scope only; does not certify signal facing, permission, or current regulations.'])
    # No overwrite of an existing reviewed artifact.
    with args.output.open('x') as stream:
        stream.write(json.dumps(packet, ensure_ascii=False, indent=2)+'\n')
    print(f"Indexed {len(rows)} signals; no stopline geometry generated")


if __name__ == '__main__':
    main()

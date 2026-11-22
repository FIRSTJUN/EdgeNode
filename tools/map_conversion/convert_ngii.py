#!/usr/bin/env python3
"""Convert NGII PointZ/PolyLineZ into the JSON subset used by EdgeNode.

Standard library only. Never reprojects, reverses geometry, invents edges,
or overwrites output files. This is not a general-purpose Shapefile reader.
"""

import argparse
from collections import Counter
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import re
import struct
import tempfile


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_dbf(path, encoding):
    data = path.read_bytes()
    require(len(data) >= 33, f'{path}: truncated DBF')
    count, header, width = struct.unpack_from('<IHH', data, 4)
    require(header >= 33 and width > 1 and len(data) >= header + count * width,
            f'{path}: invalid DBF dimensions')
    fields = []
    for pos in range(32, header - 1, 32):
        if data[pos] == 13:
            break
        name = data[pos:pos + 11].split(b'\0')[0].decode('ascii')
        fields.append((name, data[pos + 16]))
    require(sum(size for _, size in fields) + 1 == width,
            f'{path}: invalid DBF field widths')
    require(len({name for name, _ in fields}) == len(fields), 'duplicate DBF fields')
    rows = []
    for index in range(count):
        record = data[header + index * width:header + (index + 1) * width]
        require(record[:1] == b' ', f'{path}: deleted/invalid DBF row {index}')
        row, pos = {}, 1
        for name, size in fields:
            row[name] = record[pos:pos + size].decode(encoding).strip()
            pos += size
        rows.append(row)
    return rows


def read_shapes(path, expected_type):
    data = path.read_bytes()
    index = path.with_suffix('.shx').read_bytes()
    require(len(data) >= 100 and len(index) >= 100, f'{path}: truncated header')
    for label, content in [('SHP', data), ('SHX', index)]:
        require(struct.unpack_from('>i', content)[0] == 9994,
                f'{path}: invalid {label} file code')
        require(struct.unpack_from('<ii', content, 28) == (1000, expected_type),
                f'{path}: unsupported {label} version/type')
    end = struct.unpack_from('>i', data, 24)[0] * 2
    require(end >= 100 and end <= len(data), f'{path}: truncated SHP')
    require(struct.unpack_from('>i', index, 24)[0] * 2 == len(index)
            and (len(index) - 100) % 8 == 0, f'{path}: invalid SHX size')
    shapes, pos = [], 100
    while pos < end:
        require(pos + 8 <= end, f'{path}: truncated record header')
        number, words = struct.unpack_from('>ii', data, pos)
        require(number == len(shapes) + 1 and words >= 2 and pos + 8 + words * 2 <= end,
                f'{path}: invalid record {number}')
        ipos = 100 + len(shapes) * 8
        require(ipos + 8 <= len(index), f'{path}: missing SHX entry')
        require(struct.unpack_from('>ii', index, ipos) == (pos // 2, words),
                f'{path}: SHX offset/size mismatch')
        record = data[pos + 8:pos + 8 + words * 2]
        require(struct.unpack_from('<i', record)[0] == expected_type,
                f'{path}: null/mixed shape at {number}')
        if expected_type == 11:
            require(len(record) >= 28, 'truncated PointZ')
            points = [list(struct.unpack_from('<3d', record, 4))]
        else:
            require(len(record) >= 44, 'truncated PolyLineZ')
            parts, count = struct.unpack_from('<ii', record, 36)
            require(parts == 1 and count >= 2, 'only single-part PolyLineZ supported')
            require(struct.unpack_from('<i', record, 44)[0] == 0, 'invalid part start')
            xy_start, z_start = 48, 48 + count * 16 + 16
            require(len(record) >= z_start + count * 8, 'truncated PolyLineZ points')
            points = [[*struct.unpack_from('<2d', record, xy_start + i * 16),
                       struct.unpack_from('<d', record, z_start + i * 8)[0]]
                      for i in range(count)]
        require(all(math.isfinite(v) and v > -1e38 for p in points for v in p),
                f'{path}: nonfinite/no-data XYZ')
        shapes.append(points)
        pos += 8 + words * 2
    require(len(index) == 100 + len(shapes) * 8, f'{path}: SHX count mismatch')
    return shapes, len(data) - end


def check_crs(path):
    wkt = path.read_text(encoding='utf-8').strip()
    compact = re.sub(r'\s+', '', wkt).lower()
    require('wgs_1984' in compact or 'wgs84' in compact, 'expected WGS84 datum')
    require('transverse_mercator' in compact, 'expected UTM projection')
    for name, value in [('central_meridian', 129), ('latitude_of_origin', 0),
                        ('scale_factor', 0.9996), ('false_easting', 500000),
                        ('false_northing', 0)]:
        match = re.search(r'parameter\["' + name + r'",([-+0-9.e]+)\]', compact)
        require(match and float(match[1]) == value, f'not UTM52N: {name}')
    require('unit["meter",1]' in compact or 'unit["metre",1]' in compact,
            'expected meter units')
    return wkt


def unique(rows, label):
    counts = Counter(row['ID'] for row in rows)
    require('' not in counts, f'{label}: empty ID')
    require(all(v == 1 for v in counts.values()),
            f'{label}: duplicate IDs: {[k for k, v in counts.items() if v > 1]}')


def bounds(points):
    return [[min(p[i] for p in points), max(p[i] for p in points)] for i in range(3)]


def convert(source, offset, endpoint_tolerance=0.1):
    require(all(math.isfinite(v) for v in offset), 'offset must be finite')
    require(math.isfinite(endpoint_tolerance) and endpoint_tolerance >= 0,
            'endpoint tolerance must be finite and nonnegative')
    wkt = check_crs(source / 'A1_NODE.prj')
    require(check_crs(source / 'A2_LINK.prj') == wkt, 'node/link CRS differs')
    node_rows = read_dbf(source / 'A1_NODE.dbf', 'cp949')
    link_rows = read_dbf(source / 'A2_LINK.dbf', 'cp949')
    node_shapes, node_trailing = read_shapes(source / 'A1_NODE.shp', 11)
    link_shapes, link_trailing = read_shapes(source / 'A2_LINK.shp', 13)
    require(len(node_rows) == len(node_shapes) > 0, 'node DBF/SHP count mismatch')
    require(len(link_rows) == len(link_shapes) > 0, 'link DBF/SHP count mismatch')
    unique(node_rows, 'nodes')
    unique(link_rows, 'links')
    def local(p):
        return [p[0] - offset[0], p[1] - offset[1], p[2]]
    nodes = [{'idx': row['ID'], 'point': local(shape[0]), 'ngii': row}
             for row, shape in zip(node_rows, node_shapes)]
    node_by_id = {n['idx']: n for n in nodes}
    link_ids = {r['ID'] for r in link_rows}
    links, length_warnings, endpoint_errors = [], [], []
    incoming, outgoing = Counter(), Counter()
    for row, shape in zip(link_rows, link_shapes):
        start, finish = row['FromNodeID'], row['ToNodeID']
        require(start in node_by_id and finish in node_by_id,
                f'{row["ID"]}: missing endpoint node')
        length = float(row['Length'])
        geometric = sum(math.dist(a[:2], b[:2]) for a, b in zip(shape, shape[1:]))
        require(math.isfinite(length) and length > 0 and geometric > 0,
                f'{row["ID"]}: invalid declared/geometric length')
        if abs(length - geometric) > max(1.0, geometric * 0.05):
            length_warnings.append({'idx': row['ID'], 'declared_m': length,
                                    'geometry_xy_m': geometric})
        points = [local(p) for p in shape]
        errors = [math.dist(points[0], node_by_id[start]['point']),
                  math.dist(points[-1], node_by_id[finish]['point'])]
        require(max(errors) <= endpoint_tolerance,
                f'{row["ID"]}: endpoint/direction mismatch {errors}; no auto-reversal')
        endpoint_errors.extend(errors)
        link = {'idx': row['ID'], 'from_node_idx': start, 'to_node_idx': finish,
                'points': points, 'link_length': length, 'ngii': row}
        for field, target in [('L_LinkID', 'left_lane_change_dst_link_idx'),
                              ('R_LinkID', 'right_lane_change_dst_link_idx')]:
            neighbor = row[field]
            if neighbor:
                require(neighbor in link_ids and neighbor != row['ID'],
                        f'{row["ID"]}: invalid neighbor {neighbor}')
                link[target] = neighbor
        links.append(link)
        outgoing[start] += 1
        incoming[finish] += 1
    original_points = [p for shape in link_shapes for p in shape]
    local_points = [p for link in links for p in link['points']]
    roundtrip_error = max(abs(a[i] - (b[i] + (offset[i] if i < 2 else 0)))
                          for a, b in zip(original_points, local_points) for i in range(3))
    require(roundtrip_error < 1e-8, 'coordinate roundtrip failed')
    checksums = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                 for stem in ['A1_NODE', 'A2_LINK']
                 for p in sorted(source.glob(stem + '.*')) if p.is_file()}
    info = {'format': 'EdgeNode Planning MGeo JSON subset',
            'source_directory': str(source.resolve()), 'source_crs': 'EPSG:32652',
            'source_wkt': wkt, 'global_coordinate_system':
            '+proj=utm +zone=52 +datum=WGS84 +units=m +no_defs',
            'local_origin_in_global': [offset[0], offset[1], 0.0],
            'coordinate_transform': 'local=[utm_x-offset_x, utm_y-offset_y, original_z]',
            'z_policy': 'original ellipsoidal height preserved; MORAI vertical alignment unverified',
            'lane_policy': 'NGII neighbors only; no synthetic links or lane-change permission inferred',
            'source_sha256': checksums, 'morai_alignment_verified': False}
    report = {'nodes': len(nodes), 'links': len(links), 'link_points': len(local_points),
              'duplicate_ids': 0, 'missing_node_references': 0,
              'missing_neighbor_references': 0, 'direction_endpoint_check': 'passed (XYZ)',
              'max_endpoint_error_m': max(endpoint_errors),
              'endpoint_tolerance_m': endpoint_tolerance,
              'nodes_without_incoming': sum(not incoming[n] for n in node_by_id),
              'nodes_without_outgoing': sum(not outgoing[n] for n in node_by_id),
              'self_loop_links': [l['idx'] for l in links if l['from_node_idx'] == l['to_node_idx']],
              'length_discrepancy_threshold': 'max(1m, 5% of XY geometry length)',
              'length_warnings': length_warnings,
              'source_link_xyz_bounds': bounds(original_points),
              'local_link_xyz_bounds': bounds(local_points),
              'max_coordinate_roundtrip_error_m': roundtrip_error,
              'z_preserved': all(a[2] == b[2] for a, b in zip(original_points, local_points)),
              'trailing_shp_bytes': {'nodes': node_trailing, 'links': link_trailing},
              'morai_alignment_verified': False}
    return nodes, links, info, report


def write_json(path, data):
    with path.open('x', encoding='utf-8') as stream:
        json.dump(data, stream, ensure_ascii=False, allow_nan=False, indent=2)
        stream.write('\n')


def verify_loaders(directory, nodes, links):
    package = Path(__file__).resolve().parents[2] / 'ros2_ws/src/edgenode_planning/edgenode_planning'
    def load(name):
        spec = importlib.util.spec_from_file_location(name, package / (name + '.py'))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    planner = load('dijkstra_planner').DijkstraPlanner(directory)
    matcher = load('map_matcher').MapMatcher(directory)
    require(len(planner.nodes_by_id) == len(nodes), 'Dijkstra node loss')
    require(sum(map(len, planner.graph.values())) == len(links), 'Dijkstra edge loss')
    require(len(matcher.links) == len(links), 'MapMatcher link loss')
    # Exercise a real directed continuation, not just a single-link route.
    pair = next(((a, planner.links_by_id[e['link_id']]) for a in links
                 for e in planner.graph[a['to_node_idx']]
                 if e['to_node_idx'] != a['to_node_idx']), None)
    require(pair is not None, 'no directed continuation available')
    first, second = pair
    route = planner.plan(first['idx'], second['to_node_idx'])
    require(route and len(route['link_ids']) >= 2, 'Dijkstra continuation failed')
    a, b = next((a, b) for a, b in zip(first['points'], first['points'][1:])
                if math.dist(a[:2], b[:2]) > 1e-6)
    match = matcher.match((a[0] + b[0]) / 2, (a[1] + b[1]) / 2,
                          math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])))
    require(match and match['distance'] < 1e-6, 'synthetic map-position match failed')
    return {'dijkstra_nodes': len(planner.nodes_by_id), 'dijkstra_edges': len(links),
            'map_matcher_links': len(matcher.links),
            'sample_route': {k: v for k, v in route.items() if k != 'points'},
            'synthetic_pose_match': match,
            'note': 'Synthetic map pose only; no live MORAI alignment verified'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--offset-x', type=float, default=302459.942)
    parser.add_argument('--offset-y', type=float, default=4122635.537)
    parser.add_argument('--endpoint-tolerance-m', type=float, default=0.1)
    args = parser.parse_args()
    # Reject even a symlink to an empty directory. No existing file is replaced.
    require(not args.output.is_symlink(), 'output must not be a symlink')
    require(not args.output.exists() or (args.output.is_dir() and not any(args.output.iterdir())),
            'output exists and is not an empty directory; refusing overwrite')
    nodes, links, info, report = convert(args.input, (args.offset_x, args.offset_y),
                                         args.endpoint_tolerance_m)
    # Validate serialized data with the untouched loaders before publishing output.
    with tempfile.TemporaryDirectory(prefix='edgenode-mgeo-') as temp:
        staging = Path(temp)
        for name, records in [('node_set', nodes), ('link_set', links), ('global_info', info)]:
            write_json(staging / (name + '.json'), records)
        report['compatibility'] = verify_loaders(staging, nodes, links)
        args.output.mkdir(parents=True, exist_ok=True)
        require(not any(args.output.iterdir()), 'output became nonempty; refusing overwrite')
        for name in ['node_set.json', 'link_set.json', 'global_info.json']:
            with (args.output / name).open('xb') as stream:
                stream.write((staging / name).read_bytes())
        write_json(args.output / 'validation_report.json', report)
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()

"""Small, dependency-free reader for NGII B3 polygon surface markings.

The runtime image already carries Shapely but not necessarily pyshp.  Reading
the two simple dBase/SHP tables directly keeps the safety node independent of
an optional Python package while retaining the official HDMap geometry.
"""

from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import struct

from shapely.geometry import Polygon
from shapely.ops import unary_union


@dataclass(frozen=True)
class SurfaceMarkArea:
    key: str
    identifiers: tuple
    link_id: str
    geometry: object


def _dbf_rows(path):
    raw = Path(path).read_bytes()
    if len(raw) < 33:
        raise ValueError('truncated B3 dBase table')
    count = struct.unpack_from('<I', raw, 4)[0]
    header_length, record_length = struct.unpack_from('<HH', raw, 8)
    if (header_length < 33 or record_length < 2
            or header_length + count * record_length > len(raw)):
        raise ValueError('invalid B3 dBase dimensions')
    fields = []
    for offset in range(32, header_length - 1, 32):
        descriptor = raw[offset:offset + 32]
        name = descriptor[:11].split(b'\0', 1)[0].decode('ascii')
        size = descriptor[16]
        if not name or not size:
            raise ValueError('invalid B3 dBase field')
        fields.append((name, size))
    rows = []
    for index in range(count):
        record = raw[header_length + index * record_length:
                     header_length + (index + 1) * record_length]
        if record[:1] == b'*':
            rows.append(None)
            continue
        cursor = 1
        row = {}
        for name, size in fields:
            row[name] = record[cursor:cursor + size].decode(
                'cp949', errors='replace').strip()
            cursor += size
        rows.append(row)
    return rows


def _shape_records(path):
    raw = Path(path).read_bytes()
    if len(raw) < 100 or struct.unpack_from('>I', raw, 0)[0] != 9994:
        raise ValueError('invalid B3 shapefile header')
    records = []
    offset = 100
    while offset < len(raw):
        if offset + 8 > len(raw):
            raise ValueError('truncated B3 shapefile record header')
        _, words = struct.unpack_from('>II', raw, offset)
        length = words * 2
        data = raw[offset + 8:offset + 8 + length]
        if len(data) != length or length < 4:
            raise ValueError('truncated B3 shapefile record')
        shape_type = struct.unpack_from('<I', data, 0)[0]
        if shape_type == 0:
            records.append(())
        elif shape_type in (5, 15, 25):
            if len(data) < 44:
                raise ValueError('truncated B3 polygon')
            part_count, point_count = struct.unpack_from('<II', data, 36)
            points_offset = 44 + 4 * part_count
            if (not part_count or point_count < 3
                    or points_offset + 16 * point_count > len(data)):
                raise ValueError('invalid B3 polygon dimensions')
            starts = list(struct.unpack_from(
                '<' + 'I' * part_count, data, 44)) + [point_count]
            points = [struct.unpack_from('<2d', data, points_offset + 16 * i)
                      for i in range(point_count)]
            records.append(tuple(
                tuple(points[starts[i]:starts[i + 1]])
                for i in range(part_count)))
        else:
            raise ValueError(f'unexpected B3 shape type {shape_type}')
        offset += 8 + length
    return records


def load_crosswalk_areas(mgeo_dir, hdmap_dir, kind='5321'):
    """Return official crosswalk polygons grouped by their owning link."""
    mgeo = Path(mgeo_dir)
    hdmap = Path(hdmap_dir)
    origin = json.loads((mgeo / 'global_info.json').read_text(
        encoding='utf-8'))['local_origin_in_global']
    if (not isinstance(origin, list) or len(origin) < 2
            or not all(isinstance(value, (int, float)) for value in origin[:2])):
        raise ValueError('invalid MGeo local origin')
    dbf = hdmap / 'B3_SURFACEMARK.dbf'
    shp = hdmap / 'B3_SURFACEMARK.shp'
    rows, shapes = _dbf_rows(dbf), _shape_records(shp)
    if len(rows) != len(shapes):
        raise ValueError('B3 attribute/geometry count mismatch')
    grouped = {}
    for row, parts in zip(rows, shapes):
        if row is None or row.get('Kind') != str(kind):
            continue
        identifier, link_id = row.get('ID', ''), row.get('LinkID', '')
        if not identifier or not link_id or not parts:
            raise ValueError('crosswalk is missing ID, link or polygon')
        polygons = []
        for part in parts:
            local = [(x - origin[0], y - origin[1]) for x, y in part]
            polygon = Polygon(local)
            if polygon.is_empty or not polygon.is_valid or polygon.area <= 0:
                raise ValueError(f'invalid crosswalk polygon {identifier}')
            polygons.append(polygon)
        group = grouped.setdefault(link_id, {'ids': [], 'polygons': []})
        group['ids'].append(identifier)
        group['polygons'].extend(polygons)
    if not grouped:
        raise ValueError(f'no B3 crosswalk markings with Kind={kind}')
    areas = []
    for link_id, group in sorted(grouped.items()):
        geometry = unary_union(group['polygons'])
        if geometry.is_empty or not geometry.is_valid:
            raise ValueError(f'invalid grouped crosswalk geometry {link_id}')
        identifiers = tuple(sorted(group['ids']))
        areas.append(SurfaceMarkArea(
            key=f'{link_id}:{",".join(identifiers)}',
            identifiers=identifiers, link_id=link_id, geometry=geometry))
    hashes = {
        name: hashlib.sha256(path.read_bytes()).hexdigest()
        for name, path in (('B3_SURFACEMARK.dbf', dbf),
                           ('B3_SURFACEMARK.shp', shp))}
    return tuple(areas), hashes

"""Independent binary fixtures and rejection tests; no source map is edited."""

import importlib.util
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

spec = importlib.util.spec_from_file_location('convert_ngii', Path(__file__).with_name('convert_ngii.py'))
converter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(converter)

WKT = ('PROJCS["WGS_1984_UTM_Zone_52N",PROJECTION["Transverse_Mercator"],'
       'PARAMETER["central_meridian",129],PARAMETER["latitude_of_origin",0],'
       'PARAMETER["scale_factor",0.9996],PARAMETER["false_easting",500000],'
       'PARAMETER["false_northing",0],UNIT["Meter",1]]')


def dbf(path, rows):
    fields = list(rows[0])
    header = bytearray(32)
    header[0] = 3
    struct.pack_into('<IHH', header, 4, len(rows), 33 + 32 * len(fields), 1 + 40 * len(fields))
    descriptors = bytearray()
    for name in fields:
        field = bytearray(32)
        field[:len(name)] = name.encode('ascii')
        field[11], field[16] = ord('C'), 40
        descriptors.extend(field)
    records = b''.join(b' ' + b''.join(str(row[k]).encode('cp949').ljust(40) for k in fields)
                       for row in rows)
    path.write_bytes(header + descriptors + b'\r' + records + b'\x1a')


def shapes(path, shape_type, geometries):
    records, entries, offset = [], [], 50
    for number, points in enumerate(geometries, 1):
        if shape_type == 11:
            record = struct.pack('<i3d', 11, *points[0])
        else:
            record = struct.pack('<i4d3i', 13, 0, 0, 10, 10, 1, len(points), 0)
            record += b''.join(struct.pack('<2d', *p[:2]) for p in points)
            record += struct.pack('<2d', min(p[2] for p in points), max(p[2] for p in points))
            record += b''.join(struct.pack('<d', p[2]) for p in points)
        size = len(record) // 2
        records.append(struct.pack('>ii', number, size) + record)
        entries.append(struct.pack('>ii', offset, size))
        offset += 4 + size
    def header(size):
        data = bytearray(100)
        struct.pack_into('>i', data, 0, 9994)
        struct.pack_into('>i', data, 24, size // 2)
        struct.pack_into('<ii', data, 28, 1000, shape_type)
        return data
    path.write_bytes(header(offset * 2) + b''.join(records))
    path.with_suffix('.shx').write_bytes(header(100 + len(entries) * 8) + b''.join(entries))


class ConversionTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.source = Path(self.temp.name) / 'source'
        self.source.mkdir()
        self.node_rows = [{'ID': 'A'}, {'ID': 'B'}, {'ID': 'C'}]
        self.link_rows = [dict(ID='AB', FromNodeID='A', ToNodeID='B', Length='10',
                               L_LinkID='', R_LinkID=''),
                          dict(ID='BC', FromNodeID='B', ToNodeID='C', Length='10',
                               L_LinkID='', R_LinkID='')]
        self.points = [[100, 200, 30], [110, 200, 31], [120, 200, 32]]
        for stem in ['A1_NODE', 'A2_LINK']:
            (self.source / (stem + '.prj')).write_text(WKT)
        shapes(self.source / 'A1_NODE.shp', 11, [[p] for p in self.points])
        shapes(self.source / 'A2_LINK.shp', 13, [self.points[:2], self.points[1:]])
        self.write_rows()

    def write_rows(self):
        dbf(self.source / 'A1_NODE.dbf', self.node_rows)
        dbf(self.source / 'A2_LINK.dbf', self.link_rows)

    def run_conversion(self):
        self.write_rows()
        return converter.convert(self.source, (100, 200))

    def test_coordinates_direction_and_existing_loaders(self):
        nodes, links, info, report = self.run_conversion()
        self.assertEqual(nodes[1]['point'], [10, 0, 31])
        self.assertEqual(links[0]['points'], [[0, 0, 30], [10, 0, 31]])
        self.assertNotIn('lazy_init', links[0])
        self.assertNotIn('lane_ch_link_path', links[0])
        self.assertFalse(info['morai_alignment_verified'])
        self.assertTrue(report['z_preserved'])
        out = Path(self.temp.name) / 'json'
        out.mkdir()
        converter.write_json(out / 'node_set.json', nodes)
        converter.write_json(out / 'link_set.json', links)
        result = converter.verify_loaders(out, nodes, links)
        self.assertEqual(result['sample_route']['link_ids'], ['AB', 'BC'])

    def test_duplicate_and_missing_references_rejected(self):
        self.node_rows[1]['ID'] = 'A'
        with self.assertRaisesRegex(ValueError, 'duplicate'):
            self.run_conversion()
        self.node_rows[1]['ID'] = 'B'
        self.link_rows[0]['ToNodeID'] = 'absent'
        with self.assertRaisesRegex(ValueError, 'missing endpoint'):
            self.run_conversion()

    def test_reversed_geometry_is_not_silently_corrected(self):
        shapes(self.source / 'A2_LINK.shp', 13,
               [list(reversed(self.points[:2])), self.points[1:]])
        with self.assertRaisesRegex(ValueError, 'direction mismatch'):
            self.run_conversion()

    def test_length_invalid_and_discrepancy(self):
        self.link_rows[0]['Length'] = 'nan'
        with self.assertRaisesRegex(ValueError, 'invalid declared'):
            self.run_conversion()
        self.link_rows[0]['Length'] = '100'
        _, links, _, report = self.run_conversion()
        self.assertEqual(links[0]['link_length'], 100)
        self.assertEqual(len(report['length_warnings']), 1)

    def test_neighbors_are_metadata_only(self):
        self.link_rows[0]['L_LinkID'] = 'BC'
        _, links, _, _ = self.run_conversion()
        self.assertEqual(len(links), 2)
        self.assertEqual(links[0]['left_lane_change_dst_link_idx'], 'BC')
        self.link_rows[0]['L_LinkID'] = 'absent'
        with self.assertRaisesRegex(ValueError, 'invalid neighbor'):
            self.run_conversion()

    def test_wrong_crs_and_corrupt_index_rejected(self):
        prj = self.source / 'A1_NODE.prj'
        prj.write_text(WKT.replace('129', '127.5'))
        with self.assertRaisesRegex(ValueError, 'not UTM52N'):
            self.run_conversion()
        prj.write_text(WKT)
        shx = self.source / 'A2_LINK.shx'
        data = bytearray(shx.read_bytes())
        struct.pack_into('>i', data, 100, 51)
        shx.write_bytes(data)
        with self.assertRaisesRegex(ValueError, 'SHX offset'):
            self.run_conversion()

    def test_existing_output_never_overwritten(self):
        output = Path(self.temp.name) / 'out'
        output.mkdir()
        sentinel = output / 'node_set.json'
        sentinel.write_text('keep me')
        result = subprocess.run([sys.executable, str(Path(converter.__file__)),
                                 '--input', str(self.source), '--output', str(output)],
                                capture_output=True, text=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('refusing overwrite', result.stderr)
        self.assertEqual(sentinel.read_text(), 'keep me')
        self.assertEqual(list(output.iterdir()), [sentinel])


if __name__ == '__main__':
    unittest.main()

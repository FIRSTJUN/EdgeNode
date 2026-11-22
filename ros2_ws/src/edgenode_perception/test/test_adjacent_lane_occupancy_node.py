"""Input/timing isolation for the new JSON-only diagnostic adapter."""
import json
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

from edgenode_perception.adjacent_lane_occupancy_node import AdjacentLaneOccupancyNode


class AdjacentOccupancyNodeTest(unittest.TestCase):
    def node(self):
        return SimpleNamespace(inputs={},receipts={},last_now=None,qualification={},
            core=Mock(qualification_errors=[],evaluate=Mock(return_value=dict(candidates=[dict(occupied_status='CLEAR_OBSERVED',corridor_status='FULL_CORRIDOR_OBSERVED',review_action='STOP',reason=[])]))),
            get_clock=Mock(),count_publishers=Mock(return_value=1),p=lambda key:key,pub=Mock())

    def test_invalid_input_drops_previous_snapshot(self):
        node=self.node()
        AdjacentLaneOccupancyNode.receive(node,'lane',SimpleNamespace(data='{"current_link_id":"a"}'))
        self.assertIn('lane',node.inputs)
        for data in ('NaN','[]','{"value":Infinity}'):
            AdjacentLaneOccupancyNode.receive(node,'lane',SimpleNamespace(data=data))
            self.assertNotIn('lane',node.inputs);self.assertNotIn('lane',node.receipts)

    def test_rewind_and_expired_source_are_unknown(self):
        node=self.node();node.inputs={'occupancy':dict(stamp_s=100.)};node.receipts={'occupancy':1.}
        node.get_clock.return_value.now.return_value.nanoseconds=101_000_000_000
        with patch('edgenode_perception.adjacent_lane_occupancy_node.time.monotonic',return_value=1.):
            AdjacentLaneOccupancyNode.tick(node)
        report=json.loads(node.pub.publish.call_args.args[0].data)
        self.assertEqual(report['candidates'][0]['occupied_status'],'UNKNOWN')
        self.assertFalse(node.core.qualification_errors)
        node.last_now=200.;node.inputs={'occupancy':dict(stamp_s=100.)}
        AdjacentLaneOccupancyNode.tick(node)
        self.assertFalse(node.inputs);self.assertFalse(node.receipts)

    def test_adapter_only_delegates_existing_json(self):
        node=self.node();node.inputs={'lane':{'source':'existing lane diagnostic'},'occupancy':dict(stamp_s=100.)}
        node.receipts={'lane':1.,'occupancy':1.};node.get_clock.return_value.now.return_value.nanoseconds=100_000_000_000
        with patch('edgenode_perception.adjacent_lane_occupancy_node.time.monotonic',return_value=1.):
            AdjacentLaneOccupancyNode.tick(node)
        args=node.core.evaluate.call_args.args
        self.assertIs(args[0],node.inputs['lane']);self.assertIs(args[1],node.inputs['occupancy'])
        self.assertTrue(node.core.evaluate.call_args.kwargs['source_exclusive'])

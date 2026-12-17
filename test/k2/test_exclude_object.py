# Regression tests for motion timing across excluded objects.
import sys
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "klippy"))
from extras.exclude_object import ExcludeObject


class ObjectTimingTests(unittest.TestCase):
    def test_flush_once_per_excluded_region(self):
        config = mock.Mock()
        transform = ExcludeObject(config)
        transform._handle_connect()
        transform.initial_extrusion_moves = 0
        transform.excluded_objects = ["skip"]
        transform._ignore_move = mock.Mock()
        transform._normal_move = mock.Mock()
        flush = transform.toolhead.flush_step_generation
        transform.current_object = "keep"
        transform.move([1., 1., 0., 1.], 20.)
        flush.assert_not_called()
        transform.current_object = "skip"
        for i in range(100):
            transform.move([2., 2., 0., float(i)], 20.)
        flush.assert_called_once_with()
        self.assertEqual(transform._ignore_move.call_count, 100)

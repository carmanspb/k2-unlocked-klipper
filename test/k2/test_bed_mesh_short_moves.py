# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import unittest
from types import SimpleNamespace
from unittest import mock

import test_managed_homing  # Initializes the Klipper test path.
from extras.bed_mesh import BedMesh, MoveSplitter


class ShortMeshMoveTest(unittest.TestCase):
    def test_short_move_matches_splitter_endpoint(self):
        mesh = SimpleNamespace(calc_z=lambda x, y: x * .1 + y * .2)
        config = SimpleNamespace(getfloat=lambda name, default, **kw: default)
        gcode = SimpleNamespace(error=ValueError)
        for end in ([1., 1., .2, 3.], [3., 4., 0., 0.]):
            with self.subTest(end=end):
                start = [0., 0., 0., 0.]
                expected = MoveSplitter(config, gcode)
                expected.initialize(mesh, .05)
                expected.build_move(start, end, .75)
                endpoint = list(expected.split())

                bed = BedMesh.__new__(BedMesh)
                bed.z_mesh = mesh
                bed.splitter = MoveSplitter(config, gcode)
                bed.splitter.initialize(mesh, .05)
                bed.last_position = list(start)
                bed.get_z_factor = lambda z: .75
                bed.toolhead = SimpleNamespace(move=mock.Mock())
                bed.move(list(end), 120.)

                bed.toolhead.move.assert_called_once()
                actual, speed = bed.toolhead.move.call_args.args
                self.assertEqual(speed, 120.)
                self.assertEqual(actual, endpoint)
                self.assertEqual(bed.last_position, end)


if __name__ == '__main__':
    unittest.main()

# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import unittest
from types import SimpleNamespace
from unittest import mock

import test_managed_homing  # Initializes the Klipper test path.
from extras.box_change import BoxChangeEngine, ChangeRequest, FILAMENT_AREA


class PurgePolicyTest(unittest.TestCase):
    def setUp(self):
        self.engine = BoxChangeEngine.__new__(BoxChangeEngine)
        self.engine.purge_loaded = 20.
        self.engine.purge_same = 25.
        self.engine.purge_color = 70.
        self.engine.purge_unknown = 110.
        self.engine.external_confirmed = False
        self.engine.mapping_filename = None
        self.engine.matrix = None
        self.engine._parsed_is_current = lambda: False
        self.engine._print_needs_prime = lambda: True
        self.pending = False
        self.previous = None
        self.identities = {0: ('PLA', 'RED'), 1: ('PLA', 'BLUE'),
                           2: ('PETG', 'BLUE'), 3: ('PLA', 'RED')}
        self.engine.box = SimpleNamespace(
            external_slot=3,
            is_valid_slot=lambda slot: slot in self.identities,
            is_physical_slot=lambda slot: slot in (0, 1, 2),
            hotend_feed_pending=lambda slot: self.pending,
            hotend_filament=lambda: self.previous,
            filament_identity=lambda slot: self.identities[slot],
        )

    def length(self, source, target):
        return self.engine._purge_plan(source, target, True)[0]

    def test_loaded_cfs_gets_short_chute_purge_after_restart(self):
        self.assertEqual(self.length(0, 0), 20.)

    def test_reloaded_same_filament_is_distinct_from_loaded_path(self):
        self.pending = True
        self.previous = {'slot': 0, 'material': 'PLA', 'color': 'RED'}
        self.assertEqual(self.length(0, 0), 25.)

    def test_known_color_and_material_changes(self):
        self.previous = {'slot': 0, 'material': 'PLA', 'color': 'RED'}
        self.assertEqual(self.length(0, 1), 70.)
        self.assertEqual(self.length(0, 2), 110.)

    def test_unknown_previous_filament_uses_conservative_purge(self):
        self.assertEqual(self.length(-1, 1), 110.)

    def test_slicer_matrix_precedes_policy_and_converts_volume(self):
        self.engine.matrix = [[0., 120.], [100., 0.]]
        self.engine._parsed_is_current = lambda: True
        self.assertAlmostEqual(self.length(0, 1), 120. / FILAMENT_AREA)

    def test_external_spool_is_unconfirmed_after_restart(self):
        self.previous = {'slot': 3, 'material': 'PLA', 'color': 'RED'}
        self.assertEqual(self.length(3, 3), 110.)
        self.engine.external_confirmed = True
        self.assertEqual(self.length(3, 3), 20.)

    def test_explicit_manual_purge_prepares_already_loaded_slot(self):
        engine = self.engine
        engine._check_abort = mock.Mock()
        engine._target_ready = lambda *args: True
        engine._same_slot_material_changed = lambda *args: False
        engine._print_needs_prime = lambda: False
        engine._capture_service_origin = mock.Mock()
        engine._commit_loaded_slot = mock.Mock()
        engine._op_step = mock.Mock()
        engine._info = mock.Mock()
        engine._slot_label = lambda *args: 'slot 0'
        engine._prepare_filament = mock.Mock(return_value=True)
        engine._purge_temperature = lambda *args: 210.
        engine.box.activate_tracking = mock.Mock()
        engine.box.fault_generation = 0
        request = ChangeRequest(
            target=0, source=0, flush=True, print_context=False,
            chute_flush_volume=100. * FILAMENT_AREA,
        )
        live = SimpleNamespace(loaded_slot=0)
        engine._execute(None, request, live, 0, False)
        engine._prepare_filament.assert_called_once()


if __name__ == '__main__':
    unittest.main()

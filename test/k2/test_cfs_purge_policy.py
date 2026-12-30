# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import test_managed_homing  # Initializes the Klipper test path.
from extras.box_change import BoxChangeEngine, ChangeRequest, FILAMENT_AREA


class PurgePolicyTest(unittest.TestCase):
    def setUp(self):
        self.engine = BoxChangeEngine.__new__(BoxChangeEngine)
        self.engine.flush_multiplier = 1.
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
        self.assertAlmostEqual(self.length(1, 0), 100. / FILAMENT_AREA)

    def test_plain_sd_tool_change_detects_tower_purge_in_its_own_block(self):
        engine = self.engine
        engine.active_tool = 0
        engine.purge_in_prime_tower = True
        engine._parsed_is_current = lambda: True
        engine._print_needs_prime = lambda: False
        start = "; CP TOOLCHANGE START\n; WIPE_TOWER_START\n"
        end = "; WIPE_TOWER_END\n; CP TOOLCHANGE END\n"
        moves = "; CP TOOLCHANGE WIPE\nG1 X42 Y15 E0.34\n"
        command = mock.Mock()
        command.get_commandline.return_value = "T1"
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "print.gcode"
            sd = SimpleNamespace(
                current_file=SimpleNamespace(name=path), dispatch_line="T1",
                file_position=len(start), is_cmd_from_sd=lambda: True,
            )
            engine.printer = SimpleNamespace(lookup_object=lambda name: sd)
            for code, expected in (
                (start + "T1\n" + moves + end, True),
                (start + "T1\n" + end, False),
                (start + "T1\n; CP TOOLCHANGE WIPE\nG1 X42 E-0.3\n" + end,
                 False),
                (start + "T1\nT0\n" + moves + end, False),
                (start + "T1\n" + end + start + moves + end, False),
            ):
                with self.subTest(code=code):
                    path.write_text(code)
                    self.assertEqual(
                        engine._file_tool_change_purges_in_tower(command, 1),
                        expected,
                    )
            path.write_text(start + "T1\n" + moves + end)
            engine._print_needs_prime = lambda: True
            self.assertFalse(
                engine._file_tool_change_purges_in_tower(command, 1)
            )
            engine._print_needs_prime = lambda: False
            sd.is_cmd_from_sd = lambda: False
            self.assertFalse(
                engine._file_tool_change_purges_in_tower(command, 1)
            )

    def test_tower_purge_keeps_chute_fallback_and_explicit_volume(self):
        engine = self.engine
        self.previous = {'slot': 0, 'material': 'PLA', 'color': 'RED'}
        request = ChangeRequest(1, 0, True, True, source_tool=0, target_tool=1)
        self.assertEqual(engine._chute_purge_plan(0, 1, True, request)[0], 70.)
        request.purge_in_prime_tower = True
        self.assertFalse(engine._will_purge(request, 0, 1))
        request.source_tool = None
        self.assertEqual(engine._chute_purge_plan(0, 1, True, request)[0], 70.)
        request.source_tool = 0
        request.chute_flush_volume = 30.
        engine.flush_multiplier = 1.25
        length, _ = engine._chute_purge_plan(0, 1, True, request)
        self.assertAlmostEqual(length * FILAMENT_AREA, 37.5)

    def test_external_start_and_reload_compare_hotend_history(self):
        self.previous = {'slot': 3, 'material': 'PLA', 'color': 'RED'}
        for pending in (False, True):
            self.pending = pending
            for material, color, expected in (
                    ('PLA', 'RED', 25.), ('PLA', 'BLUE', 70.),
                    ('PETG', 'RED', 110.), ('PLA', '', 110.)):
                with self.subTest(pending=pending, material=material,
                                  color=color):
                    self.identities[3] = (material, color)
                    self.assertEqual(self.length(3, 3), expected)

    def test_external_start_without_history_needs_full_purge(self):
        self.assertEqual(self.length(3, 3), 110.)

    def test_confirmed_loaded_external_gets_short_purge(self):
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

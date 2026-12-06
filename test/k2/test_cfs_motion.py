# Service motion-state restoration must not silently fail.
# Copyright (C) 2026 Simon Petkov <219259732+carmanspb@users.noreply.github.com>
# This file may be distributed under the terms of the GNU GPLv3 license.
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
from extras.motion_limits import saved_motion
from test_managed_homing import EventPrinter


class ServiceMotionTests(unittest.TestCase):
    def setUp(self):
        self.printer = EventPrinter()
        self.printer.objects['toolhead'].get_status.return_value = {
            'max_velocity': 300., 'max_accel': 3000.,
            'minimum_cruise_ratio': .5, 'square_corner_velocity': 5.}

        def command(text):
            if text.startswith('RESTORE_GCODE_STATE'):
                raise RuntimeError('state restore failed')

        self.printer.gcode.run_script_from_command.side_effect = command

    def test_restore_failure_turns_success_into_shutdown_and_error(self):
        with self.assertRaisesRegex(RuntimeError, 'state restore failed'):
            with saved_motion(self.printer, self.printer.gcode, 'test_service'):
                pass
        self.assertIn('restore service motion', self.printer.shutdown)

    def test_restore_failure_preserves_original_operation_error(self):
        with self.assertRaisesRegex(ValueError, 'original operation error'):
            with saved_motion(self.printer, self.printer.gcode, 'test_service'):
                raise ValueError('original operation error')
        self.assertIn('restore service motion', self.printer.shutdown)

    def test_service_extrusion_uses_native_limits_and_restores_flow(self):
        from types import SimpleNamespace
        from unittest import mock
        from extras.box_change import BoxChangeEngine
        from extras.gcode_move import GCodeMove
        from gcode import GCodeCommand
        from kinematics.extruder import PrinterExtruder

        for flow in (.5, 1.5):
            native = GCodeMove.__new__(GCodeMove)
            native.last_position = [0.] * 4
            native.base_position = [0.] * 4
            native.homing_position = [0.] * 4
            native.absolute_coord = native.allow_absolute_extrude = True
            native.extrude_factor = flow
            native.speed_factor, native.speed = 1. / 60., 25.
            native.saved_states = {}
            native.axis_map = dict(zip('XYZE', range(4)))
            extruder = PrinterExtruder.__new__(PrinterExtruder)
            extruder.printer = self.printer
            extruder.heater = SimpleNamespace(can_extrude=True)
            extruder.max_e_dist = 50.
            extruder.max_e_velocity, extruder.max_e_accel = 100., 1000.
            self.printer.objects['extruder'] = extruder
            physical = []

            def move(position, speed):
                delta = position[3] - sum(physical)
                candidate = SimpleNamespace(
                    axes_d=[0., 0., 0., delta], axes_r=[0., 0., 0., 1.],
                    limit_speed=lambda *args: None)
                extruder.check_move(candidate, 3)
                physical.append(delta)

            native.move_with_transform = move
            gcode = self.printer.gcode

            def script(text):
                for line in text.splitlines():
                    words = line.split()
                    command = words[0]
                    if command == 'SET_VELOCITY_LIMIT':
                        continue
                    if command == '_RETRACT_WIPE':
                        native.extrude_factor = 1.
                        raise RuntimeError('cleaning failed')
                    params = dict(word.split('=', 1) if '=' in word
                                  else (word[0], word[1:])
                                  for word in words[1:])
                    gcmd = GCodeCommand(gcode, command, line, params, False)
                    getattr(native, 'cmd_' + command)(gcmd)

            gcode.run_script_from_command.side_effect = script
            engine = BoxChangeEngine.__new__(BoxChangeEngine)
            engine.printer, engine.gcode = self.printer, gcode
            engine.box = SimpleNamespace(fault_generation=0)
            engine._check_abort = mock.Mock()
            engine._relative_extrude('test_flow', 125., 1200.)
            self.assertEqual(physical, [50., 50., 25.])
            self.assertEqual(native.extrude_factor, flow)
            self.assertTrue(native.allow_absolute_extrude)

            self.assertFalse(engine._runout_retract_wipe())
            self.assertEqual(native.extrude_factor, flow)
            self.assertTrue(native.allow_absolute_extrude)

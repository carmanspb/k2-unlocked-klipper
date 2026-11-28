# Service motion-state restoration must not silently fail.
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

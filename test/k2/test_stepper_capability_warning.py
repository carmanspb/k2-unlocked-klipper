# Copyright (C) 2026 Simon Petkov <219259732+carmanspb@users.noreply.github.com>
# This file may be distributed under the terms of the GNU GPLv3 license.
from pathlib import Path
import sys
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
import stepper


class StepperCapabilityWarningTests(unittest.TestCase):
    def test_warn_only_when_both_edges_are_requested_and_unavailable(self):
        cases = (
            (False, None, {}, False, False),
            (True, 2.e-6, {}, False, False),
            (True, 1.e-7, {}, True, False),
            (True, 1.e-7, {'STEPPER_OPTIMIZED_UNSTEP': 1}, False, False),
            (True, 1.e-7, {'STEPPER_BOTH_EDGE': 1}, False, True),
            (True, 1.e-7, {'STEPPER_STEP_BOTH_EDGE': 1}, False, True),
        )
        for requested, duration, constants, warning, enabled in cases:
            with self.subTest(requested=requested, duration=duration,
                              constants=constants):
                motor = stepper.MCU_stepper.__new__(stepper.MCU_stepper)
                motor._mcu = mcu = mock.Mock()
                motor._req_step_both_edge = requested
                motor._step_both_edge = False
                motor._step_pulse_duration = duration
                motor._invert_step = False
                motor._oid, motor._step_pin, motor._dir_pin = 1, 'PA0', 'PA1'
                motor._stepqueue = mock.Mock()
                mcu.get_constants.return_value = constants
                mcu.seconds_to_clock.side_effect = lambda t: round(t * 100e6)
                configfile = mcu.get_printer().lookup_object.return_value
                with mock.patch.object(stepper.chelper, 'get_ffi',
                                       return_value=(None, mock.Mock())):
                    motor._build_config()
                self.assertEqual(motor.get_pulse_duration()[1], enabled)
                ticks = 0 if enabled and 'STEPPER_BOTH_EDGE' in constants else (
                    round((duration if duration is not None else 2.e-6) * 100e6)
                )
                self.assertEqual(mcu.add_config_cmd.call_args_list[0].args[0],
                                 'config_stepper oid=1 step_pin=PA0 '
                                 'dir_pin=PA1 '
                                 'invert_step=%d step_pulse_ticks=%d'
                                 % (-1 if enabled else 0, ticks))
                if warning:
                    configfile.deprecate_mcu_code.assert_called_once_with(
                        mcu, 'STEPPER_STEP_BOTH_EDGE')
                else:
                    configfile.deprecate_mcu_code.assert_not_called()

# Independent speed controls for automatic K2 toolhead fans.
# This file may be distributed under the terms of the GNU GPLv3 license.
from pathlib import Path
import sys
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
from extras import fan


class AutomaticFanSpeedTests(unittest.TestCase):
    def test_independent_speed_and_reset_preserve_other_fan(self):
        printer = mock.Mock()
        printer.get_reactor.return_value.monotonic.return_value = 10.0
        controls = {}
        for name in ('heatbreak_fan', 'extruder_motor_fan'):
            config = mock.Mock()
            kind = ('heater_fan' if name == 'heatbreak_fan'
                    else 'controller_fan')
            config.get_name.return_value = kind + ' ' + name
            config.get_printer.return_value = printer
            control = fan.AutomaticFanSpeedControl()
            control.printer = printer
            control.fan_speed = 1.0
            control.callback = mock.Mock()
            control.register_speed_command(config)
            controls[name] = control
        selectors = [call.args[2] for call in printer.lookup_object(
            'gcode').register_mux_command.call_args_list]
        self.assertEqual(selectors,
                         ['heatbreak_fan', 'extruder_motor_fan'])

        gcmd = mock.Mock()
        gcmd.get_int.return_value = 0
        gcmd.get_float.return_value = 0.6
        controls['heatbreak_fan'].cmd_SET_AUTOMATIC_FAN_SPEED(gcmd)
        self.assertEqual(controls['heatbreak_fan'].fan_speed, 0.6)
        self.assertEqual(controls['extruder_motor_fan'].fan_speed, 1.0)
        controls['heatbreak_fan'].callback.assert_called_once_with(10.0)
        controls['extruder_motor_fan'].callback.assert_not_called()

        gcmd.get_int.return_value = 1
        controls['heatbreak_fan'].cmd_SET_AUTOMATIC_FAN_SPEED(gcmd)
        self.assertEqual(controls['heatbreak_fan'].fan_speed, 1.0)
        self.assertEqual(controls['heatbreak_fan'].callback.call_count, 2)

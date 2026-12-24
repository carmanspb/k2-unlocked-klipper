import unittest
from unittest import mock

import test_managed_homing  # Initializes the Klipper test path.
import gcode
from extras import idle_timeout
from extras.display_status import DisplayStatus


class IdleTimeoutNoticeTests(unittest.TestCase):
    def setUp(self):
        self.console = mock.Mock()
        self.gcode = gcode.GCodeDispatch.__new__(gcode.GCodeDispatch)
        self.gcode.output_callbacks = [self.console]
        self.gcode.register_command = mock.Mock()
        self.gcode.run_script = mock.Mock()
        self.gcode.get_mutex = mock.Mock()
        self.gcode.get_mutex.return_value.test.return_value = False
        self.printer = mock.Mock()
        self.printer.is_shutdown.return_value = False
        self.printer.lookup_object.return_value = self.gcode
        self.config = mock.Mock()
        self.config.get_printer.return_value = self.printer

    def start_timer(self, timeout, script, custom_gcode=None):
        self.config.getfloat.return_value = timeout
        self.config.get.return_value = custom_gcode
        template = self.printer.load_object.return_value.load_template
        template.return_value.render.return_value = script
        timer = idle_timeout.IdleTimeout(self.config)
        timer.state = 'Ready'
        timer.toolhead = mock.Mock()
        return timer

    def test_default_actions_report_timeout_in_console_and_log(self):
        script = 'TURN_OFF_HEATERS\nM84'
        timer = self.start_timer(600., script)
        timer.toolhead.check_busy.return_value = (0., 599., True)
        self.assertEqual(timer.timeout_handler(599.), 600.)
        self.console.assert_not_called()
        self.gcode.run_script.assert_not_called()

        timer.toolhead.check_busy.return_value = (0., 600., True)
        with self.assertLogs(level='INFO') as logs:
            self.assertIs(timer.timeout_handler(600.), timer.reactor.NEVER)

        self.gcode.run_script.assert_called_once_with(script)
        message = ('Printer idle timeout reached (600 seconds). Disabled '
                   'motors and turned off any configured heaters.')
        self.console.assert_called_once_with('// ' + message)
        self.assertEqual(logs.records[0].getMessage(), message)
        self.assertEqual(timer.state, 'Idle')

    def test_paused_timeout_reports_nozzle_only_and_expires(self):
        display = DisplayStatus(self.config)
        self.printer.lookup_object.side_effect = {
            'gcode': self.gcode, 'display_status': display, 'box': None
        }.get
        script = 'M104 S0\nREPORT_IDLE_TIMEOUT ACTION=idle_paused'
        timer = self.start_timer(900., script,
                                 custom_gcode='_HANDLE_IDLE_TIMEOUT')
        timer.reactor.monotonic.return_value = 900.
        timer.toolhead.check_busy.return_value = (0., 900., True)
        command = mock.Mock()
        command.get.return_value = 'idle_paused'
        self.gcode.run_script.side_effect = (
            lambda _: timer.cmd_REPORT_IDLE_TIMEOUT(command))

        timer.timeout_handler(900.)

        self.console.assert_called_once_with(
            '// Printer idle timeout reached (900 seconds). '
            'Turned off the nozzle heater. It will reheat on resume.')
        self.assertEqual(display.get_activity(900.)['phase'], 'idle_paused')
        self.assertIsNone(display.get_activity(915.))

    def test_custom_actions_report_only_what_ran(self):
        script = 'M117 Idle'
        timer = self.start_timer(12.5, script, custom_gcode=script)
        timer.toolhead.check_busy.return_value = (0., 12.5, True)
        self.gcode.run_script.side_effect = lambda _: setattr(
            timer, 'idle_timeout', 30.)
        timer.timeout_handler(12.5)

        self.gcode.run_script.assert_called_once_with(script)
        self.console.assert_called_once_with(
            '// Printer idle timeout reached (12.5 seconds). '
            'Ran configured idle actions.')

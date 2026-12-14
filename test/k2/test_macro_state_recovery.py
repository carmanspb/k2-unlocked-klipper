"""Exercise opt-in macro state restoration through G-code dispatch."""

import configparser
import unittest

from configfile import ConfigWrapper
from extras import gcode_macro
from gcode import GCodeDispatch
from test_managed_homing import EventPrinter


class MacroStateRecoveryTests(unittest.TestCase):
    def setUp(self):
        printer = self.printer = EventPrinter()
        printer.config_error = RuntimeError
        printer.get_start_args = lambda: {}
        self.gcode = GCodeDispatch(printer)
        printer.objects['gcode'] = self.gcode
        parser = self.parser = configparser.RawConfigParser()
        parser.add_section('gcode_macro')
        printer.objects['gcode_macro'] = gcode_macro.PrinterGCodeMacro(
            ConfigWrapper(printer, parser, {}, 'gcode_macro'))
        self.state = {'absolute': False, 'extrude_absolute': True,
                      'speed_factor': .75}
        self.saved = {}
        self.commands = []

        def save(command):
            self.commands.append('save')
            self.saved[command.get('NAME')] = dict(self.state)

        def restore(command):
            self.commands.append('restore')
            self.state.update(self.saved[command.get('NAME')])

        def change(command):
            self.commands.append('change')
            self.state.update(absolute=True, extrude_absolute=False,
                              speed_factor=1.)

        def fail(command):
            self.commands.append('fail')
            raise command.error('injected motion failure')

        for name, handler in [('SAVE_GCODE_STATE', save),
                              ('RESTORE_GCODE_STATE', restore),
                              ('CHANGE_STATE', change), ('FAIL', fail)]:
            self.gcode.register_command(name, handler)
        self.gcode.gcode_handlers = self.gcode.ready_gcode_handlers

    def load_macro(self, body, preserve=True):
        name = 'gcode_macro TEST_MACRO'
        self.parser.add_section(name)
        self.parser.set(name, 'gcode', body)
        if preserve:
            self.parser.set(name, 'preserve_gcode_state', 'True')
        macro = gcode_macro.GCodeMacro(
            ConfigWrapper(self.printer, self.parser, {}, name))
        return macro

    def test_state_is_restored_after_command_failure(self):
        self.load_macro('CHANGE_STATE\nFAIL')
        original = dict(self.state)
        with self.assertRaisesRegex(Exception, 'injected motion failure'):
            self.gcode.run_script_from_command('TEST_MACRO')
        self.assertEqual(self.commands, ['save', 'change', 'fail', 'restore'])
        self.assertEqual(self.state, original)
        self.assertIsNone(self.printer.shutdown)

    def test_state_is_restored_on_success(self):
        self.load_macro('CHANGE_STATE')
        original = dict(self.state)
        self.gcode.run_script_from_command('TEST_MACRO')
        self.assertEqual(self.commands, ['save', 'change', 'restore'])
        self.assertEqual(self.state, original)

    def test_ordinary_macros_do_not_save_state(self):
        self.load_macro('CHANGE_STATE', preserve=False)
        self.gcode.run_script_from_command('TEST_MACRO')
        self.assertEqual(self.commands, ['change'])
        self.assertTrue(self.state['absolute'])

    def test_restore_failure_shuts_down_and_preserves_original_error(self):
        self.gcode.register_command('RESTORE_GCODE_STATE', None)

        def restore_fails(command):
            raise command.error('restore failed')

        self.gcode.register_command('RESTORE_GCODE_STATE', restore_fails)
        self.load_macro('CHANGE_STATE\nFAIL')
        with self.assertRaisesRegex(Exception, 'injected motion failure'):
            self.gcode.run_script_from_command('TEST_MACRO')
        self.assertIn('Could not restore G-code state', self.printer.shutdown)


if __name__ == '__main__':
    unittest.main()

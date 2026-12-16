# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import unittest
from unittest import mock

import test_managed_homing  # Initializes the Klipper test path.
import gcode


class FastMoveParserTest(unittest.TestCase):
    def parse(self, line, fast):
        dispatch = gcode.GCodeDispatch.__new__(gcode.GCodeDispatch)
        commands = []
        handler = lambda cmd: commands.append((
            cmd.get_command(), cmd.get_commandline(),
            cmd.get_command_parameters()))
        dispatch.gcode_handlers = {'G0': handler, 'G1': handler}
        dispatch.cmd_default = handler
        dispatch.respond_info = mock.Mock()
        dispatch.respond_raw = mock.Mock()
        dispatch.printer = mock.Mock()
        with mock.patch.object(gcode, '_FAST_MOVE_MATCH',
                               (gcode._FAST_MOVE_MATCH if fast
                                else lambda _: None)):
            dispatch._process_commands([line], need_ack=False)
        return commands

    def test_silent_command_error_sends_event_without_console_error(self):
        dispatch = gcode.GCodeDispatch.__new__(gcode.GCodeDispatch)
        dispatch.gcode_handlers = {
            'G28': lambda _cmd: (_ for _ in ()).throw(
                gcode.SilentCommandError('Bed debris detected'))}
        dispatch.cmd_default = mock.Mock()
        dispatch._respond_error = mock.Mock()
        dispatch.respond_raw = mock.Mock()
        dispatch.printer = mock.Mock()
        dispatch._process_commands(['G28'])
        dispatch._respond_error.assert_not_called()
        dispatch.printer.send_event.assert_called_once_with(
            'gcode:command_error')

    def test_plain_moves_match_general_parser(self):
        for line in ('G1', 'G1 X1', 'G0 X-1.5 Y+2 E.5 F1200',
                     'G1  X1   X2', 'G1 X1 ; comment'):
            with self.subTest(line=line):
                self.assertEqual(self.parse(line, True),
                                 self.parse(line, False))


if __name__ == '__main__':
    unittest.main()

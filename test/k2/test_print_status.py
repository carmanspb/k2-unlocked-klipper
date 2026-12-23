"""Printer-owned display text follows real file and preparation boundaries."""

from types import SimpleNamespace
import unittest
from unittest import mock

from test_managed_homing import EventPrinter
from test_thermal_supervision import config_for
from extras.display_status import DisplayStatus, activity
from extras.print_stats import PrintStats


class PrintStatusTests(unittest.TestCase):
    def setUp(self):
        self.printer = EventPrinter()
        self.printer.reactor = mock.Mock()
        self.printer.reactor.monotonic.return_value = 10.
        move = self.printer.objects['gcode_move'] = mock.Mock()
        move.get_status.return_value = {
            'position': SimpleNamespace(e=0.), 'extrude_factor': 1.}
        self.display = DisplayStatus(config_for(self.printer, 'display_status'))
        self.printer.objects['display_status'] = self.display
        self.stats = PrintStats(config_for(self.printer, 'print_stats'))
        self.stats.set_current_file('folder/my "part".gcode')

    def message(self):
        return self.display.get_status(10.)['message']

    def test_starting_message_is_replaced_by_preparation_not_restored(self):
        self.stats.note_start()
        self.assertEqual(self.stats.state, 'printing')
        self.assertEqual(self.message(),
                         'Starting print: folder/my "part".gcode')
        with activity(self.printer, 'homing'):
            self.assertEqual(self.message(), 'Homing')
        self.assertIsNone(self.message())
        self.stats.cmd_REPORT_PRINTING(mock.Mock())
        self.assertEqual(self.message(), 'Printing: folder/my "part".gcode')

    def test_pause_resume_and_finish_keep_filename_and_replace_old_text(self):
        self.stats.note_start()
        self.stats.cmd_REPORT_PRINTING(mock.Mock())
        with activity(self.printer, 'parking_toolhead'):
            self.stats.note_pause()
            self.assertEqual(self.message(), 'Parking toolhead')
        self.assertEqual(self.message(), 'Print paused: folder/my "part".gcode')
        self.stats.note_start()
        self.assertEqual(self.message(), 'Printing: folder/my "part".gcode')
        self.stats.note_complete()
        self.assertEqual(self.message(),
                         'Print finished: folder/my "part".gcode')
        self.stats.reset()
        self.assertIsNone(self.message())

    def test_cancel_and_failure_are_reported_without_a_touchscreen(self):
        for finish, args, label in (
                (self.stats.note_cancel, (), 'Print cancelled'),
                (self.stats.note_error, ('Read failed',), 'Print failed')):
            with self.subTest(label=label):
                self.stats.note_start()
                finish(*args)
                self.assertEqual(self.message(),
                                 label + ': folder/my "part".gcode')
        self.assertEqual(self.stats.error_message, 'Read failed')

    def test_preparation_report_does_not_override_paused_or_cancelled_job(self):
        self.stats.note_start()
        self.stats.note_pause()
        self.stats.cmd_REPORT_PRINTING(mock.Mock())
        self.assertTrue(self.message().startswith('Print paused:'))
        self.stats.note_cancel()
        self.stats.cmd_REPORT_PRINTING(mock.Mock())
        self.assertTrue(self.message().startswith('Print cancelled:'))

    def test_display_status_is_optional(self):
        del self.printer.objects['display_status']
        self.stats.note_start()
        self.stats.cmd_REPORT_PRINTING(mock.Mock())
        self.stats.note_complete()
        self.assertEqual(self.stats.state, 'complete')

    def test_resume_during_preparation_does_not_announce_model_printing(self):
        self.stats.note_start()
        self.stats.note_pause()
        self.stats.note_start()
        self.assertEqual(self.message(),
                         'Resuming print: folder/my "part".gcode')
        with activity(self.printer, 'cleaning_nozzle'):
            self.assertEqual(self.message(), 'Cleaning nozzle')
        self.assertIsNone(self.message())
        self.stats.cmd_REPORT_PRINTING(None)
        self.assertEqual(self.message(), 'Printing: folder/my "part".gcode')

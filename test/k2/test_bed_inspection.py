# Bed inspection contract and interruption tests; no printer hardware is used.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import unittest
from unittest import mock

from test_managed_homing import EventPrinter
from test_thermal_supervision import config_for
from extras.bed_inspection import load_config


class BedInspectionTests(unittest.TestCase):
    def setUp(self):
        self.printer = EventPrinter()
        self.printer.command_error = RuntimeError
        self.printer.objects['webhooks'] = mock.Mock()
        self.printer.objects['homing'] = mock.Mock(active_hmove=None)
        self.inspection = load_config(config_for(
            self.printer, 'bed_inspection', {}))

    def request(self):
        request = mock.Mock()
        request.error.side_effect = RuntimeError
        return request

    def test_agent_events_bracket_rise_without_ready_handshake(self):
        calls = []
        self.printer.objects["gcode"].run_script_from_command.side_effect = (
            lambda command: calls.append(command))
        self.printer.objects["webhooks"].call_remote_method.side_effect = (
            lambda method: calls.append(method))
        active = self.inspection.start_bed_rise()
        self.assertEqual(calls[:2], ["SET_PIN PIN=chamber_led VALUE=1",
                                     "print_watch.bed_rise_start"])
        self.inspection.begin_monitored_rise(active)
        self.assertTrue(self.inspection.rising)
        self.inspection.finish_monitored_rise(active)
        self.inspection.end_bed_rise(active)
        self.assertFalse(self.inspection.active)
        self.assertEqual(
            self.printer.objects['webhooks'].call_remote_method.call_args_list,
            [mock.call('print_watch.bed_rise_start'),
             mock.call('print_watch.bed_rise_end')])

    def test_missing_agent_does_not_block_homing(self):
        webhooks = self.printer.objects['webhooks']
        webhooks.call_remote_method.side_effect = RuntimeError('no listener')
        active = self.inspection.start_bed_rise()
        self.inspection.begin_monitored_rise(active)
        self.inspection.finish_monitored_rise(active)
        self.inspection.end_bed_rise(active)
        self.assertFalse(self.inspection.active)

    def test_empty_debris_report_stops_rise_and_shows_retry_prompt(self):
        active = self.inspection.start_bed_rise()
        self.inspection.begin_monitored_rise(active)
        homing = self.printer.objects['homing']
        homing.active_hmove = object()
        request = self.request()
        self.inspection._handle_debris(request)
        request.send.assert_called_with(
            {'accepted': True, 'stop_requested': True})
        request.get_float.assert_not_called()
        homing.request_homing_abort.assert_called_once_with(
            'Bed debris detected; clear the bed and retry homing',
            detail={'source': 'bed_inspection'}, keep_z_enabled=True)
        gcode = self.printer.objects['gcode']
        gcode.respond_info.assert_called_once_with(
            'Bed debris detected; clear the bed and retry homing')
        self.assertEqual(
            [call.args[0] for call in gcode.respond_raw.call_args_list],
            ['// action:prompt_begin Bed debris detected',
             ('// action:prompt_text Remove the object from the bed before'
              ' retrying homing.'),
             ('// action:prompt_button Retry homing|'
              'RETRY_BED_INSPECTION|primary'),
             '// action:prompt_show'])
        with self.assertRaisesRegex(RuntimeError, 'Bed debris'):
            self.inspection.require_clear()
        self.inspection.end_bed_rise(active)
        self.inspection.cmd_RETRY_BED_INSPECTION(mock.Mock())
        gcode.respond_raw.assert_any_call('// action:prompt_end')
        gcode.run_script_from_command.assert_called_with('G28')

    def test_result_outside_active_window_is_ignored(self):
        request = self.request()
        self.inspection._handle_debris(request)
        request.send.assert_called_with({'accepted': False})
        self.assertFalse(self.inspection.blocked)


if __name__ == '__main__':
    unittest.main()

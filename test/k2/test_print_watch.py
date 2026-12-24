# Print-watch lifecycle and interruption tests; no hardware is used.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import unittest
from contextlib import nullcontext
from types import SimpleNamespace
from unittest import mock

from test_managed_homing import EventPrinter
from test_thermal_supervision import config_for
from extras.print_watch import load_config
from extras.pause_resume import PauseResume


class PrintWatchTests(unittest.TestCase):
    def setUp(self):
        self.printer = EventPrinter()
        self.printer.command_error = RuntimeError
        self.printer.objects['webhooks'] = mock.Mock()
        self.printer.objects['homing'] = mock.Mock(active_hmove=None)
        self.printer.objects['print_stats'] = mock.Mock(state='printing')
        self.printer.objects['gcode'].get_mutex.return_value = nullcontext()
        pause = self.printer.objects['pause_resume']
        pause.is_paused = False
        pause.pause_command_sent = False
        pause.send_pause_command.side_effect = (
            lambda: setattr(pause, 'pause_command_sent', True))
        self.inspection = load_config(config_for(
            self.printer, 'print_watch', {}))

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
             ('// action:prompt_button Cancel homing|'
              'CANCEL_BED_INSPECTION|error'),
             '// action:prompt_show'])
        with self.assertRaisesRegex(RuntimeError, 'Bed debris'):
            self.inspection.require_clear()
        self.inspection.end_bed_rise(active)
        self.inspection.cmd_RETRY_BED_INSPECTION(mock.Mock())
        gcode.respond_raw.assert_any_call('// action:prompt_end')
        gcode.run_script_from_command.assert_called_with('G28')

    def test_cancel_bed_inspection_dismisses_without_motion_or_resume(self):
        active = self.inspection.start_bed_rise()
        self.inspection._block("Bed debris")
        self.inspection.end_bed_rise(active)
        gcode = self.printer.objects['gcode']
        gcode.run_script_from_command.reset_mock()
        self.printer.objects['homing'].reset_mock()
        self.inspection.cmd_CANCEL_BED_INSPECTION(mock.Mock())
        self.assertFalse(self.inspection.blocked)
        self.assertIsNone(self.inspection.reason)
        self.inspection.require_clear()
        gcode.respond_raw.assert_called_with('// action:prompt_end')
        gcode.run_script_from_command.assert_not_called()
        self.assertEqual(self.printer.objects['homing'].method_calls, [])
        self.assertFalse(self.inspection.active)
        # A stale button must not close a later unrelated prompt.
        gcode.respond_raw.reset_mock()
        self.inspection.cmd_CANCEL_BED_INSPECTION(mock.Mock())
        gcode.respond_raw.assert_not_called()

    def test_cancel_waits_for_inspection_cleanup(self):
        self.inspection.active = self.inspection.blocked = True
        command = mock.Mock()
        command.error.side_effect = lambda message: RuntimeError(message)
        with self.assertRaisesRegex(RuntimeError, 'Wait for bed inspection'):
            self.inspection.cmd_CANCEL_BED_INSPECTION(command)
        self.assertTrue(self.inspection.blocked)
        self.printer.objects['gcode'].respond_raw.assert_not_called()

    def test_cancel_cannot_release_suspended_print_start(self):
        self.inspection.blocked = True
        sd = self.printer.objects['virtual_sdcard'] = mock.Mock(
            bed_inspection_retry_pending=True)
        command = mock.Mock()
        command.error.side_effect = lambda message: RuntimeError(message)
        with self.assertRaisesRegex(RuntimeError, 'Cancel the print'):
            self.inspection.cmd_CANCEL_BED_INSPECTION(command)
        self.assertTrue(self.inspection.blocked)
        sd.retry_bed_inspection.assert_not_called()
        self.printer.objects['gcode'].respond_raw.assert_not_called()

    def test_debris_cancel_dismisses_job_controls_but_keeps_block(self):
        sd = self.printer.objects["virtual_sdcard"] = mock.Mock(
            bed_inspection_retry_pending=True)
        sd.is_dispatching_print_start.return_value = True
        self.inspection._block("Bed debris")
        raw = self.printer.objects["gcode"].respond_raw
        raw.assert_any_call("// action:prompt_button Retry and continue|"
                            "RETRY_BED_INSPECTION|primary")
        raw.assert_any_call("// action:prompt_button Cancel print|"
                            "CANCEL_PRINT|error")
        self.assertTrue(self.inspection.get_status(0.)["startup_retry_pending"])
        sd.bed_inspection_retry_pending = False
        self.printer.send_event("pause_resume:cancelled")
        raw.assert_called_with("// action:prompt_end")
        status = self.inspection.get_status(0.)
        self.assertFalse(status["startup_retry_pending"])
        self.assertTrue(self.inspection.blocked)
        sd.retry_bed_inspection.assert_not_called()

    def test_confirm_debris_retries_suspended_startup(self):
        self.inspection.blocked = True
        sd = self.printer.objects['virtual_sdcard'] = mock.Mock(
            bed_inspection_retry_pending=True)
        self.inspection.cmd_RETRY_BED_INSPECTION(mock.Mock())
        sd.retry_bed_inspection.assert_called_once()
        self.assertFalse(self.inspection.blocked)
        gcode = self.printer.objects['gcode']
        gcode.run_script_from_command.assert_not_called()

    def test_alert_keeps_its_prompt_when_parking_fails_after_pause(self):
        self.inspection.cmd_PRINT_WATCH_START(mock.Mock())
        pause = self.printer.objects['pause_resume']

        def pause_then_fail(command):
            self.assertEqual(command, 'PAUSE')
            pause.is_paused = True
            raise RuntimeError("Parking failed")

        gcode = self.printer.objects['gcode']
        gcode.run_script_from_command.side_effect = pause_then_fail
        self.inspection._current_flow_event = mock.Mock(return_value=True)
        for no_extrusion in (False, True):
            with self.subTest(no_extrusion=no_extrusion):
                self.inspection._request_pause(self.request(), no_extrusion)
                self.printer.reactor.callbacks.pop()(0.)
                self.assertTrue(self.inspection.pause_delivered)
                self.assertEqual(
                    self.inspection.no_extrusion_prompt_active, no_extrusion)
                self.assertEqual(
                    self.inspection.failed_prompt_active, not no_extrusion)
                gcode.respond_raw.assert_any_call(
                    '// action:prompt_button Continue print|RESUME|primary')
                pause.is_paused = False
                self.printer.send_event('pause_resume:resumed')
                self.assertFalse(self.inspection.pause_requested)

    def test_result_outside_active_window_is_ignored(self):
        request = self.request()
        self.inspection._handle_debris(request)
        request.send.assert_called_with({'accepted': False})
        self.assertFalse(self.inspection.blocked)

    def test_print_window_starts_after_preparation_and_ends_once(self):
        command = mock.Mock()
        stats = self.printer.objects['print_stats']
        stats.state = 'standby'
        self.inspection.cmd_PRINT_WATCH_START(command)
        self.assertFalse(self.inspection.print_active)
        stats.state = 'printing'
        self.inspection.cmd_PRINT_WATCH_START(command)
        self.inspection.cmd_PRINT_WATCH_START(command)
        self.inspection.cmd_PRINT_WATCH_END(command)
        self.printer.send_event('print_stats:complete_printing')
        self.assertEqual(
            self.printer.objects['webhooks'].call_remote_method.call_args_list,
            [mock.call('print_watch.print_start'),
             mock.call('print_watch.print_end')])

    def test_failure_queues_existing_pause_once(self):
        self.inspection.cmd_PRINT_WATCH_START(mock.Mock())
        pause = self.printer.objects['pause_resume']
        request = self.request()
        self.inspection._handle_failed(request)
        request.send.assert_called_with({'accepted': True})
        pause.send_pause_command.assert_not_called()
        self.inspection._handle_failed(self.request())
        self.assertEqual(pause.send_pause_command.call_count, 0)
        self.assertEqual(len(self.printer.reactor.callbacks), 1)
        self.printer.reactor.callbacks.pop()(0.)
        self.printer.objects['gcode'].run_script_from_command\
            .assert_called_with('PAUSE')
        self.assertEqual(
            [call.args[0] for call in
             self.printer.objects['gcode'].respond_raw.call_args_list],
            ['// action:prompt_begin Print needs attention',
             ('// action:prompt_text Something appears to have gone wrong'
              ' with the print. Check it before continuing.'),
             '// action:prompt_button Continue print|RESUME|primary',
             '// action:prompt_button Cancel print|CANCEL_PRINT|error',
             '// action:prompt_show'])

    def test_no_extrusion_pauses_current_job_with_its_own_dialog(self):
        self.inspection.cmd_PRINT_WATCH_START(mock.Mock())
        owner = SimpleNamespace(slot=2, epoch=9)
        box = SimpleNamespace(tracking_owner=owner, operation_depth=0,
                              runout_active=False, snapshot=SimpleNamespace(
                                  filament_detected=True, tracking=True,
                                  loaded_slot=2))
        self.printer.objects["box"] = box
        request = self.request()
        values = {"print_session": self.inspection.motion.session,
                  "tracking_epoch": 8,
                  "telemetry_generation": self.inspection.motion.generation}
        request.get_int.side_effect = (
            lambda key, default=None: values.get(key, default))
        self.inspection._handle_no_extrusion(request)
        request.send.assert_called_with({"accepted": False})
        self.assertFalse(self.printer.reactor.callbacks)
        values["tracking_epoch"] = 9
        self.inspection._handle_no_extrusion(request)
        request.send.assert_called_with({"accepted": False})
        self.inspection.motion.deposition_started = True
        self.inspection._handle_no_extrusion(request)
        request.send.assert_called_with({"accepted": True})
        self.inspection.motion.interrupt()
        self.printer.reactor.callbacks.pop()(0.)
        gcode = self.printer.objects["gcode"]
        gcode.run_script_from_command.assert_not_called()
        self.inspection._handle_no_extrusion(request)
        request.send.assert_called_with({"accepted": False})
        values["telemetry_generation"] = self.inspection.motion.generation
        self.inspection._handle_no_extrusion(request)
        request.send.assert_called_with({"accepted": True})
        self.inspection._handle_no_extrusion(request)
        request.send.assert_called_with({"accepted": False})
        self.printer.reactor.callbacks.pop()(0.)
        gcode = self.printer.objects["gcode"]
        gcode.run_script_from_command.assert_called_once_with("PAUSE")
        gcode.respond_raw.assert_any_call(
            "// action:prompt_begin Filament may not be extruding")
        gcode.respond_raw.assert_any_call(
            "// action:prompt_text Oh-oh… It looks like filament "
            "isn't extruding as expected. Check whether the nozzle or "
            "extruder is blocked.")
        self.assertTrue(
            self.inspection.get_status(0.)["no_extrusion_prompt_active"])
        self.assertFalse(self.inspection.get_status(0.)["failed_prompt_active"])
        self.printer.send_event("pause_resume:resumed")
        gcode.respond_raw.assert_called_with("// action:prompt_end")
        self.assertFalse(
            self.inspection.get_status(0.)["no_extrusion_prompt_active"])

    def test_failure_ignored_outside_print_or_after_cancel(self):
        request = self.request()
        self.inspection._handle_failed(request)
        request.send.assert_called_with({'accepted': False})
        self.inspection.cmd_PRINT_WATCH_START(mock.Mock())
        self.printer.send_event('print_stats:cancelled_printing')
        self.inspection._handle_failed(self.request())
        self.assertFalse(self.inspection.print_active)
        self.printer.objects['pause_resume'].send_pause_command\
            .assert_not_called()

    def test_failure_can_pause_again_after_operator_resumes(self):
        self.inspection.cmd_PRINT_WATCH_START(mock.Mock())
        pause = self.printer.objects['pause_resume']
        self.inspection._handle_failed(self.request())
        self.printer.reactor.callbacks.pop()(0.)
        pause.pause_command_sent = True
        pause.is_paused = True
        self.inspection._handle_failed(self.request())
        pause.pause_command_sent = False
        pause.is_paused = False
        self.inspection._handle_failed(self.request())
        self.assertEqual(len(self.printer.reactor.callbacks), 1)

    def test_print_error_ends_window_and_cancels_queued_pause(self):
        self.inspection.cmd_PRINT_WATCH_START(mock.Mock())
        self.inspection._handle_failed(self.request())
        self.printer.send_event('print_stats:error_printing')
        self.assertFalse(self.inspection.print_active)
        self.printer.reactor.callbacks.pop()(0.)
        self.printer.objects['gcode'].run_script_from_command\
            .assert_not_called()
        self.printer.objects['webhooks'].call_remote_method\
            .assert_any_call('print_watch.print_end')

    def test_missing_print_listener_does_not_block_print(self):
        webhooks = self.printer.objects['webhooks']
        webhooks.call_remote_method.side_effect = RuntimeError('no listener')
        self.inspection.cmd_PRINT_WATCH_START(mock.Mock())
        self.assertTrue(self.inspection.print_active)
        self.printer.send_event('print_stats:reset')
        self.assertFalse(self.inspection.print_active)

    def test_window_closes_while_pause_waits_for_gcode_mutex(self):
        self.inspection.cmd_PRINT_WATCH_START(mock.Mock())
        self.inspection._handle_failed(self.request())
        watch = self.inspection

        class EndPrintOnLock:
            def __enter__(self):
                watch.end_print()

            def __exit__(self, *_args):
                return False

        gcode = self.printer.objects['gcode']
        gcode.get_mutex.return_value = EndPrintOnLock()
        self.printer.reactor.callbacks.pop()(0.)
        gcode.run_script_from_command.assert_not_called()

    def test_resume_and_cancel_close_failed_print_prompt(self):
        pause = PauseResume(config_for(self.printer, 'pause_resume', {}))
        self.printer.objects['pause_resume'] = pause
        self.inspection.cmd_PRINT_WATCH_START(mock.Mock())
        self.inspection._handle_failed(self.request())
        self.printer.reactor.callbacks.pop()(0.)
        self.assertTrue(self.inspection.failed_prompt_active)
        pause.is_paused = True
        pause.pause_command_sent = True
        command = mock.Mock()
        command.get_float.return_value = 50.
        pause.cmd_RESUME(command)
        self.assertFalse(self.inspection.failed_prompt_active)
        self.assertFalse(self.inspection.pause_requested)
        self.printer.objects['gcode'].respond_raw.assert_any_call(
            '// action:prompt_end')

        self.inspection._show_failed_prompt()
        pause.cmd_CANCEL_PRINT(command)
        self.assertFalse(self.inspection.failed_prompt_active)


if __name__ == '__main__':
    unittest.main()

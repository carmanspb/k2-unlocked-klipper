# Print-watch lifecycle and interruption tests; no hardware is used.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import unittest
from contextlib import nullcontext
from types import SimpleNamespace
from unittest import mock

from test_managed_homing import EventPrinter
from test_thermal_supervision import config_for
from extras.box import Box
from extras.gcode_move import GCodeMove
from extras.print_watch import load_config
from extras.pause_resume import PauseResume
from gcode import CommandError, GCodeCommand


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
        pause.cancel_request_pending = False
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
        homing = self.printer.objects['homing']
        homing.discard_debris_park.assert_called_once_with()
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
        self.printer.objects["toolhead"].get_status.return_value = {
            "position": (100, 100, 20), "axis_maximum": (350, 350, 350),
        }
        self.printer.objects["gcode_move"] = mock.Mock()
        self.printer.objects["gcode_move"].get_status.return_value = {
            "gcode_position": (100, 100, 20),
        }

        def pause_then_fail(command):
            expected = 'PAUSE PARK_LIFT=50' if no_extrusion else 'PAUSE'
            self.assertEqual(command, expected)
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
                self.assertIsNone(self.inspection.no_extrusion_park_z)
                self.assertFalse(self.inspection.no_extrusion_parking)
                gcode.respond_raw.assert_any_call(
                    '// action:prompt_button Continue print|RESUME|primary')
                pause.is_paused = False
                self.printer.send_event('pause_resume:resumed')
                self.assertFalse(self.inspection.pause_requested)

    def test_cancel_pending_rejects_new_and_already_queued_alerts(self):
        self.inspection.cmd_PRINT_WATCH_START(mock.Mock())
        pause = self.printer.objects['pause_resume']
        request = self.request()
        self.inspection._handle_failed(request)
        request.send.assert_called_with({'accepted': True})
        pause.cancel_request_pending = True
        self.printer.reactor.callbacks.pop()(0.)
        self.printer.gcode.run_script_from_command.assert_not_called()
        self.assertFalse(self.inspection.pause_requested)
        request = self.request()
        self.inspection._handle_failed(request)
        request.send.assert_called_once_with({'accepted': False})

    def test_cancel_during_pause_parking_does_not_show_recovery_prompt(self):
        self.inspection.cmd_PRINT_WATCH_START(mock.Mock())
        pause = self.printer.objects['pause_resume']
        request = self.request()
        self.inspection._handle_failed(request)

        def cancel_during_park(command):
            pause.is_paused = True
            pause.cancel_request_pending = True

        self.printer.gcode.run_script_from_command.side_effect = (
            cancel_during_park)
        self.printer.reactor.callbacks.pop()(0.)
        self.assertFalse(self.inspection.failed_prompt_active)
        self.printer.gcode.respond_raw.assert_not_called()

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
        toolhead = self.printer.objects["toolhead"]
        start = {"position": (100, 100, 20, 0),
                 "axis_maximum": (350, 350, 350), "homed_axes": "xyz"}
        parked = {"position": (100, 100, 70, 0), "homed_axes": "xyz"}
        toolhead.get_status.side_effect = [start, parked]
        self.printer.objects["gcode_move"] = mock.Mock()
        self.printer.objects["gcode_move"].get_status.side_effect = [
            {"gcode_position": (100, 100, 20, 0)},
            {"gcode_position": (100, 100, 70, 0)},
        ]
        self.printer.reactor.callbacks.pop()(0.)
        toolhead.get_status.side_effect = None
        toolhead.get_status.return_value = parked
        gcode = self.printer.objects["gcode"]
        gcode.run_script_from_command.assert_called_once_with(
            "PAUSE PARK_LIFT=50")
        toolhead.wait_moves.assert_called_once()
        gcode.respond_raw.assert_any_call(
            "// action:prompt_begin Filament may not be extruding")
        gcode.respond_raw.assert_any_call(
            "// action:prompt_text Oh-oh… It looks like filament "
            "isn't extruding as expected. Check whether the nozzle or "
            "extruder is blocked.")
        self.assertTrue(
            self.inspection.get_status(0.)["no_extrusion_prompt_active"])
        # The mocked PAUSE script needs to publish the real paused state.
        self.printer.objects["pause_resume"].is_paused = True
        self.printer.objects["print_stats"].state = "paused"
        toolhead.check_busy.return_value = (10., 11., True)
        self.assertEqual(
            self.inspection.get_status(0.)["paused_service"], "motion")
        self.assertFalse(self.inspection.get_status(0.)["failed_prompt_active"])
        self.printer.objects["pause_resume"].is_paused = False
        self.printer.objects["print_stats"].state = "printing"
        self.printer.send_event("pause_resume:resumed")
        gcode.respond_raw.assert_called_with("// action:prompt_end")
        self.assertFalse(
            self.inspection.get_status(0.)["no_extrusion_prompt_active"])
        self.assertIsNone(self.inspection.no_extrusion_park_z)

    def test_no_extrusion_service_requires_verified_z_clearance(self):
        toolhead = self.printer.objects["toolhead"]
        self.printer.objects["gcode_move"] = mock.Mock()
        for start, end, ready in ((10, 20, False), (320, 350, True),
                                  (345, 350, False)):
            with self.subTest(start=start, end=end):
                toolhead.get_status.side_effect = [
                    {"position": (0, 0, start), "axis_maximum": (350, 350, 350),
                     "homed_axes": "xyz"},
                    {"position": (0, 0, end), "homed_axes": "xyz"},
                ]
                self.printer.objects["gcode_move"].get_status.side_effect = [
                    {"gcode_position": (0, 0, start)},
                    {"gcode_position": (0, 0, end)},
                ]
                self.inspection._pause_for_no_extrusion()
                expected = end if ready else None
                self.assertEqual(self.inspection.no_extrusion_park_z, expected)

    def test_external_pause_requires_completed_lift_and_idle_path(self):
        objects = self.printer.objects
        objects["pause_resume"].is_paused = True
        objects["print_stats"].state = "paused"
        box = objects["box"] = mock.Mock(
            drivers_ready=True, drivers={}, operation_depth=0)
        box.change_engine.pending = box.change_engine.resume_recovery = None
        box.change_engine.running_operation.return_value = None
        move = objects["gcode_move"] = mock.Mock()
        move.saved_states = {"PAUSE_STATE": {"last_position": [1, 2, 20]}}
        move.last_position = [1, 2, 30]
        head = objects["toolhead"]
        head.get_status.return_value = {"homed_axes": "xyz"}
        head.check_busy.return_value = (11., 10., True)
        ready = self.inspection._paused_service
        self.assertEqual(ready(0), "unavailable")
        head.check_busy.return_value = (11., 12., True)
        self.assertEqual(ready(0), "motion")
        move.last_position[2] = 29
        self.assertEqual(ready(0), "unavailable")
        move.last_position[2] = 30
        box.change_engine.pending = object()
        self.assertEqual(ready(0), "unavailable")
        engine = box.change_engine
        engine.pending = mock.Mock(last_step="attendance", target=0)
        box.external_slot = 0
        engine.resume_recovery = mock.Mock(automatic=True)
        engine.filament_prompt_open = {"kind": "change", "start": False}
        engine.operation.state = "waiting"
        self.assertEqual(ready(0), "xy")
        gcmd = self.request()
        with self.assertRaises(RuntimeError):
            self.inspection.cmd_PRINT_WATCH_SERVICE_EXTRUDE(gcmd)
        gcmd.error.assert_called_once_with(
            "Paused service motion is unavailable")
        move.last_position[2] = 29
        self.assertEqual(ready(0), "unavailable")
        move.last_position[2] = 30
        for state in ("running", "failed"):
            engine.operation.state = state
            self.assertEqual(ready(0), "unavailable")
        engine.operation.state = "waiting"
        box.operation_depth = 1
        self.assertEqual(ready(0), "unavailable")
        box.operation_depth = 0
        objects["pause_resume"].cancel_request_pending = True
        self.assertEqual(ready(0), "unavailable")
        objects["pause_resume"].cancel_request_pending = False
        box.drivers = {0: object()}
        self.assertEqual(ready(0), "unavailable")
        # Ordinary CFS and external pauses use the same settled-state gate,
        # but a CFS recovery prompt never gets the external waiting exception.
        service_ready = self.inspection._paused_service
        self.assertEqual(service_ready(0), "unavailable")
        engine.pending = engine.resume_recovery = None
        for drivers in ({}, {1: object()}, {1: object(), 2: object()}):
            with self.subTest(cfs_count=len(drivers)):
                box.drivers = drivers
                self.assertEqual(service_ready(0), "motion")
                engine.running_operation.return_value = object()
                self.assertEqual(service_ready(0), "unavailable")
                engine.running_operation.return_value = None
                head.check_busy.return_value = (13., 12., False)
                self.assertEqual(service_ready(0), "unavailable")
                head.check_busy.return_value = (11., 12., True)

    def test_service_move_changes_one_xy_axis_without_mesh_z_motion(self):
        self.inspection.no_extrusion_prompt_active = True
        self.inspection.no_extrusion_park_z = 100.
        self.printer.objects["pause_resume"].is_paused = True
        self.printer.objects["print_stats"].state = "paused"
        toolhead = self.printer.objects["toolhead"]
        toolhead.check_busy.return_value = (10., 11., True)
        toolhead.get_status.return_value = {
            "position": (20, 30, 100, 50), "homed_axes": "xyz",
            "axis_minimum": (0, 0, 0), "axis_maximum": (350, 350, 350),
        }
        self.printer.objects["gcode_move"] = mock.Mock()
        self.printer.objects["gcode_move"].get_status.return_value = {
            "gcode_position": (15, 30, 99),
        }
        zone = self.printer.objects["extended_zone_transform"] = mock.Mock()
        gcmd = self.request()
        gcmd.get.return_value = "X"
        move_params = {"POSITION": 25., "SPEED": 50.}
        gcmd.get_float.side_effect = lambda key, **kw: move_params[key]
        self.inspection.cmd_PRINT_WATCH_SERVICE_MOVE(gcmd)
        zone.manual_move.assert_called_once_with([30., None], 50.)
        toolhead.wait_moves.assert_called_once()
        gcmd.get.return_value = "Z"
        gcmd.error.side_effect = lambda message: RuntimeError(message)
        with self.assertRaisesRegex(RuntimeError, "Only X and Y"):
            self.inspection.cmd_PRINT_WATCH_SERVICE_MOVE(gcmd)
        zone.manual_move.assert_called_once()
        extrude_params = {"LENGTH": 5., "SPEED": 2.}
        gcmd.get_float.side_effect = lambda key, **kw: extrude_params[key]
        self.inspection.cmd_PRINT_WATCH_SERVICE_EXTRUDE(gcmd)
        toolhead.manual_move.assert_called_once_with(
            [None, None, None, 55.], 2.)
        gcmd.get.return_value = "X"
        gcmd.get_float.side_effect = lambda key, **kw: move_params[key]
        toolhead.get_status.return_value["position"] = (20, 30, 95, 50)
        with self.assertRaisesRegex(RuntimeError, "service motion"):
            self.inspection.cmd_PRINT_WATCH_SERVICE_MOVE(gcmd)
        self.assertEqual(
            self.inspection.get_status(0.)["paused_service"], "unavailable")
        zone.manual_move.assert_called_once()
        toolhead.get_status.return_value["position"] = (20, 30, 100, 50)
        toolhead.check_busy.return_value = (12., 11., False)
        with self.assertRaisesRegex(RuntimeError, "service motion"):
            self.inspection.cmd_PRINT_WATCH_SERVICE_EXTRUDE(gcmd)
        toolhead.check_busy.return_value = (10., 11., True)
        self.printer.objects["pause_resume"].cancel_request_pending = True
        with self.assertRaisesRegex(RuntimeError, "service motion"):
            self.inspection.cmd_PRINT_WATCH_SERVICE_EXTRUDE(gcmd)
        self.printer.objects["pause_resume"].cancel_request_pending = False
        toolhead.get_status.return_value["position"] = (20, 30, 100, 50)
        self.printer.objects["pause_resume"].is_paused = False
        with self.assertRaisesRegex(RuntimeError, "service motion"):
            self.inspection.cmd_PRINT_WATCH_SERVICE_EXTRUDE(gcmd)
        toolhead.manual_move.assert_called_once()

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

    def test_no_extrusion_resume_restores_xy_then_z_before_resuming(self):
        pause = PauseResume(config_for(self.printer, "pause_resume", {}))
        pause.v_sd = mock.Mock()
        pause.is_paused = pause.sd_paused = pause.pause_command_sent = True
        self.printer.objects["pause_resume"] = pause
        self.printer.objects["print_watch"] = self.inspection
        self.inspection._show_failed_prompt(no_extrusion=True)
        move = self.printer.objects["gcode_move"] = GCodeMove.__new__(GCodeMove)
        move.last_position = [80., 100., 12., 25.]
        move.base_position = [0.] * 4
        move.homing_position = [0.] * 4
        move.absolute_coord = move.allow_absolute_extrude = True
        move.speed_factor, move.speed, move.extrude_factor = 1. / 60., 25., 1.
        move.saved_states = {}
        gcode = self.printer.objects["gcode"]
        move.cmd_SAVE_GCODE_STATE(GCodeCommand(
            gcode, "SAVE_GCODE_STATE", "", {"NAME": "PAUSE_STATE"}, False))
        # Parked, then jogged and extruded.
        move.last_position[:] = [140., 170., 62., 29.]
        timeline = []
        toolhead = self.printer.objects["toolhead"]
        toolhead.wait_moves.side_effect = lambda: timeline.append("wait")
        def record_move(position, _speed):
            timeline.append(tuple(position))

        move.move_with_transform = record_move
        pause.v_sd.do_resume.side_effect = lambda: timeline.append("resume")
        gcode.run_script_from_command.side_effect = lambda command: (
            move.cmd_RESTORE_GCODE_STATE(GCodeCommand(
                gcode, "RESTORE_GCODE_STATE", command,
                dict(arg.split("=", 1) for arg in command.split()[1:]), False)))
        command = GCodeCommand(gcode, "RESUME", "", {}, False)
        box = SimpleNamespace(printer=self.printer, pause_resume=pause)
        Box.cmd_filament_return_from_pause(box, command)
        pause.cmd_RESUME(command)
        self.assertEqual(timeline, [
            (80., 100., 62., 29.), "wait",
            (80., 100., 12., 29.), "wait", "resume",
        ])
        self.assertEqual(move._get_gcode_position(), [80., 100., 12., 25.])
        self.assertFalse(pause.is_paused)
        self.assertFalse(self.inspection.no_extrusion_prompt_active)

    def test_interrupted_no_extrusion_return_keeps_file_paused(self):
        pause = PauseResume(config_for(self.printer, "pause_resume", {}))
        pause.v_sd = mock.Mock()
        pause.is_paused = pause.sd_paused = pause.pause_command_sent = True
        self.printer.objects["print_watch"] = self.inspection
        self.inspection._show_failed_prompt(no_extrusion=True)
        self.printer.objects["toolhead"].wait_moves.side_effect = (
            lambda: setattr(self.printer, "shutdown", "Motion interrupted"))
        command = GCodeCommand(self.printer.gcode, "RESUME", "", {}, False)
        with self.assertRaisesRegex(CommandError, "stopped before returning"):
            pause.cmd_RESUME(command)
        pause.v_sd.do_resume.assert_not_called()
        self.assertTrue(pause.is_paused)


if __name__ == '__main__':
    unittest.main()

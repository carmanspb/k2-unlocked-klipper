# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import unittest
from contextlib import nullcontext
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import mock

import test_managed_homing  # Initializes the Klipper test path.
from extras.box import Box
from extras.pause_resume import PauseResume
from gcode import CommandError
from extras.box_change import (
    BoxChangeEngine, ChangeRequest, UserStep, FILAMENT_AREA)


class ExternalColorChangeTest(unittest.TestCase):
    def setUp(self):
        self.engine = BoxChangeEngine.__new__(BoxChangeEngine)
        self.engine.box = mock.Mock(external_slot=0)
        self.engine.resume_recovery = None
        self.engine.pause_resume = SimpleNamespace(cancel_request_pending=False)
        self.engine._check_abort = mock.Mock()
        self.engine._prepare_startup_attendance = mock.Mock()
        self.engine._capture_service_origin = mock.Mock()
        self.engine._release_external = mock.Mock()
        self.engine._op_step = mock.Mock()
        self.engine._target_ready = mock.Mock(
            side_effect=RuntimeError("Reached filament preparation"))
        self.request = ChangeRequest(
            0, 0, True, True, source_tool=0, target_tool=1)
        self.live = SimpleNamespace(filament_detected=True)

    def test_first_tool_gates_only_external_and_rechecks_sensor(self):
        engine = self.engine
        engine.filament_prompt_open = False
        engine.operation = None
        engine.gcode = mock.Mock()
        engine.box.filament_detected.return_value = False
        engine.tool_map = {0: 0, 1: 1}
        with TemporaryDirectory() as directory:
            path = Path(directory) / "colors.gcode"
            sd = SimpleNamespace(file_position=0, file_path=lambda: path,
                                 require_no_cancel=mock.Mock())
            path.write_text("; T0\nSTART_PRINT\nT1\nT0\n")
            self.assertFalse(engine.wait_for_filament(sd))
            engine._prepare_startup_attendance.assert_not_called()
            engine.tool_map = {0: 1, 1: 2}
            path.write_text("START_PRINT FILAMENT_SOURCE=EXTERNAL\nT1\n")
            self.assertTrue(engine.wait_for_filament(sd))
            engine.clear_resume_recovery()
            path.write_text("START_PRINT\nT1\n")
            engine.tool_map = {0: 1, 1: 0}
            self.assertTrue(engine.wait_for_filament(sd))
            self.assertFalse(engine.prompt_status(False)["ready"])
            self.assertTrue(engine.wait_for_filament(sd))
            engine.box.filament_detected.return_value = True
            self.assertFalse(engine.wait_for_filament(sd))
            self.assertFalse(engine.prompt_status(True))
            engine.gcode.respond_raw.assert_called_with("// action:prompt_end")
            engine._prepare_startup_attendance.reset_mock()
            self.assertFalse(engine.wait_for_filament(sd))
            engine._prepare_startup_attendance.assert_not_called()

    def test_start_source_precedence_with_physical_map(self):
        engine = self.engine
        engine.filament_prompt_open = False
        engine.operation = None
        engine.gcode = mock.Mock()
        engine.box.drivers = {1: object()}
        engine.box.filament_detected.return_value = False
        engine.tool_map = {0: 1, 1: 2}
        large = "; thumbnail data " + "x" * (1024 * 1024) + "\n"
        with TemporaryDirectory() as directory:
            path = Path(directory) / "colors.gcode"
            sd = SimpleNamespace(file_position=0, file_path=lambda: path,
                                 require_no_cancel=mock.Mock())
            for prefix, args, expected in (
                ("", 'FILAMENT_SOURCE="EXTERNAL"', True),
                ("", "filament_source='external'", True),
                (large, "FILAMENT_SOURCE=EXTERNAL", True),
                (large, "FILAMENT_SOURCE=AUTO", False),
                ("", "FILAMENT_SOURCE=CFS", False),
                ("", "# FILAMENT_SOURCE=EXTERNAL", False),
                ("", 'NOTE="use FILAMENT_SOURCE=EXTERNAL"', False),
                ("", "FILAMENT_SOURCE=EXTERNAL FILAMENT_SOURCE=CFS", False),
            ):
                with self.subTest(args=args):
                    path.write_text(prefix + "START_PRINT " + args + "\nT1\n")
                    self.assertEqual(engine.wait_for_filament(sd), expected)
                    engine.clear_resume_recovery()

    def test_no_cfs_preflight_before_heat_and_cancel(self):
        engine = self.engine
        engine.filament_prompt_open = None
        engine.operation = None
        engine.gcode = mock.Mock()
        engine.box.drivers = {}
        engine.box.filament_detected.return_value = False
        engine.tool_map = {}
        with TemporaryDirectory() as directory:
            path = Path(directory) / "external.gcode"
            path.write_text("START_PRINT BED_TEMP=50\nT0\n")
            sd = SimpleNamespace(file_position=0, file_path=lambda: path,
                                 require_no_cancel=mock.Mock())
            self.assertTrue(engine.wait_for_filament(sd))
            self.assertTrue(engine.prompt_status(False)["start"])
            engine._prepare_startup_attendance.assert_called_once_with(sd)
            engine.gcode.run_script_from_command.assert_not_called()
            engine.reset_print_recovery()
            self.assertFalse(engine.prompt_status(False))
            sd.file_position = 100
            self.assertFalse(engine.wait_for_filament(sd))

    def test_startup_attendance_prepares_only_missing_clearance(self):
        engine = self.engine
        for center in ((175., 175.), (150., 150.)):
            for initial, at_center in ((False, True), (True, True),
                                       (True, False)):
                with self.subTest(center=center, initial=initial,
                                  at_center=at_center):
                    watch, sequence, head, zone = (
                        mock.Mock() for _ in range(4))
                    sd = mock.Mock()
                    engine.printer = mock.Mock(command_error=CommandError)
                    engine.printer.lookup_object.side_effect = {
                        "print_watch": watch, "k2_homing_sequence": sequence,
                        "toolhead": head, "extended_zone_transform": zone,
                        "prtouch": SimpleNamespace(home_xy=center),
                    }.__getitem__
                    engine.gcode = mock.Mock()
                    watch.idle_service_clearance.side_effect = (
                        [initial, True] if at_center else [initial, True, True])
                    head.get_position.return_value = [
                        *(center if at_center else (30., 40.)), 20., 0.]
                    BoxChangeEngine._prepare_startup_attendance(engine, sd)
                    head.wait_moves.assert_called_once_with()
                    if initial:
                        sequence.ensure_service_clearance.assert_not_called()
                        engine.gcode.run_script_from_command.assert_not_called()
                    else:
                        clearance = sequence.ensure_service_clearance
                        clearance.assert_called_once_with(require_verified=True)
                        run = engine.gcode.run_script_from_command
                        run.assert_called_once_with("HOME_IF_NEEDED AXIS=XY")
                    if at_center:
                        sequence._move.assert_not_called()
                    else:
                        sequence._move.assert_called_once_with(
                            head, zone, [*center, None],
                            sequence.xy_service_speed)
                    self.assertEqual(watch.idle_service_clearance.call_count,
                                     2 if at_center else 3)

    def test_startup_attendance_rejects_unverified_clearance(self):
        engine = self.engine
        watch, sequence, head = (mock.Mock() for _ in range(3))
        sd = mock.Mock()
        engine.printer = mock.Mock(command_error=CommandError)
        engine.printer.lookup_object.side_effect = {
            "print_watch": watch, "k2_homing_sequence": sequence,
            "toolhead": head}.__getitem__
        engine.gcode = mock.Mock()
        watch.idle_service_clearance.return_value = False
        sequence.ensure_service_clearance.return_value = False
        with self.assertRaisesRegex(CommandError, "Cannot prepare"):
            BoxChangeEngine._prepare_startup_attendance(engine, sd)
        engine.gcode.run_script_from_command.assert_not_called()
        sequence.ensure_service_clearance.return_value = True
        with self.assertRaisesRegex(CommandError, "Cannot verify"):
            BoxChangeEngine._prepare_startup_attendance(engine, sd)
        head.wait_moves.assert_called_once_with()
        sequence._move.assert_not_called()

    def test_startup_cancel_after_center_does_not_publish_prompt(self):
        engine = self.engine
        engine.filament_prompt_open = None
        engine.gcode = mock.Mock()
        engine.box.drivers = {}
        engine.box.filament_detected.return_value = False
        engine.tool_map = {}
        engine._prepare_startup_attendance = (
            BoxChangeEngine._prepare_startup_attendance.__get__(engine))
        watch, sequence, head, zone = (mock.Mock() for _ in range(4))
        engine.printer = mock.Mock(command_error=CommandError)
        engine.printer.lookup_object.side_effect = {
            "print_watch": watch, "k2_homing_sequence": sequence,
            "toolhead": head, "extended_zone_transform": zone,
            "prtouch": SimpleNamespace(home_xy=(175., 175.)),
        }.__getitem__
        watch.idle_service_clearance.return_value = True
        head.get_position.return_value = [30., 40., 20., 0.]
        with TemporaryDirectory() as directory:
            path = Path(directory) / "external.gcode"
            path.write_text("START_PRINT FILAMENT_SOURCE=EXTERNAL\nT0\n")
            sd = SimpleNamespace(file_position=0, file_path=lambda: path,
                                 require_no_cancel=mock.Mock(side_effect=[
                                     None, None, CommandError("Cancelled")]))
            with self.assertRaisesRegex(CommandError, "Cancelled"):
                engine.wait_for_filament(sd)
        sequence._move.assert_called_once()
        self.assertIsNone(engine.filament_prompt_open)

    def test_mixed_change_stops_only_after_unload_or_release(self):
        engine = self.engine
        engine.box.is_physical_slot.side_effect = lambda slot: slot == 1
        engine._target_ready = mock.Mock(return_value=False)
        engine._unload_physical = mock.Mock()
        engine.box.read_live_state.return_value = SimpleNamespace(
            loaded_slot=-1, filament_detected=False)
        for source, target, kind in ((1, 0, "insert"), (0, 1, "pull")):
            request = ChangeRequest(target, source, False, True)
            self.live.loaded_slot = source
            with self.assertRaises(UserStep) as stop:
                engine._execute(None, request, self.live, 0, False)
            self.assertEqual(stop.exception.prompt_kind, kind)
            self.assertEqual(request.last_step, "attendance")
            engine.box.physical_load.assert_not_called()
        engine._unload_physical.assert_called_once()
        engine._release_external.assert_called_once()

    def test_change_requires_sensor_clear_and_pull_requires_absence(self):
        self.engine.gcode = mock.Mock()
        self.engine.external_released = True
        self.engine._open_prompt("change", 1)
        self.assertFalse(self.engine.prompt_status(True)["ready"])
        self.engine.external_released = False
        self.assertTrue(self.engine.prompt_status(True)["ready"])
        self.engine._open_prompt("pull", 1)
        self.assertFalse(self.engine.prompt_status(None)["ready"])
        self.assertTrue(self.engine.prompt_status(False)["ready"])

    def test_completed_pull_does_not_block_retry_after_cfs_purge_failure(self):
        engine = self.engine
        engine.gcode = mock.Mock()
        engine._open_prompt("pull", 1)
        engine.resume_recovery = SimpleNamespace(automatic=True, target=1)
        engine.pending = ChangeRequest(1, 0, True, True, last_step="attendance")
        engine.active_slot = 0
        engine._is_print_paused = mock.Mock(return_value=True)
        engine._info = mock.Mock()
        engine._slot_label = mock.Mock(return_value="CFS")
        engine.box.pause_standby_temperature = 150
        engine.change = mock.Mock(side_effect=[CommandError("purge"), True])
        gcmd = SimpleNamespace(error=CommandError)

        engine.box.filament_detected.return_value = True
        with self.assertRaises(CommandError):
            engine.resume_check(gcmd, retry=True)
        engine.change.assert_not_called()
        engine.box.filament_detected.return_value = False
        with self.assertRaisesRegex(CommandError, "purge"):
            engine.resume_check(gcmd, retry=True)
        engine.pending.last_step = "flush"
        engine.box.filament_detected.return_value = True
        self.assertTrue(engine.resume_check(gcmd, retry=True))
        engine.gcode.respond_raw.assert_called_with("// action:prompt_end")

    def test_tool_change_pauses_and_requires_removal_before_preparation(self):
        self.engine.box.filament_detected.return_value = True
        with self.assertRaisesRegex(UserStep, "Change the spool for T1"):
            self.engine._execute(None, self.request, self.live, 0, False)
        self.engine._release_external.assert_called_once()
        self.engine.external_released = True
        with self.assertRaisesRegex(UserStep, "change is incomplete"):
            self.engine._execute(None, self.request, self.live, 0, False)
        self.engine._target_ready.assert_not_called()
        self.engine.printhead_cleared()
        with self.assertRaisesRegex(
                RuntimeError, "Reached filament preparation"):
            self.engine._execute(None, self.request, self.live, 0, False)

    def test_flush_uses_logical_tools_sharing_one_physical_path(self):
        self.engine._parsed_is_current = mock.Mock(return_value=True)
        self.engine.mapping_filename = "colors.gcode"
        self.engine.pending = self.request
        self.engine.matrix = [[0.0, 130.0], [70.0, 0.0]]
        length, reason = self.engine._purge_plan(0, 0, True)
        self.assertAlmostEqual(length, 130.0 / FILAMENT_AREA)
        self.assertIn("T0 -> T1", reason)

    def test_external_swap_opens_dialog_after_parking_and_closes_on_reset(self):
        engine = self.engine
        engine.pending = self.request
        engine.gcode = mock.Mock()
        engine.operation = None
        engine.filament_prompt_open = False
        engine.block_resume = mock.Mock()
        engine._op_stop = mock.Mock()
        paused = False
        engine._is_print_paused = lambda: paused
        with self.assertRaises(UserStep) as step:
            engine._execute(None, self.request, self.live, 0, False)
        engine._stop_for_user(None, self.request, step.exception)
        after_pause = engine.box.pause_print.call_args.kwargs["after_pause"]
        engine.gcode.respond_raw.assert_not_called()
        paused = True
        after_pause()
        self.assertEqual(engine.gcode.respond_raw.call_args_list, [
            mock.call("// action:prompt_begin Change filament"),
            mock.call("// action:prompt_text Pull out the old filament. Insert "
                      "the new filament until the sensor detects it."),
            mock.call("// action:prompt_button Continue print|RESUME|primary"),
            mock.call(
                "// action:prompt_button Cancel print|CANCEL_PRINT|error"
            ),
            mock.call("// action:prompt_show"),
        ])
        engine.reset_print_mapping = mock.Mock()
        engine.reset_print_recovery()
        engine.gcode.respond_raw.assert_called_with("// action:prompt_end")
        engine.gcode.respond_raw.reset_mock()
        after_pause()
        engine.gcode.respond_raw.assert_not_called()

    def test_pending_cancel_does_not_start_a_new_filament_prompt(self):
        engine = self.engine
        engine.pending = self.request
        engine.gcode = mock.Mock()
        engine.block_resume = mock.Mock()
        engine._op_stop = mock.Mock()
        engine._is_print_paused = lambda: True
        engine.pause_resume.cancel_request_pending = True
        self.request.runout_recovery = True
        with self.assertRaises(UserStep) as step:
            engine._execute(None, self.request, self.live, 0, False)
        self.assertFalse(engine._stop_for_user(None, self.request,
                                              step.exception))
        engine.block_resume.assert_not_called()
        engine.box.pause_print.assert_not_called()
        engine.gcode.run_script_from_command.assert_not_called()
        engine._show_filament_prompt(self.request, 'Stale prompt')
        engine.gcode.respond_raw.assert_not_called()

    def test_cancel_arriving_before_fault_pause_suppresses_release(self):
        engine = self.engine
        engine.pending = self.request
        engine.gcode = mock.Mock()
        engine.block_resume = mock.Mock()
        engine._op_stop = mock.Mock()
        engine._is_print_paused = lambda: False

        def cancel(**kwargs):
            engine.pause_resume.cancel_request_pending = True
            return False

        engine.box.pause_print.side_effect = cancel
        with self.assertRaises(UserStep) as step:
            engine._execute(None, self.request, self.live, 0, False)
        self.assertFalse(engine._stop_for_user(None, self.request,
                                              step.exception))
        engine.gcode.run_script_from_command.assert_not_called()
        engine.gcode.respond_raw.assert_not_called()

    def test_pause_completes_service_moves_before_showing_dialog(self):
        box = Box.__new__(Box)
        pause = box.pause_resume = PauseResume.__new__(PauseResume)
        pause.is_paused = pause.pause_command_sent = False
        pause.cancel_request_pending = False
        pause.send_pause_command = mock.Mock(side_effect=lambda:
                                            setattr(pause,
                                                    "pause_command_sent", True))
        box.gcode = pause.gcode = mock.Mock(error=CommandError)
        box.gcode.get_mutex.return_value = nullcontext()
        box.reactor = mock.Mock()
        stats = SimpleNamespace(state="printing", print_start_time=1.)
        pause.printer = mock.Mock()
        pause.printer.lookup_object.return_value = stats
        pause.printer.is_shutdown.return_value = False
        pause.printer.get_reactor.return_value = box.reactor

        def dispatch(_script):
            pause.is_paused = True
            stats.state = "paused"

        box.gcode.run_script_from_command.side_effect = dispatch
        after_pause = mock.Mock()
        calls = mock.Mock()
        calls.attach_mock(box.gcode.run_script_from_command, "run_script")
        calls.attach_mock(after_pause, "after_pause")
        self.assertTrue(box.pause_print(
            release_extruder=True, after_pause=after_pause
        ))
        calls.assert_not_called()
        box.reactor.register_async_callback.call_args.args[0](0.)
        self.assertEqual(calls.mock_calls, [
            mock.call.run_script(
                "PAUSE SKIP_RETRACT_WIPE=1\n"
                "SET_STEPPER_ENABLE STEPPER=extruder ENABLE=0"
            ),
            mock.call.after_pause(),
        ])

    def test_print_source_selection_across_discovery_topologies(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "colors.gcode"
            path.write_text("; filament used [mm] = 20,30\n")
            sd = mock.Mock(sdcard_dirname=folder)
            sd.get_status.return_value = {"file_path": str(path)}
            self.engine.printer = mock.Mock()
            self.engine.printer.lookup_object.return_value = sd
            self.engine._print_epoch = mock.Mock(return_value=1)
            self.engine._info = mock.Mock()
            self.engine.box.drivers_ready = True
            for count, source, mapped, loaded, expected in (
                (0, "AUTO", False, -1, True),
                (1, "AUTO", False, 0, False),
                (3, "AUTO", False, 0, False),
                (3, "AUTO", False, 12, True),
                (3, "AUTO", True, 12, False),
                (3, "EXTERNAL", True, -1, True),
            ):
                with self.subTest(count=count, source=source, mapped=mapped):
                    self.engine.mapping_filename = (
                        "colors.gcode" if mapped else None)
                    self.engine.box.external_slot = count * 4
                    self.engine.box.drivers = dict.fromkeys(range(1, count + 1))
                    self.engine.box.read_live_state.return_value.loaded_slot = (
                        loaded)
                    self.engine.box._install_print_map.reset_mock()
                    gcmd = mock.Mock()
                    gcmd.get.return_value = source
                    self.engine.parse_flush_volumes(gcmd)
                    if expected:
                        install_map = self.engine.box._install_print_map
                        install_map.assert_called_once_with(
                            {0: count * 4, 1: count * 4}, "colors.gcode")
                    else:
                        self.engine.box._install_print_map.assert_not_called()

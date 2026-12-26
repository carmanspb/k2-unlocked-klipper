# Cancelling while START_PRINT is still preparing the printer.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.

import io
import unittest
from types import SimpleNamespace
from unittest import mock

from test_managed_homing import EventPrinter
from test_thermal_supervision import config_for
import test_k2_homing_sequence
import test_print_cancellation
import test_prtouch
from extras import bed_mesh, heaters, manual_probe, probe, virtual_sdcard
from extras import z_align
from extras.display_status import DisplayStatus, activity
from extras.virtual_sdcard import check_print_cancelled
from gcode import CommandError, GCodeCommand, PrintCancelled

NOTICE = "Cancelling, finishing this step"


class PrintJob:
    """A file whose START_PRINT line runs the given preparation step."""

    def __init__(self, printer):
        self.sd = sd = virtual_sdcard.VirtualSD.__new__(
            virtual_sdcard.VirtualSD)
        sd.printer = printer
        sd.prefetch_stop = None
        sd._start_prefetch = mock.Mock()
        sd.current_file = io.StringIO("START_PRINT\nG1 X1\n")
        sd.file_position = sd.next_file_position = 0
        sd.work_timer = object()
        sd.must_pause_work = sd.cmd_from_sd = False
        sd.dispatch_line = None
        sd.retrying_bed_inspection = False
        sd.reactor = mock.Mock()
        sd.gcode = mock.Mock(error=CommandError)
        sd.gcode.get_mutex.return_value.test.return_value = False
        sd.print_stats = mock.Mock()
        sd.on_error_gcode = mock.Mock()
        printer.command_error = CommandError
        printer.objects["virtual_sdcard"] = sd
        self.pause = printer.objects["pause_resume"] = SimpleNamespace(
            is_paused=False, cancel_request_pending=False)
        self.raised = None

    def cancel(self):
        self.pause.cancel_request_pending = True
        self.sd._request_cancel()

    def run(self, step):
        self.lines = []

        def dispatch(line):
            self.lines.append(line)
            try:
                step()
            except Exception as error:
                self.raised = error
                raise

        self.sd.gcode.run_script.side_effect = dispatch
        self.sd.work_handler(0.)

    def check_cancelled(self, test):
        test.assertIsInstance(self.raised, PrintCancelled)
        test.assertEqual(self.lines, ["START_PRINT"])
        # CANCEL_PRINT, which runs next, owns the file and the print state.
        test.assertIsNotNone(self.sd.current_file)
        self.sd.print_stats.note_cancel.assert_not_called()
        self.sd.print_stats.note_pause.assert_not_called()
        self.sd.print_stats.note_error.assert_not_called()
        self.sd.on_error_gcode.render.assert_not_called()


class CancelRequestTest(unittest.TestCase):
    """Runs the real reactor, file worker and command dispatcher."""

    def setUp(self):
        self.case = case = test_print_cancellation.CancelIntegrationTest()
        case.setUp()
        self.addCleanup(case.doCleanups)
        self.display = case.printer.objects["display_status"] = DisplayStatus(
            config_for(case.printer, "display_status"))
        # CFS activity normally hides the command being run.
        box = case.printer.objects["box"] = mock.Mock()
        box.get_activity.return_value = "cutting_filament"
        self.output = []
        case.gcode.register_output_handler(self.output.append)

    def message(self):
        return self.display.get_activity(0.)["message"]

    def run_print(self, step, first_line="START_PRINT"):
        case, loop = self.case, self.case.loop
        with open(case.path, "w") as f:
            f.write(first_line + "\nG1 X1\n")
        case.gcode.register_command("G1", lambda command: self.fail("moved"))
        case.gcode.register_command(first_line, step)
        loop.register_callback(lambda now: case.gcode.run_script(
            "SDCARD_PRINT_FILE FILENAME=print.gcode"))

        def finish(now):
            if case.stats.state == "cancelled" and case.requests:
                loop.end()
                return loop.NEVER
            return now + .01

        loop.register_timer(finish, loop.monotonic() + .02)
        loop.register_callback(lambda now: loop.end(), loop.monotonic() + 3.)
        try:
            loop.run()
        finally:
            case.printer.send_event("klippy:disconnect")
            loop.finalize()
        self.assertEqual(case.stats.state, "cancelled")
        self.assertIsNone(case.printer.shutdown)
        self.assertEqual(case.events.count("heaters_off"), 1)

    def test_request_is_shown_at_once_and_ends_with_the_step(self):
        case, seen = self.case, []

        def step(command):
            case.loop.register_callback(case.request)
            case.loop.pause(case.loop.monotonic() + .02)
            seen.append(self.message())
            with activity(case.printer, "measuring_bed"):
                seen.append(self.message())
            check_print_cancelled(case.printer)
            seen.append("not stopped")

        def cleanup(command):
            # The request is still pending here. CANCEL_PRINT must not stop.
            self.assertTrue(case.pause.cancel_request_pending)
            check_print_cancelled(case.printer)
            seen.append(self.message())

        case.gcode.register_command("PRINT_CLEANUP", None)
        case.gcode.register_command("PRINT_CLEANUP", cleanup)
        self.run_print(step)
        self.assertEqual(seen, [NOTICE, NOTICE, "Cutting filament"])
        self.assertEqual(self.output.count("// " + NOTICE), 1)

    def test_other_file_commands_show_the_message_but_finish(self):
        case, seen = self.case, []

        def change_filament(command):
            case.loop.register_callback(case.request)
            case.loop.pause(case.loop.monotonic() + .02)
            check_print_cancelled(case.printer)
            seen.append(self.message())

        self.run_print(change_filament, "T1")
        self.assertEqual(seen, [NOTICE])

    def test_idle_cancel_has_no_step_to_wait_for(self):
        case = self.case
        case.loop.register_callback(case.request)
        case.loop.register_callback(
            lambda now: case.loop.end(), case.loop.monotonic() + .05)
        try:
            case.loop.run()
        finally:
            case.printer.send_event("klippy:disconnect")
            case.loop.finalize()
        self.assertEqual(case.requests, 1)
        self.assertNotIn("// " + NOTICE, self.output)


class CancelBedRiseTest(CancelRequestTest):
    """Repeats the request tests with bed alignment, then during a rise."""

    def setUp(self):
        super().setUp()
        self.align = align = z_align.ZAlign.__new__(z_align.ZAlign)
        align.rise_seconds = None
        self.case.printer.objects["z_align"] = align

    def rise(self, zmax, speed, slow, on_move):
        """Run the real rise with the Z values of a printer profile."""
        align = self.align
        align.printer, align.reactor = self.case.printer, self.case.loop
        align.zmax, align.rise_speed, align.rise_slow_speed = zmax, speed, slow
        align.rise_distance, align.rise_slow_start_z = zmax - 10., None
        align._state, align._prepared_zmax = "prepared", zmax
        align._target_z, align._tilt_bias, align._z_tilt = 10., None, None
        align._toolhead = toolhead = mock.MagicMock()
        toolhead.get_position.return_value = [0., 0., zmax, 0.]
        toolhead.get_kinematics().rails[2].get_range.return_value = (
            -3., zmax + 2.5)
        for name in ("_ensure_ready", "_apply_temp_z_limits",
                     "_get_z_home_endstops", "_record_bottom_anchor",
                     "_restore_z_limits", "invalidate_homing_state"):
            setattr(align, name, mock.Mock())
        for name in ("_is_toolhead_z_homed", "_homing_session_aborted",
                     "_z_protection_active", "_consume_startup_rise_prime",
                     "_rise_fan", "_apply_tilt_bias"):
            setattr(align, name, mock.Mock(return_value=None))
        align._rise_move = lambda *args: on_move()
        with mock.patch("extras.homing.HomingMove",
                        return_value=SimpleNamespace(triggered_endstops=())):
            align.perform_blocking_rise(travel_at=(30., lambda: None))

    def check_rise(self, seconds, *profile):
        case, seen = self.case, []

        def moving():
            if not seen:
                case.loop.register_callback(case.request)
                case.loop.pause(case.loop.monotonic() + .02)
                seen.append(self.message())

        self.run_print(lambda command: self.rise(*profile, moving))
        notice = ("Cancelling. The bed is still moving, up to about %d seconds"
                  % seconds)
        self.assertEqual(seen, [notice])
        self.assertEqual(self.output.count("// " + notice), 1)
        self.assertNotIn("// " + NOTICE, self.output)
        self.assertIsNone(self.align.rise_seconds)

    def test_k2_plus_rise_says_how_long(self):
        self.check_rise(20, 350., 20., 10.)

    def test_k2_pro_rise_says_how_long(self):
        self.check_rise(35, 300., 10., 5.)

    def test_time_to_center_the_head_is_included(self):
        self.check_rise(20, 300., 20., 20.)  # 14.5 seconds of bed travel.

    def test_failed_rise_forgets_its_time(self):
        self.addCleanup(self.case.loop.finalize)
        self.addCleanup(self.case.printer.send_event, "klippy:disconnect")

        def fail():
            raise CommandError("stopped")

        with self.assertRaises(CommandError):
            self.rise(350., 20., 10., fail)
        self.assertIsNone(self.align.rise_seconds)


class CancelHeatingTest(unittest.TestCase):
    def setUp(self):
        self.printer = printer = EventPrinter()
        printer.is_shutdown = lambda: False
        printer.get_start_args = lambda: {}
        printer.objects["gcode"] = mock.Mock()
        printer.objects["toolhead"] = mock.Mock()
        self.job = PrintJob(printer)
        self.now = 0.
        reactor = mock.Mock()
        reactor.monotonic.side_effect = lambda: self.now
        reactor.pause.side_effect = self.wait
        printer.get_reactor = lambda: reactor
        self.heaters = heaters.PrinterHeaters.__new__(heaters.PrinterHeaters)
        self.heaters.printer = printer
        self.heaters._get_temp = mock.Mock(return_value="")
        self.heater = mock.Mock()
        self.heater.get_name.return_value = "extruder"
        self.heater.get_temp.return_value = (25., 220.)
        self.heater.check_busy.side_effect = lambda now: now < 60.
        self.heaters.heaters = {"extruder": self.heater}

    def wait(self, waketime):
        if not self.now:
            self.job.cancel()
        self.now = waketime
        return waketime

    def test_blocking_heater_command_stops_within_a_second(self):
        self.job.run(lambda: self.heaters.set_temperature(
            self.heater, 220., wait=True))
        self.job.check_cancelled(self)
        self.assertLessEqual(self.now, 1.)

    def test_blocking_heater_command_does_not_start_after_a_cancel(self):
        def step():
            self.job.cancel()
            self.heaters.set_temperature(self.heater, 220., wait=True)

        self.job.run(step)
        self.job.check_cancelled(self)
        self.heater.set_temp.assert_not_called()

    def test_heater_can_still_be_turned_off_after_a_cancel(self):
        def step():
            self.job.cancel()
            self.heaters.set_temperature(self.heater, 0.)

        self.job.run(step)
        self.heater.set_temp.assert_called_once_with(0.)

    def test_temperature_wait_stops_within_a_second(self):
        command = mock.Mock(error=CommandError)
        command.get.side_effect = lambda key, default=None: (
            "extruder" if key == "SENSOR" else default)
        command.get_float.side_effect = lambda key, default, **kw: (
            200. if key == "MINIMUM" else default)
        self.heater.get_temp.side_effect = (
            lambda now: (25. if now < 60. else 220., 220.))
        self.job.run(lambda: self.heaters.cmd_TEMPERATURE_WAIT(command))
        self.job.check_cancelled(self)
        self.assertLessEqual(self.now, 1.)


class CancelMeshTest(unittest.TestCase):
    """Runs the real mesh, point and sample helpers on a simulated probe."""

    def setUp(self):
        self.printer = printer = EventPrinter()
        printer.config_error = CommandError
        gcode = printer.objects["gcode"] = mock.Mock(error=CommandError)
        gcode.create_gcode_command = (
            lambda cmd, line, params: GCodeCommand(gcode, cmd, line, params, 0))
        self.gcode = gcode
        printer.objects["webhooks"] = mock.Mock()
        move = printer.objects["gcode_move"] = mock.Mock()
        printer.load_object = lambda config, name: move
        self.job = PrintJob(printer)
        self.position = [0., 0., 30., 0.]
        toolhead = printer.objects["toolhead"] = mock.Mock()
        toolhead.get_position.side_effect = lambda: list(self.position)
        toolhead.get_status.return_value = {"homed_axes": "xyz"}
        toolhead.manual_move.side_effect = self.move
        self.touches = 0
        self.cancel_at = None
        self.hardware = mock.Mock()
        self.hardware.run_probe.side_effect = self.touch
        self.hardware.pull_probed_results.side_effect = lambda: [
            manual_probe.create_probe_result(
                [*self.position[:2], .01 * self.touches])]
        config = config_for(printer, "probe", {})
        params = probe.ProbeParameterHelper(config)
        session = probe.SampleAveragingHelper(
            config, params, lambda gcmd: self.hardware, nozzle_probe=True)
        printer.objects["probe"] = SimpleNamespace(
            get_status=lambda eventtime: {"name": "prtouch"},
            get_probe_params=params.get_probe_params,
            get_offsets=lambda gcmd=None: (0., 0., 0.),
            start_probe_session=session.start_probe_session)
        self.configfile = printer.objects["configfile"] = mock.Mock()
        saved = {"version": "1", "points": "\n".join(["0.1, 0.1, 0.1"] * 3),
                 "min_x": "0", "max_x": "100", "min_y": "0", "max_y": "100",
                 "x_count": "3", "y_count": "3", "mesh_x_pps": "2",
                 "mesh_y_pps": "2", "algo": "lagrange", "tension": "0.2"}
        config = config_for(printer, "bed_mesh", {
            "mesh_min": "0, 0", "mesh_max": "100, 100", "probe_count": "3"})
        config.fileconfig.read_dict({"bed_mesh default": saved})
        self.mesh = bed_mesh.BedMesh(config)
        self.mesh.handle_connect()

    def move(self, coord, speed):
        for axis, value in enumerate(coord):
            if value is not None:
                self.position[axis] = value

    def touch(self, gcmd):
        self.touches += 1
        self.position[2] = 0.
        if self.touches == self.cancel_at:
            self.job.cancel()

    def calibrate(self):
        self.mesh.bmc.cmd_BED_MESH_CALIBRATE(
            self.gcode.create_gcode_command("BED_MESH_CALIBRATE", "", {}))

    def check_no_partial_mesh(self):
        self.assertIsNone(self.mesh.get_mesh())
        self.configfile.set.assert_not_called()
        self.assertEqual([list(row) for row in
                          self.mesh.pmgr.profiles["default"]["points"]],
                         [[.1] * 3] * 3)

    def test_cancel_stops_after_the_current_point_and_keeps_no_mesh(self):
        for point in (1, 4, 9):
            with self.subTest(point=point):
                self.setUp()
                self.cancel_at = point
                self.mesh.pmgr.load_profile("default")
                self.job.run(self.calibrate)
                self.job.check_cancelled(self)
                self.assertEqual(self.touches, point)
                self.assertEqual(self.position[2], 5.)
                self.hardware.end_probe_session.assert_called_once()
                self.check_no_partial_mesh()
                self.job.pause.cancel_request_pending = False
                # The older mesh and the probe can both be used afterwards.
                self.mesh.pmgr.load_profile("default")
                self.assertEqual(self.mesh.get_mesh().get_profile_name(),
                                 "default")
                self.calibrate()
                self.assertEqual(self.touches, point + 9)
                self.configfile.set.assert_called()

    def test_cancel_before_the_mesh_prevents_every_contact(self):
        def step():
            self.job.cancel()
            self.calibrate()

        self.job.run(step)
        self.job.check_cancelled(self)
        self.assertEqual(self.touches, 0)
        self.check_no_partial_mesh()


class CancelHomingTest(unittest.TestCase):
    def home_cancelled_at(self, step):
        home = test_k2_homing_sequence.K2HomingTest()
        home.setUp()
        home.printer.objects["motor_control"] = mock.Mock()
        home.native._session_active = False

        def begin(axes):
            home.native._session_active = True

        home.native._start_managed_homing_session.side_effect = begin
        job = PrintJob(home.printer)

        def cancel_at(name):
            def run(*args, **kwargs):
                home.moves.append(name)
                if name == step:
                    job.cancel()
                if name == "RISE":
                    kwargs["travel_at"][1]()
            return run

        home.z_align.wait_prepare_complete.side_effect = cancel_at("BOTTOM")
        home.z_align.perform_blocking_rise.side_effect = cancel_at("RISE")
        native_home = home.native_home

        def home_axis(params):
            native_home(params)
            if step in params:
                job.cancel()

        home.native.cmd_G28.side_effect = home_axis
        run_script = home.run_script

        def script(line):
            run_script(line)
            if line == step:
                job.cancel()

        home.printer.objects["gcode"].run_script_from_command.side_effect = (
            script)
        if step == "START":
            job.run(lambda: (job.cancel(), home.home(print_start=True)))
        else:
            job.run(lambda: home.home(print_start=True))
        job.check_cancelled(self)
        self.assertNotIn("Z", home.moves)
        return home

    def test_cancel_before_homing_moves_nothing(self):
        home = self.home_cancelled_at("START")
        self.assertEqual(home.moves, ["M104 S0"])
        home.native._start_managed_homing_session.assert_not_called()

    def test_cancel_lets_the_bed_reach_the_bottom_then_stops(self):
        # Neither the axis being homed nor the bed drop is interrupted.
        for step in ("Y", "BOTTOM"):
            with self.subTest(step=step):
                home = self.home_cancelled_at(step)
                self.assertIn("X", home.moves)
                self.assertEqual(home.moves[-1], "BOTTOM")
                home.native.request_homing_abort.assert_called_once()
                home.native.end_homing_session.assert_called_once()

    def test_cancel_during_the_wipe_prevents_the_rise(self):
        home = self.home_cancelled_at("NOZZLE_CLEAN RETURN=0")
        self.assertEqual(home.moves[-1], "NOZZLE_CLEAN RETURN=0")

    def test_cancel_during_the_rise_finishes_it_without_contact(self):
        home = self.home_cancelled_at("RISE")
        self.assertIn((175., 175., None), home.moves)
        home.native.request_homing_abort.assert_called_once()


class CancelNozzlePreparationTest(unittest.TestCase):
    def setUp(self):
        self.touch = touch = test_prtouch.PRTouchTests()
        touch.setUp()
        self.printer = touch.printer
        self.job = PrintJob(self.printer)
        self.wrapper = touch.wrapper
        self.run_command = self.printer.gcode.run_script_from_command
        warmup = self.printer.objects["k2_print_warmup"] = mock.Mock(
            max_chamber_target=60.)
        warmup.warmup.side_effect = (
            lambda gcmd, bed, chamber, park, prepare: prepare(
                lambda: self.printer.gcode.run_script_from_command("SOAK")))
        self.command = GCodeCommand(
            self.printer.gcode, "PREPARE_PRINT_Z", "", {"BED_TEMP": "60"}, 0)

    def cancelled_at(self, step):
        def run(script):
            if script == step:
                self.job.cancel()

        self.run_command.side_effect = run
        self.job.run(lambda: self.wrapper.cmd_PREPARE_PRINT_Z(self.command))
        self.job.check_cancelled(self)
        return [call.args[0] for call in self.run_command.call_args_list]

    def test_cancel_before_preparation_moves_nothing(self):
        self.job.run(lambda: (
            self.job.cancel(),
            self.wrapper.cmd_PREPARE_PRINT_Z(self.command)))
        self.job.check_cancelled(self)
        self.run_command.assert_not_called()

    def test_cancel_finishes_the_wipe_and_skips_pad_and_contact(self):
        self.wrapper._auto_scrub = mock.Mock()
        commands = self.cancelled_at("NOZZLE_CLEAN RETURN=0 SCRUB=0")
        self.assertEqual(commands[-2:], [
            "NOZZLE_CLEAN RETURN=0 SCRUB=0", "M104 S0"])
        self.wrapper._auto_scrub.assert_not_called()
        self.touch.box.service_zone.manual_move.assert_not_called()

    def test_cancel_during_the_pad_wipe_skips_the_final_contact(self):
        self.wrapper._auto_scrub = mock.Mock(
            side_effect=lambda *args, **kwargs: self.job.cancel())
        commands = self.cancelled_at(None)
        self.assertEqual(commands[-1], "M104 S0")
        self.assertNotIn("HOME_Z_PRECISE CLEAN=0", commands)
        # The head leaves the rear service area before stopping.
        self.touch.box.service_zone.manual_move.assert_called_once()

    def test_cancel_between_final_touches_keeps_the_earlier_z(self):
        toolhead = self.printer.objects["toolhead"]
        toolhead.get_status.return_value = {"homed_axes": "xyz"}
        homing = self.printer.objects["homing"] = mock.Mock()
        homing._session_active = False

        def begin(axes):
            homing._session_active = True

        def finish():
            homing._session_active = False

        homing._start_managed_homing_session.side_effect = begin
        homing._finish_managed_homing_session.side_effect = finish
        events = []
        self.wrapper._retract_home_sample = (
            lambda gcmd: events.append("lift"))

        def sample(gcmd):
            events.append("touch")
            if len(events) == 3:
                self.job.cancel()
            return [175., 175., 0.]

        self.wrapper._probe_one = sample
        command = GCodeCommand(self.printer.gcode, "HOME_Z_PRECISE", "",
                               {"CLEAN": "0"}, 0)
        self.job.run(lambda: self.wrapper.cmd_HOME_Z_PRECISE(command))
        self.job.check_cancelled(self)
        self.assertEqual(events, ["touch", "lift", "touch", "lift"])
        toolhead.set_position.assert_not_called()
        toolhead.get_kinematics().clear_homing_state.assert_not_called()
        # Motor protection is checked and restored without a homing fault.
        homing.request_homing_abort.assert_not_called()
        homing._finish_managed_homing_session.assert_called_once()


if __name__ == "__main__":
    unittest.main()

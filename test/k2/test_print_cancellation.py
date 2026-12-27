# Real reactor and AIO regression tests; all printer hardware is simulated.
# This file may be distributed under the terms of the GNU GPLv3 license.
import configparser
import io
import os
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest import mock

from test_managed_homing import EventPrinter
from configfile import ConfigWrapper
from extras import aio_executor, gcode_macro, k2_print_warmup
from extras import pause_resume, print_stats, virtual_sdcard
from gcode import CommandError, GCodeDispatch
from reactor import SelectReactor


class CancelIntegrationTest(unittest.TestCase):
    def setUp(self):
        self.printer = printer = EventPrinter()
        printer.reactor = self.loop = SelectReactor()
        printer.config_error = RuntimeError
        printer.command_error = CommandError
        printer.get_start_args = lambda: {}
        printer.objects["gcode"] = self.gcode = GCodeDispatch(printer)
        printer.objects["webhooks"] = mock.Mock()
        printer.objects["gcode_move"] = mock.Mock()
        printer.objects["gcode_move"].get_status.return_value = {
            "position": SimpleNamespace(e=0.), "extrude_factor": 1.}
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = os.path.join(self.tmp.name, "print.gcode")
        with open(self.path, "w") as f:
            f.write("START_PRINT\nG1 X1\n")
        self.parser = configparser.RawConfigParser()
        for section in ("gcode_macro", "aio_executor", "pause_resume",
                        "print_stats", "virtual_sdcard", "k2_print_warmup"):
            self.parser.add_section(section)
        self.parser.set("virtual_sdcard", "path", self.tmp.name)
        self.parser.set("virtual_sdcard", "on_error_gcode",
                        "TURN_OFF_HEATERS\nPRINT_CLEANUP")
        self.parser.set("k2_print_warmup", "soak_seconds", ".05")
        self.events = []
        self.targets = [0., 0.]
        self.cancel_script = (
            "CANCEL_PRINT_BASE\nTURN_OFF_HEATERS\nPRINT_CLEANUP")
        self.request_errors = []
        self.conflict_errors = []
        printer.objects["gcode_macro"] = gcode_macro.PrinterGCodeMacro(
            self.config("gcode_macro"))
        printer.objects["aio_executor"] = aio_executor.Dispatcher(
            self.config("aio_executor"))
        self.stats = printer.objects["print_stats"] = print_stats.PrintStats(
            self.config("print_stats"))
        self.pause = printer.objects["pause_resume"] = pause_resume.PauseResume(
            self.config("pause_resume"))
        self.sd = printer.objects["virtual_sdcard"] = virtual_sdcard.VirtualSD(
            self.config("virtual_sdcard"))
        self.warmup = k2_print_warmup.PrintWarmup(
            self.config("k2_print_warmup"))
        printer.send_event("klippy:connect")
        self.setup_heaters()
        self.setup_commands()
        for state in ("cancelled", "complete", "error", "paused"):
            event = ("print_stats:paused" if state == "paused"
                     else "print_stats:" + state + "_printing")
            printer.register_event_handler(
                event, lambda state=state: self.events.append(state))
        printer.register_event_handler(
            "pause_resume:cancelled",
            lambda: self.events.append("cancel_event"))
        printer.register_event_handler(
            "virtual_sdcard:reset_file",
            lambda: self.events.append("reset_event"))
        self.gcode.gcode_handlers = self.gcode.ready_gcode_handlers
        self.gcode.is_printer_ready = True
        self.requests = 0

    def config(self, section):
        return ConfigWrapper(self.printer, self.parser, {}, section)

    def setup_heaters(self):
        bed = mock.Mock(max_temp=120.)
        bed.set_temp.side_effect = self.set_bed
        bed.get_temp.side_effect = (
            lambda now: (self.targets[0], self.targets[0]))
        bed.check_busy.return_value = False
        heaters = self.printer.objects["heaters"] = mock.Mock()
        chamber = mock.Mock()
        chamber.get_temp.return_value = (25., 50.)
        heaters.lookup_heater.side_effect = {
            "heater_bed": bed, "chamber_heater": chamber}.__getitem__
        heaters.turn_off_all_heaters.side_effect = self.heaters_off
        self.printer.objects["k2_print_warmup chamber_assist"] = (
            SimpleNamespace(bed_temp=105., timeout=1.))

    def set_bed(self, target):
        self.targets[0] = target
        self.events.append("bed_target")

    def heaters_off(self, command=None):
        self.targets[:] = [0., 0.]
        self.events.append("heaters_off")

    def setup_commands(self):
        # Exercise the same nested dispatch as the Config CANCEL_PRINT
        # macro, but with heater, cleanup and parking effects as probes.
        base = self.gcode.register_command("CANCEL_PRINT", None)
        self.gcode.register_command("CANCEL_PRINT_BASE", base)

        def cancel(command):
            self.events.append(("cancel_macro", self.stats.state))
            self.gcode.run_script_from_command(self.cancel_script)
        self.gcode.register_command("CANCEL_PRINT", cancel)
        self.gcode.register_command("TURN_OFF_HEATERS", self.heaters_off)
        self.gcode.register_command(
            "PRINT_CLEANUP", lambda cmd: self.events.append("cleanup"))
        self.gcode.register_command("M141", lambda cmd: None)
        self.gcode.register_command(
            "SAVE_GCODE_STATE", lambda cmd: self.events.append("save"))
        self.gcode.register_command(
            "RESTORE_GCODE_STATE", lambda cmd: self.events.append("restore"))

    def request(self, eventtime):
        try:
            self.pause._handle_cancel_request(None)
        except CommandError as exc:
            # WebHooks reports a command error rather than shutting down.
            self.request_errors.append(str(exc))
        self.requests += 1

    def run_case(self, mode, reset_order=None):
        loop, sd, events = self.loop, self.sd, self.events
        expected_requests = (2 if mode in ("double", "reset", "custom",
                                           "mixed_raw", "mixed_web",
                                           "resume_conflict", "load_double")
                             else
                             int(mode not in ("normal", "infile", "seek")))
        if reset_order is not None:
            expected_requests += 1
        if mode == "infile":
            with open(self.path, "w") as f:
                f.write("CANCEL_PRINT\nG1 X1\n")
        elif mode in ("resume", "seek", "resume_conflict"):
            with open(self.path, "w") as f:
                f.write("G1 X1\nG1 X1\n")
        elif mode in ("custom", "dispatch_error"):
            with open(self.path, "w") as f:
                f.write("START_PRINT\nG1 X1\nG1 X2\n")
        elif mode in ("direct_bed", "direct_chamber"):
            command = ("PRINT_WARMUP BED_TEMP=65" if mode == "direct_bed"
                       else "WAIT_FOR_CHAMBER TARGET=50")
            with open(self.path, "w") as f:
                f.write(command + "\nG1 X1\n")
            self.warmup.soak = 30.
            wait = self.warmup._wait

            def cancel_during_wait(*args):
                loop.register_callback(self.request, loop.monotonic() + .01)
                return wait(*args)
            self.warmup._wait = cancel_during_wait
        elif mode == "m191":
            with open(self.path, "w") as f:
                f.write("M191S50\nG1 X1\n")

        def raw_cancel(eventtime):
            try:
                self.gcode.run_script("CANCEL_PRINT")
            except CommandError as exc:
                self.request_errors.append(str(exc))
            self.requests += 1

        def start(command):
            if mode in ("early", "warmup", "double", "chamber",
                        "mixed_raw", "mixed_web"):
                if mode == "mixed_raw":
                    loop.register_callback(raw_cancel, loop.monotonic() + .005)
                loop.register_callback(self.request, loop.monotonic() + .01)
                if mode == "mixed_web":
                    loop.register_callback(raw_cancel, loop.monotonic() + .015)
                if mode == "double":
                    loop.register_callback(self.request, loop.monotonic() + .02)
                if mode == "early":
                    # A non-interruptible homing phase before warmup.
                    loop.pause(loop.monotonic() + .04)
            chamber = 50. if mode == "chamber" else 0.
            self.warmup.warmup(command, 65., chamber, False)
            events.append("warmup_done")

        self.gcode.register_command("START_PRINT", start)

        def chamber_wait(command):
            loop.register_callback(self.request, loop.monotonic() + .01)
            self.gcode.run_script_from_command("WAIT_FOR_CHAMBER TARGET=50")
        self.gcode.register_command("M191", chamber_wait)

        def move(command):
            events.append("print_move")
            if (mode in ("resume", "resume_conflict")
                    and events.count("print_move") == 1):
                self.gcode.run_script_from_command("PAUSE")
                loop.register_callback(resume, loop.monotonic() + .02)
            if mode == "dispatch_error":
                self.targets[1] = 200.
                loop.register_callback(self.request, loop.monotonic() + .01)
                loop.pause(loop.monotonic() + .04)
                raise command.error("injected dispatch error")
            if mode == "custom" and events.count("print_move") == 1:
                # Cancel during an active print, not during warmup's own
                # heater shutdown handler. The macro must cool the nozzle.
                self.targets[1] = 200.
                now = loop.monotonic()
                if reset_order == "before":
                    loop.register_callback(reset, now + .005)
                loop.register_callback(self.request, now + .01)
                if reset_order == "after":
                    loop.register_callback(reset, now + .015)
                loop.register_callback(self.request, now + .02)
                loop.pause(now + .04)

        def resume(eventtime):
            if mode == "resume_conflict":
                # The resume macro already owns the mutex and has not
                # yet reached its RESUME_BASE command when cancel arrives.
                try:
                    with self.gcode.get_mutex():
                        loop.register_callback(
                            self.request, loop.monotonic() + .01)
                        loop.pause(loop.monotonic() + .04)
                        self.gcode.run_script_from_command("RESUME")
                except CommandError as exc:
                    self.conflict_errors.append(str(exc))
            else:
                self.pause._handle_resume_request(None)
            self.requests += 1

        def reset(eventtime):
            try:
                self.gcode.run_script("SDCARD_RESET_FILE")
            except CommandError as exc:
                self.request_errors.append(str(exc))
            self.requests += 1

        self.gcode.register_command("G1", move)

        # Delay the raw close on the AIO worker, allowing the reactor to
        # deterministically schedule another callback with the buffers held.
        test = self
        class SlowRaw(io.FileIO):
            def readinto(self, buffer):
                if mode == "read_error":
                    loop.register_async_callback(test.request)
                    time.sleep(.04)
                    raise OSError("injected file read failure")
                return super().readinto(buffer)

            def close(self):
                if not self.closed:
                    events.append("stream_close")
                    if mode == "eof":
                        loop.register_async_callback(test.request)
                    time.sleep(.06)
                super().close()

        native_open = io.open
        def open_file(path, *args, **kwargs):
            if path == self.path:
                if mode in ("load", "load_double"):
                    loop.register_async_callback(test.request)
                    if mode == "load_double":
                        loop.register_async_callback(test.request)
                    time.sleep(.06)
                return SlowRaw(path, *args)
            return native_open(path, *args, **kwargs)

        def begin(eventtime):
            if mode == "reset":
                self.gcode.run_script("M23 print.gcode")
                loop.register_callback(reset, loop.monotonic() + .01)
                loop.register_callback(reset, loop.monotonic() + .02)
            elif mode == "seek":
                self.gcode.run_script("M23 print.gcode\nM26 S6\nM24")
            else:
                self.gcode.run_script("SDCARD_PRINT_FILE FILENAME=print.gcode")

        def finish(eventtime):
            if (sd.work_timer is None and not self.pause.cancel_request_pending
                    and self.requests == expected_requests
                    and (self.request_errors
                         or self.stats.state in ("complete", "cancelled",
                                                 "error", "standby"))):
                loop.end()
                return loop.NEVER
            return eventtime + .01

        loop.register_callback(begin)
        loop.register_timer(finish, loop.monotonic() + .02)
        loop.register_callback(lambda now: loop.end(), loop.monotonic() + 3.)
        try:
            with mock.patch.object(io, "open", side_effect=open_file):
                loop.run()
        finally:
            self.printer.send_event("klippy:disconnect")
            loop.finalize()
        self.assertEqual(self.requests, expected_requests, events)
        self.assertEqual(self.request_errors, [], events)
        self.assertIsNone(self.printer.shutdown, events)
        self.assertIsNone(sd.work_timer)
        self.assertIsNone(sd.current_file, events)
        self.assertFalse(self.pause.cancel_request_pending)
        self.assertEqual(events.count("stream_close"), 1)

    def assert_cancelled(self, mode):
        self.run_case(mode)
        self.assertEqual(self.stats.state, "cancelled")
        self.assertEqual(self.events.count("cancelled"), 1)
        self.assertEqual(self.events.count("cleanup"), 1)
        self.assertEqual(self.events.count(("cancel_macro", "printing")), 1)
        self.assertNotIn("complete", self.events)
        self.assertNotIn("paused", self.events)
        self.assertEqual(self.targets, [0., 0.])
        self.assertEqual((self.sd.file_position, self.sd.file_size), (0, 0))

    def test_cancel_while_warmup_yields(self):
        self.assert_cancelled("warmup")
        self.assertNotIn("print_move", self.events)
        self.assertNotIn("warmup_done", self.events)

    def test_cancel_during_chamber_assist(self):
        self.assert_cancelled("chamber")
        self.assertNotIn("warmup_done", self.events)
        self.assertNotIn("print_move", self.events)

    def test_cancel_before_warmup(self):
        self.assert_cancelled("early")
        self.assertNotIn("bed_target", self.events)
        self.assertNotIn("print_move", self.events)

    def test_concurrent_cancel_is_coalesced(self):
        self.assert_cancelled("double")
        self.assertNotIn("print_move", self.events)

    def test_cancel_during_eof_close(self):
        self.assert_cancelled("eof")
        self.assertIn("print_move", self.events)

    def test_cancel_inside_file_stops_dispatch_and_keeps_position_zero(self):
        self.assert_cancelled("infile")
        self.assertNotIn("print_move", self.events)

    def test_reset_while_close_yields_is_serialized(self):
        self.run_case("reset")
        self.assertEqual(self.stats.state, "standby")
        self.assertEqual((self.sd.file_position, self.sd.file_size), (0, 0))

    def test_read_failure_during_cancel_owns_cleanup(self):
        with self.assertLogs(level="ERROR"):
            self.run_case("read_error")
        self.assertEqual(self.stats.state, "error")
        self.assertEqual(self.events.count("cleanup"), 2)
        self.assertEqual(self.events.count("cancel_event"), 1)
        self.assertEqual(self.events.count("error"), 1)
        self.assertNotIn("cancelled", self.events)
        self.assertNotIn("print_move", self.events)
        self.assertEqual(self.targets, [0., 0.])

    def test_explicit_cancel_runs_after_custom_read_error_cleanup(self):
        self.targets[:] = [65., 200.]
        self.parser.set("virtual_sdcard", "on_error_gcode",
                        "PRINT_CLEANUP")
        self.sd.on_error_gcode = self.printer.objects[
            "gcode_macro"].load_template(
                self.config("virtual_sdcard"), "on_error_gcode")
        with self.assertLogs(level="ERROR"):
            self.run_case("read_error")
        self.assertEqual(self.stats.state, "error")
        self.assertEqual(self.events.count("cleanup"), 2)
        self.assertEqual(self.events.count("cancel_event"), 1)
        self.assertLess(self.events.index("error"),
                        self.events.index(("cancel_macro", "error")))
        self.assertEqual(self.targets, [0., 0.])

    def test_cancel_runs_when_dispatch_error_has_queued_cleanup(self):
        self.cancel_script = (
            "WAIT_FOR_CHAMBER TARGET=0\n" + self.cancel_script)
        self.run_case("dispatch_error")
        # Cancellation can own terminal state before the queued error
        # cleanup. Both cleanup scripts still execute without suppressing
        # heater shutdown or dispatching another file line.
        self.assertEqual(self.events.count("cancel_event"), 1)
        self.assertEqual(self.events.count("cleanup"), 2)
        self.assertEqual(self.events.count("print_move"), 1)
        self.assertEqual(self.targets, [0., 0.])

    def test_cancel_during_admitted_file_open(self):
        self.assert_cancelled("load")
        self.assertNotIn("print_move", self.events)
        self.assertNotIn("bed_target", self.events)

    def test_double_cancel_during_admitted_file_open(self):
        self.assert_cancelled("load_double")
        self.assertNotIn("print_move", self.events)

    def test_cancel_direct_print_warmup(self):
        self.assert_cancelled("direct_bed")
        self.assertNotIn("print_move", self.events)

    def test_cancel_direct_chamber_wait(self):
        self.assert_cancelled("direct_chamber")
        self.assertNotIn("print_move", self.events)

    def test_cancel_slicer_chamber_wait(self):
        self.assert_cancelled("m191")
        self.assertNotIn("print_move", self.events)

    def test_resume_conflict_is_rejected_before_restoring_position(self):
        self.run_case("resume_conflict")
        self.assertEqual(
            self.conflict_errors, ["Wait for print cancellation to finish"])
        self.assertEqual(self.stats.state, "cancelled")
        self.assertEqual(self.events.count("print_move"), 1)
        self.assertNotIn("restore", self.events)

    def test_manual_warmup_cleanup_before_base(self):
        self.cancel_script = (
            "WAIT_FOR_CHAMBER TARGET=0\n" + self.cancel_script)
        self.assert_custom_cancel("cancelled", 1)

    def test_manual_warmup_cleanup_after_base(self):
        self.cancel_script = self.cancel_script.replace(
            "CANCEL_PRINT_BASE",
            "CANCEL_PRINT_BASE\nWAIT_FOR_CHAMBER TARGET=0")
        self.assert_custom_cancel("cancelled", 1)

    def test_zero_temp_warmup_cleanup(self):
        self.cancel_script = self.cancel_script.replace(
            "CANCEL_PRINT_BASE",
            "CANCEL_PRINT_BASE\nPRINT_WARMUP BED_TEMP=0 CHAMBER_TEMP=0")
        self.assert_custom_cancel("cancelled", 1)

    def assert_mixed_cancel(self, mode):
        self.cancel_script = (
            "WAIT_FOR_CHAMBER TARGET=0\n" + self.cancel_script)
        self.run_case(mode)
        self.assertEqual(self.events.count("cancelled"), 1)
        self.assertEqual(self.events.count("cancel_event"), 2)
        self.assertEqual(self.events.count("cleanup"), 2)
        self.assertNotIn("print_move", self.events)
        self.assertEqual(self.targets, [0., 0.])

    def test_raw_then_web_cancel_cleanup(self):
        self.assert_mixed_cancel("mixed_raw")

    def test_web_then_raw_cancel_cleanup(self):
        self.assert_mixed_cancel("mixed_web")

    def test_pause_and_resume_still_dispatch_both_moves(self):
        self.run_case("resume")
        self.assertEqual(self.stats.state, "complete")
        self.assertEqual(self.events.count("print_move"), 2)
        self.assertEqual(self.events.count("save"), 1)
        self.assertEqual(self.events.count("restore"), 1)
        self.assertEqual(self.events.count("paused"), 1)
        self.assertFalse(self.pause.is_paused)

    def test_pause_resume_requests_during_cancel_are_not_queued(self):
        self.pause.cancel_request_pending = True
        try:
            with mock.patch.object(self.gcode, "get_mutex") as mutex:
                self.pause._handle_pause_request(None)
                self.pause._handle_resume_request(None)
            mutex.assert_not_called()
        finally:
            self.printer.send_event("klippy:disconnect")
            self.loop.finalize()

    def test_queued_pause_resume_do_not_affect_replacement_print(self):
        loop = self.loop
        self.stats.print_start_time = 10.
        self.stats.state = "printing"

        def hold_mutex(eventtime):
            with self.gcode.get_mutex():
                loop.register_callback(
                    lambda now: self.pause._handle_pause_request(None))
                loop.register_callback(
                    lambda now: self.pause._handle_resume_request(None))
                loop.pause(loop.monotonic() + .05)
                # The queued API requests now belong to a different print.
                self.stats.print_start_time = 20.

        loop.register_callback(hold_mutex)
        loop.register_callback(lambda now: loop.end(), loop.monotonic() + .2)
        try:
            with mock.patch.object(
                    self.gcode, "run_script_from_command") as run_script:
                loop.run()
            run_script.assert_not_called()
        finally:
            self.printer.send_event("klippy:disconnect")
            loop.finalize()

    def test_manual_idle_pause_still_runs(self):
        self.loop.register_callback(
            lambda now: self.pause._handle_pause_request(None))
        self.loop.register_callback(
            lambda now: self.loop.end(), self.loop.monotonic() + .05)
        try:
            self.loop.run()
            self.assertTrue(self.pause.is_paused)
            self.assertEqual(self.events.count("save"), 1)
        finally:
            self.printer.send_event("klippy:disconnect")
            self.loop.finalize()

    def assert_custom_cancel(self, state, cancelled_count,
                             reset_order=None):
        self.run_case("custom", reset_order)
        self.assertEqual(self.events.count("cancel_event"), 1)
        self.assertEqual(self.events.count("cancelled"), cancelled_count)
        self.assertEqual(self.events.count("heaters_off"), 1)
        self.assertEqual(self.events.count("cleanup"), 1)
        self.assertEqual(self.events.count("print_move"), 1)
        self.assertEqual(self.targets, [0., 0.])
        self.assertEqual(self.stats.state, state)
        self.assertEqual((self.sd.file_position, self.sd.file_size), (0, 0))

    def test_custom_cancel_reset_before_base(self):
        self.cancel_script = "SDCARD_RESET_FILE\n" + self.cancel_script
        self.assert_custom_cancel("standby", 0)
        self.assertEqual(self.events.count("reset_event"), 2)

    def test_custom_cancel_reset_after_base(self):
        self.cancel_script = self.cancel_script.replace(
            "CANCEL_PRINT_BASE", "CANCEL_PRINT_BASE\nSDCARD_RESET_FILE")
        self.assert_custom_cancel("standby", 1)
        self.assertEqual(self.events.count("reset_event"), 2)

    def test_custom_cancel_seek_before_base(self):
        self.cancel_script = "M26 S0\n" + self.cancel_script
        self.assert_custom_cancel("cancelled", 1)

    def test_custom_cancel_seek_after_base(self):
        self.cancel_script = self.cancel_script.replace(
            "CANCEL_PRINT_BASE", "CANCEL_PRINT_BASE\nM26 S0")
        self.assert_custom_cancel("cancelled", 1)

    def test_reset_queued_before_cancel(self):
        self.assert_custom_cancel("standby", 0, reset_order="before")
        self.assertEqual(self.events.count("reset_event"), 2)

    def test_reset_queued_after_cancel(self):
        self.assert_custom_cancel("standby", 1, reset_order="after")
        self.assertEqual(self.events.count("reset_event"), 2)

    def test_nonzero_seek_still_works(self):
        self.run_case("seek")
        self.assertEqual(self.events.count("print_move"), 1)
        self.assertEqual(self.stats.state, "complete")

    def test_selection_and_resume_still_refused_during_cancel(self):
        self.pause.cancel_request_pending = True
        try:
            for command in ("M23 print.gcode", "M24",
                            "SDCARD_PRINT_FILE FILENAME=print.gcode"):
                with self.subTest(command=command):
                    with self.assertRaisesRegex(
                            CommandError, "Wait for print cancellation"):
                        self.gcode.run_script(command)
            self.assertIsNone(self.sd.current_file)
        finally:
            self.printer.send_event("klippy:disconnect")
            self.loop.finalize()

    def test_normal_completion(self):
        self.run_case("normal")
        self.assertEqual(self.stats.state, "complete")
        self.assertIn("print_move", self.events)
        self.assertEqual(self.events.count("complete"), 1)
        self.assertNotIn("cleanup", self.events)


if __name__ == "__main__":
    unittest.main()

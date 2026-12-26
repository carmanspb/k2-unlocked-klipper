# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import io
import os
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

import test_managed_homing  # Initializes the Klipper test path.
from extras import virtual_sdcard
from gcode import BedInspectionRetry, CommandError, PrintCancelled


class PrefetchTest(unittest.TestCase):
    def test_prefetch_opens_independent_descriptor_for_current_file(self):
        sd = virtual_sdcard.VirtualSD.__new__(virtual_sdcard.VirtualSD)
        sd.prefetch_stop = None
        with tempfile.NamedTemporaryFile() as source:
            source.write(b'G1 X1\nG1 X2\n')
            source.flush()
            sd.current_file = SimpleNamespace(fileno=source.fileno)
            launched = []
            with mock.patch.object(virtual_sdcard._thread,
                                   'start_new_thread',
                                   side_effect=lambda fn, args:
                                   launched.append((fn, args))):
                sd._start_prefetch()
            self.assertEqual(len(launched), 1)
            prefetch_file, stop = launched[0][1]
            self.assertNotEqual(prefetch_file.fileno(), source.fileno())
            source.seek(6)
            self.assertEqual(os.pread(prefetch_file.fileno(), 6, 0), b'G1 X1\n')
            sd._stop_prefetch()
            self.assertTrue(stop.is_set())
            prefetch_file.close()

    def test_read_calibration_bounds_from_the_print_header(self):
        header = b"; MINX = 10.5\r\n; MINY = 20\n; MAXX = 90\n; MAXY = 110\n"
        start = b"START_PRINT BED_TEMP=60 EXTRUDER_TEMP=220\n"
        self.assertEqual(virtual_sdcard.read_print_bounds(header + start),
                         (10.5, 20., 90., 110.))
        for invalid in (header, start + header,
                        header.replace(b"MAXY = 110", b"MAXY = 10") + start,
                        b"; MINX = 10\n" + header + start):
            self.assertIsNone(virtual_sdcard.read_print_bounds(invalid))

    def test_calibration_stays_with_the_file_that_requested_it(self):
        sd = virtual_sdcard.VirtualSD.__new__(virtual_sdcard.VirtualSD)
        sd.current_file = sd.work_timer = None
        sd.file_error_pending = False
        sd.gcode = mock.Mock()
        sd.gcode.get_status.return_value = {
            "commands": {"_PREPARE_PRINT_MESH": {}}
        }
        sd.reactor = mock.Mock()
        sd.printer = mock.Mock()
        sd.print_stats = mock.Mock()
        sd.do_resume = mock.Mock()
        sd.executor = SimpleNamespace(
            submit=lambda function, *args, **kwargs: function(*args, **kwargs),
            wrap_obj=lambda file: file,
        )
        command = mock.Mock()
        command.get.side_effect = ["checked.gcode", "unchecked.gcode"]
        command.get_int.side_effect = [1, 0]
        text = ("; MINX = 10\n; MINY = 20\n"
                "; MAXX = 90\n; MAXY = 110\nSTART_PRINT\n")
        with tempfile.TemporaryDirectory() as directory:
            sd.sdcard_dirname = directory
            for name in ("checked.gcode", "unchecked.gcode"):
                with open(os.path.join(directory, name), "w") as file:
                    file.write(text)
            try:
                sd.cmd_SDCARD_PRINT_FILE(command)
                self.assertTrue(sd.get_status(0)["calibrate"])
                self.assertEqual(sd.get_status(0)["print_bounds"],
                                 (10, 20, 90, 110))
                self.assertEqual(sd.current_file.readline(), "; MINX = 10\n")
                sd.cmd_SDCARD_PRINT_FILE(command)
                self.assertFalse(sd.get_status(0)["calibrate"])
                self.assertIsNone(sd.get_status(0)["print_bounds"])
            finally:
                sd._reset_file()


class BedInspectionRetryTest(unittest.TestCase):
    def setUp(self):
        self.sd = sd = virtual_sdcard.VirtualSD.__new__(
            virtual_sdcard.VirtualSD)
        sd.prefetch_stop = None
        sd._start_prefetch = mock.Mock()
        sd.current_file = io.StringIO("M107\nSTART_PRINT BED_TEMP=70\nG1 X1\n")
        sd.current_file.name = "test.gcode"
        sd.file_position = sd.next_file_position = 0
        sd.file_size = len(sd.current_file.getvalue())
        sd.calibrate = False
        sd.print_bounds = None
        sd.work_timer = object()
        sd.file_error_pending = False
        sd.must_pause_work = sd.cmd_from_sd = False
        sd.dispatch_line = None
        sd.bed_inspection_retry_pending = False
        sd.retrying_bed_inspection = False
        sd.reactor = mock.Mock()
        sd.gcode = mock.Mock(error=CommandError)
        sd.gcode.get_mutex.return_value.test.return_value = False
        sd.print_stats = mock.Mock()
        sd.on_error_gcode = mock.Mock()

    def test_last_command_is_dispatched_once_at_its_byte_position(self):
        for text in ("END_PRINT", "END_PRINT\n", "END_PRINT\r\n",
                     "END_PRINT\n; café", ";" + "a" * 8188 + "\nEND_PRINT"):
            with self.subTest(length=len(text)):
                self.setUp()
                sd = self.sd
                sd.current_file = io.StringIO(text)
                sd.work_handler(0.)
                lines = [call.args[0].strip()
                         for call in sd.gcode.run_script.call_args_list]
                self.assertEqual(lines, text.splitlines())
                self.assertEqual(sd.file_position, len(text.encode()))
                sd.print_stats.note_complete.assert_called_once()

    def test_unterminated_pause_is_not_replayed(self):
        sd = self.sd
        sd.current_file = io.StringIO("PAUSE")
        sd.gcode.run_script.side_effect = lambda line: sd.do_pause()
        sd.work_handler(0.)
        sd.print_stats.note_pause.assert_called_once()
        sd.do_resume()
        sd.work_handler(0.)
        sd.gcode.run_script.assert_called_once_with("PAUSE")
        sd.print_stats.note_complete.assert_called_once()

    def test_unterminated_command_error_does_not_complete(self):
        sd = self.sd
        sd.current_file = io.StringIO("END_PRINT")
        sd.gcode.run_script.side_effect = [CommandError("failed"), None]
        sd.work_handler(0.)
        sd.print_stats.note_error.assert_called_once_with("failed")
        sd.print_stats.note_complete.assert_not_called()
        sd.on_error_gcode.render.assert_called_once()


    def test_retry_replays_startup_without_advancing_or_running_cleanup(self):
        sd = self.sd
        start = "START_PRINT BED_TEMP=70"
        attempted = []

        def dispatch(line):
            retrying = sd.get_status(0.)["retrying_bed_inspection"]
            attempted.append((line, retrying))
            if line == start:
                self.assertTrue(sd.is_dispatching_print_start())
                if attempted.count((start, True)) < 2:
                    raise BedInspectionRetry("Bed debris")

        sd.gcode.run_script.side_effect = dispatch
        for _ in range(2):
            sd.work_handler(0.)
            self.assertTrue(sd.bed_inspection_retry_pending)
            self.assertEqual(sd.file_position, len("M107\n"))
            with self.assertRaisesRegex(CommandError, "Retry homing"):
                sd.do_resume()
            with self.assertRaisesRegex(CommandError, "Retry homing"):
                sd.cmd_M26(mock.Mock())
            sd.retry_bed_inspection()
            self.assertFalse(sd.get_status(0.)["retrying_bed_inspection"])

        sd.work_handler(0.)
        self.assertEqual(attempted, [
            ("M107", False), (start, False), (start, True), (start, True),
            ("G1 X1", False)])
        self.assertEqual(sd.print_stats.note_pause.call_count, 2)
        sd.print_stats.note_complete.assert_called_once()
        sd.print_stats.note_error.assert_not_called()
        sd.on_error_gcode.render.assert_not_called()

    def test_web_cancel_of_warmup_finishes_as_cancelled(self):
        from extras.pause_resume import PauseResume
        from test_print_warmup import PrintWarmupTest

        for chamber in (0., 50.):
            with self.subTest(chamber=chamber):
                self.setUp()
                sd = self.sd
                warm = PrintWarmupTest()
                warm.setUp()
                warm.printer.command_error = CommandError
                pause = PauseResume.__new__(PauseResume)
                pause.printer = warm.printer
                pause.v_sd = sd
                pause.gcode = mock.Mock()
                pause.sd_paused = False

                def interrupt(now):
                    # The endpoint signals before its macro gets the mutex.
                    pause._handle_cancel_request(None)
                    return warm.advance(now)

                def dispatch(line):
                    if line.startswith("START_PRINT"):
                        warm.run_warmup(65., chamber)

                warm.reactor.pause.side_effect = interrupt
                sd.gcode.run_script.side_effect = dispatch
                sd.work_handler(0.)
                pause.gcode.run_script.assert_called_once_with("CANCEL_PRINT")
                pause.cmd_CANCEL_PRINT(mock.Mock())
                warm.heaters.turn_off_all_heaters.assert_called_once()
                sd.print_stats.note_cancel.assert_called_once()
                sd.print_stats.note_pause.assert_not_called()
                sd.print_stats.note_error.assert_not_called()
                sd.on_error_gcode.render.assert_not_called()
                self.assertIsNone(sd.current_file)
                self.assertNotIn(mock.call("G1 X1"),
                                 sd.gcode.run_script.mock_calls)

    def open_yielding_file(self, on_close):
        # AIO file calls yield to the reactor, so another command can run
        # while this thread still holds the BufferedReader lock.
        class Raw(io.BytesIO):
            pending = [on_close]

            def close(self):
                if self.pending:
                    self.pending.pop()()
                super().close()

        return io.TextIOWrapper(io.BufferedReader(
            Raw(b"START_PRINT\nG1 X1\n")), newline='')

    def test_cancel_command_runs_while_warmup_cancel_closes_file(self):
        from extras.pause_resume import PauseResume

        sd = self.sd
        pause = PauseResume.__new__(PauseResume)
        pause.printer = mock.Mock()
        pause.v_sd = sd
        pause.sd_paused = False
        states = []

        def cancel_command():
            pause.cmd_CANCEL_PRINT(mock.Mock())
            states.append((sd.current_file, sd.file_position, sd.file_size))

        stream = sd.current_file = self.open_yielding_file(cancel_command)
        sd.gcode.run_script.side_effect = PrintCancelled("Warmup cancelled")
        sd.work_handler(0.)
        self.assertEqual(states, [(None, 0, 0)])
        self.assertTrue(stream.closed)
        self.assertIsNone(sd.work_timer)
        sd.print_stats.note_cancel.assert_called_once()
        sd.print_stats.note_error.assert_not_called()

    def test_reset_can_run_while_reset_closes_file(self):
        sd = self.sd
        sd.printer = mock.Mock()
        sd.work_timer = None
        stream = sd.current_file = self.open_yielding_file(sd._reset_file)
        sd._reset_file()
        self.assertTrue(stream.closed)
        self.assertIsNone(sd.current_file)

    def test_cancel_discards_the_pending_retry(self):
        sd = self.sd
        sd.work_timer = None
        sd.bed_inspection_retry_pending = True
        sd.do_cancel()
        self.assertFalse(sd.bed_inspection_retry_pending)
        self.assertIsNone(sd.current_file)
        sd.print_stats.note_cancel.assert_called_once()

    def test_pause_during_read_failure_releases_mutex_for_cleanup(self):
        import reactor

        sd = self.sd
        sd.reactor = loop = reactor.SelectReactor()
        mutex = loop.mutex()
        sd.gcode.get_mutex.return_value = mutex
        sd.work_timer = None
        stream = sd.current_file = mock.Mock()
        sd.on_error_gcode.render.return_value = "PRINT_CLEANUP"
        events = []

        def pause(eventtime):
            with mutex:
                events.append("pausing")
                sd.do_pause()
                events.append("paused worker")

        def read(size):
            loop.register_callback(pause)
            loop.pause(loop.monotonic() + .02)
            raise OSError("file read failed")

        def cleanup(command):
            with mutex:
                events.append(command)
                try:
                    sd._reset_file()
                except CommandError:
                    events.append("reset refused")

        stream.read.side_effect = read
        sd.gcode.run_script.side_effect = cleanup
        sd.print_stats.note_error.side_effect = lambda message: loop.end()
        sd.do_resume()
        loop.register_callback(lambda now: loop.end(), loop.monotonic() + 1.)
        try:
            with self.assertLogs(level="ERROR"):
                loop.run()
        finally:
            loop.finalize()
        self.assertEqual(events, ["pausing", "paused worker", "PRINT_CLEANUP",
                                  "reset refused"])
        sd.print_stats.note_error.assert_called_once()
        sd.print_stats.note_pause.assert_not_called()
        stream.close.assert_called_once()

    def test_file_failure_is_terminal_and_allows_a_new_job(self):
        for failure in ("seek", "first read", "later read"):
            with self.subTest(failure=failure):
                self.setUp()
                sd = self.sd
                stream = sd.current_file = mock.Mock()
                error = OSError("simulated storage failure")
                if failure == "seek":
                    stream.seek.side_effect = error
                else:
                    stream.read.side_effect = (
                        [error] if failure == "first read" else
                        ["START_PRINT\nG1", error])
                sd.on_error_gcode.render.return_value = "PRINT_CLEANUP"
                with self.assertLogs(level="ERROR"):
                    sd.work_handler(0.)
                stream.close.assert_called_once()
                self.assertIsNone(sd.current_file)
                self.assertIsNone(sd.work_timer)
                sd.print_stats.note_pause.assert_not_called()
                sd.print_stats.note_complete.assert_not_called()
                sd.print_stats.note_error.assert_called_once()
                message = sd.print_stats.note_error.call_args.args[0]
                self.assertIn("Check", message)
                sd.on_error_gcode.render.assert_called_once()
                self.assertEqual(sd.gcode.run_script.call_args_list,
                                 ([mock.call("START_PRINT")]
                                  if failure == "later read" else [])
                                 + [mock.call("PRINT_CLEANUP")])
                with self.assertRaises(CommandError):
                    sd.do_resume()
                sd.printer = mock.Mock()
                sd._load_file = lambda *a, **kw: setattr(
                    sd, "current_file", io.StringIO("END_PRINT\n"))
                sd.cmd_SDCARD_PRINT_FILE(mock.Mock(
                    get=mock.Mock(return_value="next.gcode"),
                    get_int=mock.Mock(return_value=0)))
                sd.work_handler(0.)
                sd.gcode.run_script.assert_called_with("END_PRINT")
                sd.print_stats.note_complete.assert_called_once()

if __name__ == '__main__':
    unittest.main()

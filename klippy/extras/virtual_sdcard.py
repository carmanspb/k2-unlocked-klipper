# Virtual sdcard support (print files directly from a host g-code file)
#
# Copyright (C) 2018-2024  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import _thread
import io
import logging
import math
import os
import re
import sys
import threading

from gcode import BedInspectionRetry, PrintCancelled

VALID_GCODE_EXTS = ["gcode", "g", "gco"]

# A worker thread keeps this much of the file ahead of the print position in
# the page cache, so the reactor's reads don't wait on the flash while other
# writes keep it busy.
PREFETCH_AHEAD = 1 << 20
PREFETCH_CHUNK = 64 << 10

# Creality K2 slicer profiles can declare first-layer bounds, including the
# prime tower, before START_PRINT. Object polygons alone can omit the tower.
PRINT_HEADER_SIZE = 512 << 10
PRINT_BOUND = re.compile(
    rb"^;[ \t]*(MINX|MINY|MAXX|MAXY)[ \t]*=[ \t]*"
    rb"([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)[ \t]*$"
)


def read_print_bounds(header):
    bounds = {}
    for line in header.splitlines():
        if line.lstrip().upper().split(None, 1)[:1] == [b"START_PRINT"]:
            break
        match = PRINT_BOUND.fullmatch(line)
        if match is None:
            continue
        axis, value = match.groups()
        if axis in bounds:
            return None
        bounds[axis] = float(value)
    else:
        return None
    if len(bounds) != 4 or not all(map(math.isfinite, bounds.values())):
        return None
    if bounds[b"MINX"] >= bounds[b"MAXX"] or bounds[b"MINY"] >= bounds[b"MAXY"]:
        return None
    return tuple(bounds[axis] for axis in (b"MINX", b"MINY", b"MAXX", b"MAXY"))

def check_print_cancelled(printer):
    """Stop START_PRINT here if a cancel request is waiting for it.

    Call this only where the printer is at rest or in a known position:
    never during a contact probe, a Z move without a reference, a cut or
    CFS motion. CANCEL_PRINT still owns all cleanup.
    """
    sd = printer.lookup_object("virtual_sdcard", None)
    if sd is not None:
        sd.check_print_cancelled()


DEFAULT_ERROR_GCODE = """
{% if 'heaters' in printer %}
   TURN_OFF_HEATERS
{% endif %}
"""

class VirtualSD:
    def __init__(self, config):
        self.printer = config.get_printer()
        # sdcard state
        sd = config.get('path')
        self.sdcard_dirname = os.path.normpath(os.path.expanduser(sd))
        self.current_file = None
        self.calibrate = False
        self.print_bounds = None
        self.file_position = self.file_size = 0
        # Print Stat Tracking
        self.print_stats = self.printer.load_object(config, 'print_stats')
        # Work timer
        self.reactor = self.printer.get_reactor()
        self.must_pause_work = self.cmd_from_sd = False
        self.next_file_position = 0
        self.dispatch_line = None
        self.bed_inspection_retry_pending = False
        self.retrying_bed_inspection = False
        self.dispatch_feature = None
        self.work_timer = None
        self.file_error_pending = False
        self.prefetch_stop = None
        # Error handling
        gcode_macro = self.printer.load_object(config, 'gcode_macro')
        aio = self.printer.load_object(config, 'aio_executor')
        self.executor = aio.allocate_executor("virtual_sdcard")
        self.on_error_gcode = gcode_macro.load_template(
            config, 'on_error_gcode', DEFAULT_ERROR_GCODE)
        # Register commands
        self.gcode = self.printer.lookup_object('gcode')
        for cmd in ['M20', 'M21', 'M23', 'M24', 'M25', 'M26', 'M27']:
            self.gcode.register_command(cmd, getattr(self, 'cmd_' + cmd))
        for cmd in ['M28', 'M29', 'M30']:
            self.gcode.register_command(cmd, self.cmd_error)
        self.gcode.register_command(
            "SDCARD_RESET_FILE", self.cmd_SDCARD_RESET_FILE,
            desc=self.cmd_SDCARD_RESET_FILE_help)
        self.gcode.register_command(
            "SDCARD_PRINT_FILE", self.cmd_SDCARD_PRINT_FILE,
            desc=self.cmd_SDCARD_PRINT_FILE_help)
        self.printer.register_event_handler("klippy:analyze_shutdown",
                                            self._handle_analyze_shutdown)
        self.printer.register_event_handler("gcode:debuginput_exit",
                                            self._handle_debuginput_exit)
        self.printer.register_event_handler("pause_resume:cancel_requested",
                                            self._request_cancel)
    def _handle_analyze_shutdown(self, msg, details):
        if self.work_timer is None:
            return
        file_position = self.file_position
        current_file = self.current_file
        self.must_pause_work = True
        def log_debug_data(eventtime):
            try:
                readpos = max(file_position - 1024, 0)
                readcount = file_position - readpos
                current_file.seek(readpos)
                data = current_file.read(readcount + 128)
            except:
                logging.exception("virtual_sdcard shutdown read")
                return
            logging.info("Virtual sdcard (%d): %s\nUpcoming (%d): %s",
                         readpos, repr(data[:readcount]),
                         file_position, repr(data[readcount:]))
        self.reactor.register_callback(log_debug_data)
    def _handle_debuginput_exit(self):
        # When in batch debugging mode, wait until sdcard idle before exiting
        return self.work_timer is None
    def stats(self, eventtime):
        if self.work_timer is None:
            return False, ""
        return True, "sd_pos=%d" % (self.file_position,)
    def get_file_list(self, check_subdirs=False):
        if check_subdirs:
            flist = []
            for root, dirs, files in os.walk(
                    self.sdcard_dirname, followlinks=True):
                for name in files:
                    ext = name[name.rfind('.')+1:]
                    if ext not in VALID_GCODE_EXTS:
                        continue
                    full_path = os.path.join(root, name)
                    r_path = full_path[len(self.sdcard_dirname) + 1:]
                    size = os.path.getsize(full_path)
                    flist.append((r_path, size))
            return sorted(flist, key=lambda f: f[0].lower())
        else:
            dname = self.sdcard_dirname
            try:
                filenames = os.listdir(self.sdcard_dirname)
                return [(fname, os.path.getsize(os.path.join(dname, fname)))
                        for fname in sorted(filenames, key=str.lower)
                        if not fname.startswith('.')
                        and os.path.isfile((os.path.join(dname, fname)))]
            except:
                logging.exception("virtual_sdcard get_file_list")
                raise self.gcode.error("Unable to get file list")
    def get_status(self, eventtime):
        return {
            'file_path': self.file_path(),
            'progress': self.progress(),
            'is_active': self.is_active(),
            'file_position': self.file_position,
            'file_size': self.file_size,
            'calibrate': self.current_file is not None and self.calibrate,
            'print_bounds': self.print_bounds if self.current_file else None,
            'retrying_bed_inspection': (
                self.retrying_bed_inspection
                and self.is_dispatching_print_start()),
        }
    def file_path(self):
        if self.current_file:
            return self.current_file.name
        return None
    def progress(self):
        if self.file_size:
            return float(self.file_position) / self.file_size
        else:
            return 0.
    def is_active(self):
        return self.work_timer is not None
    def _request_cancel(self):
        # Unlike do_pause(), this event must not wait for a START_PRINT
        # command that still holds the G-code mutex.
        self.must_pause_work = True
        self._stop_prefetch()
    def _cancel_requested(self):
        pause = self.printer.lookup_object("pause_resume", None)
        return pause is not None and pause.cancel_request_pending
    def has_work_to_cancel(self):
        return (self._cancel_requested() and not self.file_error_pending
                and self.print_stats.state in ("printing", "paused"))
    def require_no_cancel(self):
        if self._cancel_requested():
            raise self.gcode.error("Wait for print cancellation to finish")
    def do_pause(self):
        if self.work_timer is not None:
            self.must_pause_work = True
            self._stop_prefetch()
            while self.work_timer is not None and not self.cmd_from_sd:
                self.reactor.pause(self.reactor.monotonic() + .001)
    def require_no_bed_inspection_retry(self):
        if self.bed_inspection_retry_pending:
            raise self.gcode.error("Clear the bed and use Retry homing")

    def is_dispatching_print_start(self):
        line = (self.dispatch_line or "").split(";", 1)[0].split()
        return (self.cmd_from_sd and bool(line)
                and line[0].upper() == "START_PRINT")

    def is_dispatching_print_warmup(self):
        if self.is_dispatching_print_start():
            return True
        if not self.cmd_from_sd or self.dispatch_line is None:
            return False
        # Also allow slicers to issue the chamber wait independently.
        line = self.dispatch_line.split(";", 1)[0].strip()
        return bool(re.match(r"^(?:N\d+\s*)?M191(?=\s|S|$)",
                             line, re.IGNORECASE))

    def check_print_cancelled(self):
        # The request stays pending while CANCEL_PRINT runs, so limit this
        # to the startup command that CANCEL_PRINT is waiting for.
        if self._cancel_requested() and self.is_dispatching_print_start():
            raise PrintCancelled("Print cancelled during preparation")

    def retry_bed_inspection(self):
        self.require_no_cancel()
        self.bed_inspection_retry_pending = False
        try:
            self.do_resume()
        except Exception:
            self.bed_inspection_retry_pending = True
            raise
        self.retrying_bed_inspection = True

    def do_resume(self):
        self.require_no_bed_inspection_retry()
        if self.current_file is None:
            raise self.gcode.error("Select a file before resuming")
        if self.work_timer is not None:
            raise self.gcode.error("SD busy")
        # An admitted load/start command may have yielded during AIO.
        # Finish handing over to the SD worker, but dispatch no G-code if
        # cancellation arrived. The queued CANCEL_PRINT owns final cleanup.
        self.must_pause_work = self._cancel_requested()
        self.work_timer = self.reactor.register_timer(
            self.work_handler, self.reactor.NOW)
    def do_cancel(self):
        self.bed_inspection_retry_pending = False
        self.retrying_bed_inspection = False
        self.do_pause()
        if self.file_error_pending:
            return
        # This runs only from the serialized cancellation command. EOF
        # or a concurrent read failure might have closed the file already.
        if self.current_file is not None:
            self.current_file.close()
            self.current_file = None
        self.print_stats.note_cancel()
        self.file_position = self.file_size = 0
    # G-Code commands
    def cmd_error(self, gcmd):
        raise gcmd.error("SD write not supported")
    def _reset_file(self):
        self.bed_inspection_retry_pending = False
        self.retrying_bed_inspection = False
        if self.current_file is not None:
            self.do_pause()
        if self.file_error_pending:
            raise self.gcode.error("Wait for print cleanup to finish")
        if self.current_file is not None:
            self.current_file.close()
            self.current_file = None
        self.file_position = self.file_size = 0
        self.print_stats.reset()
        self.printer.send_event("virtual_sdcard:reset_file")
    cmd_SDCARD_RESET_FILE_help = "Clears a loaded SD File. Stops the print "\
        "if necessary"
    def cmd_SDCARD_RESET_FILE(self, gcmd):
        # Reset is serialized cleanup, including inside CANCEL_PRINT.
        if self.cmd_from_sd:
            raise gcmd.error(
                "SDCARD_RESET_FILE cannot be run from the sdcard")
        self._reset_file()
    cmd_SDCARD_PRINT_FILE_help = "Loads a SD file and starts the print.  May "\
        "include files in subdirectories."
    def cmd_SDCARD_PRINT_FILE(self, gcmd):
        self.require_no_cancel()
        if self.work_timer is not None:
            raise gcmd.error("SD busy")
        calibrate = self.requested_calibration(gcmd)
        self._reset_file()
        filename = gcmd.get("FILENAME")
        if filename[0] == '/':
            filename = filename[1:]
        self._load_file(gcmd, filename, check_subdirs=True, calibrate=calibrate)
        self.do_resume()
    def requested_calibration(self, gcmd):
        calibrate = gcmd.get_int("CALIBRATE", 0, minval=0, maxval=1)
        if calibrate:
            status = self.gcode.get_status(self.reactor.monotonic())
            commands = status["commands"]
            if "_PREPARE_PRINT_MESH" not in commands:
                raise gcmd.error(
                    "Update the printer configuration "
                    "to calibrate before printing"
                )
        return bool(calibrate)
    def cmd_M20(self, gcmd):
        # List SD card
        files = self.get_file_list()
        gcmd.respond_raw("Begin file list")
        for fname, fsize in files:
            gcmd.respond_raw("%s %d" % (fname, fsize))
        gcmd.respond_raw("End file list")
    def cmd_M21(self, gcmd):
        # Initialize SD card
        gcmd.respond_raw("SD card ok")
    def cmd_M23(self, gcmd):
        self.require_no_cancel()
        # Select SD file
        if self.work_timer is not None:
            raise gcmd.error("SD busy")
        self._reset_file()
        filename = gcmd.get_raw_command_parameters().strip()
        if filename.startswith('/'):
            filename = filename[1:]
        self._load_file(gcmd, filename)
    def _load_file(self, gcmd, filename, check_subdirs=False, calibrate=False):
        files = self.get_file_list(check_subdirs)
        flist = [f[0] for f in files]
        files_by_lower = { fname.lower(): fname for fname, fsize in files }
        fname = filename
        try:
            if fname not in flist:
                fname = files_by_lower[fname.lower()]
            fname = os.path.join(self.sdcard_dirname, fname)
            f = self.executor.submit(io.open, fname, 'rb', buffering=0)
            f = self.executor.wrap_obj(f)
            f = io.BufferedReader(f)
            f.seek(0, os.SEEK_END)
            fsize = f.tell()
            f.seek(0)
            bounds = None
            if calibrate:
                bounds = read_print_bounds(f.read(PRINT_HEADER_SIZE))
                f.seek(0)
            f = io.TextIOWrapper(f, newline='')
        except:
            logging.exception("virtual_sdcard file open")
            raise gcmd.error("Unable to open file")
        gcmd.respond_raw("File opened:%s Size:%d" % (filename, fsize))
        gcmd.respond_raw("File selected")
        self.current_file = f
        self.calibrate = bool(calibrate)
        self.print_bounds = bounds
        self.file_position = 0
        self.file_size = fsize
        self.print_stats.set_current_file(filename)
        self.dispatch_feature = None
        self.printer.send_event("virtual_sdcard:load_file")
    def cmd_M24(self, gcmd):
        # Start/resume SD print
        self.require_no_cancel()
        self.do_resume()
    def cmd_M25(self, gcmd):
        # Pause SD print
        self.do_pause()
    def cmd_M26(self, gcmd):
        # Set SD position, also allowed as serialized cancel cleanup.
        self.require_no_bed_inspection_retry()
        if self.work_timer is not None:
            raise gcmd.error("SD busy")
        pos = gcmd.get_int('S', minval=0)
        self.file_position = pos
    def cmd_M27(self, gcmd):
        # Report SD print status
        if self.current_file is None:
            gcmd.respond_raw("Not SD printing.")
            return
        gcmd.respond_raw("SD printing byte %d/%d"
                         % (self.file_position, self.file_size))
    def get_file_position(self):
        return self.next_file_position
    def set_file_position(self, pos):
        self.next_file_position = pos
    def is_cmd_from_sd(self):
        return self.cmd_from_sd

    # Read-ahead worker
    def _start_prefetch(self):
        self._stop_prefetch()
        stop = None
        try:
            stop = threading.Event()
            # Its own open of the same inode, even if the path was since
            # replaced or deleted.
            f = io.open(
                "/proc/self/fd/%d" % self.current_file.fileno(),
                "rb",
                buffering=0,
            )
            # Doesn't wait for the thread to come up. If the launch fails,
            # dropping f closes it; once running, the worker closes it.
            _thread.start_new_thread(self._prefetch, (f, stop))
        except Exception:
            logging.exception("virtual_sdcard prefetch start")
            if stop is not None:
                stop.set()
            return
        self.prefetch_stop = stop

    def _stop_prefetch(self):
        if self.prefetch_stop is not None:
            self.prefetch_stop.set()
            self.prefetch_stop = None

    def _prefetch(self, f, stop):
        try:
            with f:
                fd = f.fileno()
                buf = bytearray(PREFETCH_CHUNK)
                ahead = 0
                while not stop.is_set():
                    pos = self.file_position
                    if ahead < pos or ahead > pos + 2 * PREFETCH_AHEAD:
                        ahead = pos
                    if ahead >= pos + PREFETCH_AHEAD:
                        stop.wait(0.1)
                        continue
                    count = os.preadv(fd, [buf], ahead)
                    if not count:
                        stop.wait(0.5)
                        continue
                    ahead += count
        except Exception:
            logging.exception("virtual_sdcard prefetch read")
    # Background work timer
    def work_handler(self, eventtime):
        try:
            return self._work_handler(eventtime)
        finally:
            self._stop_prefetch()

    def _observe_dispatch_line(self, line):
        self.dispatch_line = line
        line = line.lstrip()
        if line.startswith(';'):
            marker, _, value = line[1:].partition(':')
            if marker.strip().upper() in ('TYPE', 'FEATURE'):
                self.dispatch_feature = value.strip().lower()

    def _run_error_cleanup(self):
        try:
            self.gcode.run_script(self.on_error_gcode.render())
        except Exception:
            logging.exception("virtual_sdcard on_error")

    def _file_error(self):
        logging.exception("virtual_sdcard file access failed")
        message = ("Print stopped because the file could not be read. "
                   "Check the file and storage before starting again.")
        # A pause may hold the G-code mutex while waiting for this
        # worker. Release it before close or cleanup can yield, but keep
        # another job from taking over until the error is published.
        self.file_error_pending = True
        stream, self.current_file = self.current_file, None
        self.work_timer = None
        self.cmd_from_sd = False
        self.retrying_bed_inspection = False
        try:
            try:
                stream.close()
            except Exception:
                logging.exception("virtual_sdcard close")
            self._run_error_cleanup()
            self.print_stats.note_error(message)
            self.gcode.respond_raw("!! " + message)
        finally:
            self.file_error_pending = False
        return self.reactor.NEVER

    def _work_handler(self, eventtime):
        logging.info("Starting SD card print (position %d)", self.file_position)
        self.reactor.unregister_timer(self.work_timer)
        self.print_stats.note_start()
        try:
            self.current_file.seek(self.file_position)
        except Exception:
            return self._file_error()
        self._start_prefetch()
        gcode_mutex = self.gcode.get_mutex()
        partial_input = ""
        lines = []
        newline_bytes = 1
        error_message = None
        while not self.must_pause_work:
            if not lines:
                # Read more data
                try:
                    data = self.current_file.read(8192)
                except Exception:
                    return self._file_error()
                if self.must_pause_work:
                    break
                if not data:
                    if partial_input:
                        # Dispatch an unterminated last line through the same
                        # mutex, pause, retry and error handling as any other.
                        lines = [partial_input]
                        partial_input = ""
                        newline_bytes = 0
                        continue
                    # End of file
                    self.current_file.close()
                    self.current_file = None
                    logging.info("Finished SD card print")
                    self.gcode.respond_raw("Done printing file")
                    break
                newline_bytes = 1
                lines = data.split('\n')
                lines[0] = partial_input + lines[0]
                partial_input = lines.pop()
                lines.reverse()
                self.reactor.pause(self.reactor.NOW)
                continue
            # Pause if any other request is pending in the gcode class
            if gcode_mutex.test():
                self.reactor.pause(self.reactor.monotonic() + 0.050)
                continue
            # Dispatch command
            self.cmd_from_sd = True
            line = lines.pop()
            size = len(line.encode() if sys.version_info.major >= 3 else line)
            next_file_position = self.file_position + size + newline_bytes
            self.next_file_position = next_file_position
            try:
                self._observe_dispatch_line(line)
                self.gcode.run_script(line)
            except PrintCancelled:
                # Leave the file and print state to the queued CANCEL_PRINT
                # command. Do not close the stream outside the G-code mutex.
                self.must_pause_work = True
                break
            except BedInspectionRetry:
                # Preserve the position before START_PRINT. The confirmation
                # command retries it from the beginning, with inspection on.
                self.bed_inspection_retry_pending = True
                break
            except self.gcode.error as e:
                self.dispatch_line = None
                error_message = str(e)
                self._run_error_cleanup()
                break
            except:
                logging.exception("virtual_sdcard dispatch")
                break
            finally:
                self.dispatch_line = None
                self.retrying_bed_inspection = False
            self.cmd_from_sd = False
            # A CANCEL_PRINT dispatched from the file may have closed it.
            if self.current_file is None:
                break
            self.file_position = self.next_file_position
            # Do we need to skip around?
            if self.next_file_position != next_file_position:
                try:
                    self.current_file.seek(self.file_position)
                except Exception:
                    return self._file_error()
                lines = []
                partial_input = ""
        logging.info("Exiting SD card print (position %d)", self.file_position)
        self.work_timer = None
        self.cmd_from_sd = False
        if error_message is not None:
            self.print_stats.note_error(error_message)
        elif self._cancel_requested():
            # The serialized cancellation command publishes the terminal
            # state, even if a pending EOF close finished first.
            pass
        elif self.current_file is not None:
            self.print_stats.note_pause()
        elif not self.must_pause_work:
            self.print_stats.note_complete()
        return self.reactor.NEVER

def load_config(config):
    return VirtualSD(config)

# Copyright (C) 2026  36573259+Jacob10383@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
# Ported from Jacob10383/kalico, commit
# ae3c05e7449bfa6343ae26e9a7fe59dafed14350 (klippy/extras/serial_485.py).
# Modified for K2 Unlocked Klipper on 2026-11-27.
# Bus-wide idle and TX timing adapted from Jacob10383/kalico, commit
# caae0773353d0bdd4867f0e4852db929c8b474d2.
# Source for these modifications:
# https://github.com/carmanspb/k2-unlocked-klipper
import errno
import fcntl
import logging
import math
import struct
import threading
import time
from collections import deque
from contextlib import contextmanager


PACK_HEAD = 0xF7
PACK_LEN_MIN = 3          # header/status + func + trailing wire crc
PACK_LEN_MAX = 255
# Belt MCUs observe traffic to all addresses and reset their buffer after
# approximately 6 ms of bus silence.
BUS_IDLE = 0.008
BUS_IDLE_TIMEOUT = 0.05
CFS_ASSIGN_ADDR = 0xFE
CFS_ASSIGN_FUNC = 0xA0
CFS_DISCOVERY_ADDR = 0xFE
CFS_DISCOVERY_FUNC = 0xA1
CFS_DISCOVERY_WINDOW = 2.0
CFS_ASSIGN_REPLIES = 3
TIOCSERGETLSR = 0x5459
TIOCSER_TEMT = 0x01
TX_EMPTY_LIMIT = 0.05


def _klog(msg, *args, **kwargs):
    kwargs.get("level", logging.info)("serial_485: " + msg, *args)


class _Serial485Request:
    def __init__(
            self, req_id, request, timeout, attempts, completion,
            session=None, control=None, priority=False):
        self.req_id = req_id
        self.request = request
        self.timeout = timeout
        self.attempts = attempts
        self.completion = completion
        self.session = session
        self.control = control
        self.priority = priority
        self.response = None
        self.error = None
        self.done = threading.Event()


class _Serial485Session:
    def __init__(self, wrapper):
        self.wrapper = wrapper
        self.token = object()
        self.active = False

    def __enter__(self):
        caller = self.wrapper._caller()
        if caller in self.wrapper._session_callers:
            raise RuntimeError("serial485 nested sessions are not supported")
        self.wrapper._session_callers[caller] = self.token
        try:
            self.wrapper._session_control(self.token, "begin")
        except Exception:
            del self.wrapper._session_callers[caller]
            raise
        self.active = True
        return self

    def __exit__(self, _exc_type, _exc, _tb):
        if self.active:
            self.active = False
            try:
                if self.wrapper._accept_requests:
                    self.wrapper._session_control(self.token, "end")
            finally:
                del self.wrapper._session_callers[self.wrapper._caller()]

    def cmd_send_data_with_response(self, data, timeout=1.0, attempts=1):
        if not self.active:
            raise RuntimeError("serial485 session is not active")
        return self.wrapper._send_data_with_response(
            data, timeout, attempts, session=self.token)


def crc8(data):
    # Matches Klipper's msgblock_485_crc8() helper.
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def _byte_value(name, value):
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError("serial485 %s must be an integer 0..255" % (name,))
    if value < 0 or value > 0xFF:
        raise ValueError("serial485 %s must be an integer 0..255" % (name,))
    return value


def _payload_bytes(payload):
    if isinstance(payload, int):
        raise TypeError(
            "serial485 payload must be bytes-like or iterable of byte values")
    try:
        return bytes(payload)
    except ValueError:
        raise ValueError("serial485 payload bytes must be 0..255")


def build_485_body(addr, func, payload=b"", header_byte=0x00):
    payload = _payload_bytes(payload)
    declared_len = len(payload) + PACK_LEN_MIN
    if declared_len > PACK_LEN_MAX:
        raise ValueError("serial485 request payload too long")
    return bytes([
        _byte_value("addr", addr),
        declared_len,
        _byte_value("header_byte", header_byte),
        _byte_value("func", func),
    ]) + payload


def check_485_frame_crc(frame):
    frame = bytes(frame)
    if (len(frame) < 6 or frame[0] != PACK_HEAD
            or frame[2] < PACK_LEN_MIN or len(frame) != frame[2] + 3):
        return False, None, None
    expected = crc8(frame[2:-1])
    actual = frame[-1]
    return expected == actual, expected, actual


def get_address_desc(addr):
    if 0x01 <= addr <= 0x04:
        return "CFS Box %d" % addr
    elif addr == 0x21:
        return "MDLX (X-Belt)"
    elif addr == 0x22:
        return "MDLY (Y-Belt)"
    elif addr == 0x81:
        return "Motor Y"
    elif addr == 0x82:
        return "Motor X"
    elif addr == 0x83:
        return "Motor Z"
    elif addr == 0x84:
        return "Motor Z1"
    elif addr == 0x85:
        return "Motor E"
    elif 0x81 <= addr <= 0x8F:
        return "Motor (0x%02X)" % addr
    elif addr in (0xFE, 0xFF):
        return "Broadcast"
    return "Unknown (0x%02X)" % addr


def get_func_desc(addr, func):
    # Box functions
    if 0x01 <= addr <= 0x04 or addr in (0xFE, 0xFF):
        box_funcs = {
            0x04: "AUTO_BUFFER_SET",
            0x05: "BUFFER_STATE",
            0x08: "FILAMENT_MASK",
            0x0A: "BOX_STATE",
            0x0E: "ENCODER_QUERY",
            0x10: "LOAD_STAGE",
            0x11: "RETRACT_PHASE",
            0xA0: "CMD_ASSIGN",
            0xA1: "CMD_DISCOVER",
            0xA2: "CMD_HW_STATUS",
        }
        if func in box_funcs:
            return box_funcs[func]
    # Motor functions
    if 0x81 <= addr <= 0x8F:
        motor_funcs = {
            0x06: "SYS_PARAM",
            0x07: "FLASH_PARAM",
            0x0C: "PROTECTION",
            0x0E: "RS485_ADDR",
            0x0F: "TRANSPARENT",
            0x11: "STALL_MODE",
        }
        if func in motor_funcs:
            return motor_funcs[func]
    # Belt functions
    if addr in (0x21, 0x22):
        belt_funcs = {
            0: "READ_VERSION", 2: "READ_FLASH", 4: "WRITE_FLASH",
            6: "READ_ADC", 8: "MOVE_SLIDER"}
        if func in belt_funcs:
            return belt_funcs[func]
    return "0x%02X" % func


def build_485_frame(addr, func, payload=b"", header_byte=0x00):
    body = build_485_body(addr, func, payload, header_byte=header_byte)
    return bytes([PACK_HEAD]) + body + bytes([crc8(body[1:])])


class Serial_485_Wrapper:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self._reactor_thread_ident = threading.get_ident()
        self.gcode = self.printer.lookup_object("gcode")
        self.section_name = config.get_name()
        self.name = self.section_name.split()[-1]
        self.serial_port = config.get("serial", "/dev/ttyS5")
        self.baud = config.getint("baud", 230400, minval=1)
        self.default_timeout = config.getfloat(
            "default_timeout", 1.0, above=0.)
        self.read_timeout = config.getfloat("read_timeout", 0.05, above=0.)
        # Allow twice the maximum wire time, with headroom for UART batching.
        default_frame_timeout = max(
            0.1, 2. * (PACK_LEN_MAX + 3) * 10. / self.baud)
        self.frame_timeout = config.getfloat(
            "frame_timeout", default_frame_timeout, above=0.)
        self.connect_settle = config.getfloat(
            "connect_settle", 0.05, minval=0.)
        self.write_timeout = config.getfloat("write_timeout", 1.0, above=0.)
        self.read_chunk = config.getint("read_chunk", 4096, minval=1)
        self.max_queued_frames = config.getint(
            "max_queued_frames", 64, minval=1)

        self._serial = None
        self._reader_thread = None
        self._stop_reader = threading.Event()
        self._request_thread = None
        self._stop_request_worker = threading.Event()
        self._connect_lock = threading.Lock()
        self._tx_lock = threading.Lock()
        self._request_cond = threading.Condition()
        self._request_queue = deque()
        self._active_request = None
        self._request_session = None
        self._session_callers = {}
        self._priority_callers = {}
        self._request_seq = 0
        self._request_stop_error = None
        self._rx_cond = threading.Condition()
        self._rx_frames = deque()
        self._rx_buffer = bytearray()
        self._last_bus_activity = 0.0
        self._rx_partial_since = None
        self._connected = False
        self._accept_requests = False
        self._ready_timer = self.reactor.register_timer(
            self._ready_timer_handler)
        self._last_log_time = {}
        self._suppressed_counts = {}

        self._stats = {
            "connects": 0,
            "disconnects": 0,
            "tx_frames": 0,
            "tx_bytes": 0,
            "rx_frames": 0,
            "rx_bytes": 0,
            "rx_invalid_crc": 0,
            "rx_invalid_len": 0,
            "rx_incomplete_expired": 0,
            "rx_unmatched": 0,
            "rx_stale_dropped": 0,
            "timeouts": 0,
            "send_errors": 0,
            "reader_errors": 0,
        }

        for event, handler in (
                ("klippy:connect", self._handle_connect),
                ("klippy:disconnect", self._handle_disconnect),
                ("klippy:shutdown", self._handle_shutdown),
                ("klippy:firmware_restart", self._handle_firmware_restart)):
            self.printer.register_event_handler(event, handler)
        self.gcode.register_command(
            "SERIAL_STATUS", self.cmd_SERIAL_STATUS,
            desc="Show RS485 transport status and counters")
        _klog("init section=%s name=%s port=%s baud=%s",
              self.section_name, self.name, self.serial_port, self.baud)
    def _log_warning_ratelimited(self, key, msg, *args, interval=1.0):
        now = time.monotonic()
        last = self._last_log_time.get(key, 0.0)
        self._suppressed_counts[key] = self._suppressed_counts.get(key, 0) + 1
        if now - last >= interval:
            count = self._suppressed_counts[key]
            self._suppressed_counts[key] = 0
            self._last_log_time[key] = now
            suffix = ""
            if count > 1:
                suffix = " (suppressed %d similar warnings)" % (count - 1)
            _klog(msg + suffix, *args, level=logging.warning)

    def _handle_connect(self):
        _klog("received klippy:connect")
        self._accept_requests = True
        try:
            self._connect()
        except Exception:
            self._disconnect("connect_error")
            _klog("connect failed during klippy:connect",
                  level=logging.exception)

    def _handle_disconnect(self):
        self._disconnect("klippy:disconnect")

    def _handle_shutdown(self):
        self._disconnect("klippy:shutdown")

    def _handle_firmware_restart(self):
        self._disconnect("klippy:firmware_restart")

    def _connect(self):
        with self._connect_lock:
            if self._connected:
                return
            if not self._accept_requests or self.printer.is_shutdown():
                raise RuntimeError("serial485 transport is unavailable")
            if (self._reader_thread is not None
                    and self._reader_thread.is_alive()):
                raise RuntimeError("serial485 reader has not stopped")
            if (self._stop_request_worker.is_set()
                    and self._request_thread is not None
                    and self._request_thread.is_alive()):
                raise RuntimeError("serial485 request worker has not stopped")

            _klog("connect begin port=%s baud=%s",
                  self.serial_port, self.baud)
            import serial

            dev = serial.Serial(
                port=self.serial_port,
                baudrate=self.baud,
                timeout=self.read_timeout,
                write_timeout=self.write_timeout,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                xonxoff=False,
                rtscts=False,
                dsrdtr=False,
            )
            try:
                dev.reset_input_buffer()
            except OSError:
                pass
            try:
                dev.reset_output_buffer()
            except OSError:
                pass
            try:
                import termios
                attrs = termios.tcgetattr(dev.fileno())
                attrs[2] &= ~termios.HUPCL
                termios.tcsetattr(dev.fileno(), termios.TCSANOW, attrs)
            except (ImportError, OSError):
                # Some adapters do not support changing HUPCL.
                pass

            self._serial = dev
            self._rx_buffer = bytearray()
            self._rx_partial_since = None
            with self._rx_cond:
                self._last_bus_activity = time.monotonic()
                self._rx_frames.clear()
                self._rx_cond.notify()

            self._stop_reader.clear()
            self._reader_thread = threading.Thread(
                target=self._reader_loop,
                name="serial485-reader",
                daemon=True)
            self._connected = True
            self._stats["connects"] += 1
            self._reader_thread.start()
            if self.connect_settle > 0.0:
                time.sleep(self.connect_settle)
            _klog("connect complete port=%s baud=%s",
                  self.serial_port, self.baud)
            _klog("scheduling serial_485:ready")
            self._set_ready_timer_async(time.monotonic())

    def _ready_timer_handler(self, eventtime):
        if not self._connected or self._serial is None:
            _klog(
                "skipping serial_485:ready emit because transport disconnected")
            return self.reactor.NEVER
        try:
            self.printer.send_event("serial_485:ready")
            _klog("sending serial_485:ready")
        except Exception:
            _klog("failed sending serial_485:ready",
                  level=logging.exception)
        return self.reactor.NEVER

    def _set_ready_timer_async(self, when):
        def _cb(eventtime):
            self.reactor.update_timer(self._ready_timer, when)
        self.reactor.register_async_callback(_cb)

    def _disconnect(self, reason):
        with self._connect_lock:
            was_connected = self._connected
            _klog("disconnect begin reason=%s", reason)
            self._accept_requests = False
            self._set_ready_timer_async(self.reactor.NEVER)
            self._stop_reader.set()
            serial_dev = self._serial
            reader = self._reader_thread
            self._serial = None
            self._connected = False

            if serial_dev is not None:
                try:
                    serial_dev.close()
                except Exception:
                    _klog("close failed reason=%s", reason,
                          level=logging.exception)

            with self._rx_cond:
                self._rx_frames.clear()
                self._rx_cond.notify_all()
            self._stats["disconnects"] += 1
            _klog("disconnect complete reason=%s", reason)
        # A request may be waiting for _connect_lock. Never join its worker
        # while holding that lock, or disconnect and reconnect can deadlock.
        self._stop_request_worker_thread(
            RuntimeError("serial485 transport disconnected: %s" % reason))
        if (reader is not None and reader.is_alive()
                and reader is not threading.current_thread()):
            reader.join(timeout=1.0)
        if self._reader_thread is reader and (
                reader is None or not reader.is_alive()):
            self._reader_thread = None
        if was_connected:
            self.reactor.register_async_callback(
                lambda eventtime: self.printer.send_event(
                    "serial_485:disconnect", reason))

    def _ensure_connected(self):
        if not self._connected or self._serial is None:
            self._connect()

    def _ensure_request_worker(self):
        with self._request_cond:
            thread = self._request_thread
            if thread is not None and thread.is_alive():
                return
            self._stop_request_worker.clear()
            self._request_stop_error = None
            self._request_thread = threading.Thread(
                target=self._request_worker_loop,
                name="serial485-request",
                daemon=True)
            self._request_thread.start()

    def _stop_request_worker_thread(self, error=None):
        with self._request_cond:
            thread = self._request_thread
            if thread is None:
                return
            self._request_stop_error = error
            self._stop_request_worker.set()
            self._request_cond.notify()
        with self._rx_cond:
            self._rx_cond.notify()
        if thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=1.0)
        with self._request_cond:
            if self._request_thread is thread and not thread.is_alive():
                self._request_thread = None
            if not thread.is_alive():
                self._active_request = None
                self._request_session = None

    def _reader_loop(self):
        try:
            while not self._stop_reader.is_set():
                serial_dev = self._serial
                if serial_dev is None:
                    break
                try:
                    waiting = getattr(serial_dev, "in_waiting", 0)
                    data = serial_dev.read(
                        max(1, min(self.read_chunk, waiting or 1)))
                except Exception:
                    if self._stop_reader.is_set():
                        break
                    self._stats["reader_errors"] += 1
                    _klog("reader failure", level=logging.exception)
                    self._disconnect("reader_error")
                    break

                if data:
                    self._mark_bus_activity(time.monotonic())
                self._stats["rx_bytes"] += len(data)
                # Empty reads also advance incomplete-frame expiration.
                self._feed_rx(data)
        finally:
            pass

    def _feed_rx(self, data):
        self._rx_buffer.extend(data)
        while True:
            frame = self._extract_one_frame()
            if frame is None:
                return
            self._stats["rx_frames"] += 1
            with self._rx_cond:
                if len(self._rx_frames) >= self.max_queued_frames:
                    dropped_frame = self._rx_frames.popleft()
                    self._stats["rx_stale_dropped"] += 1
                    if len(dropped_frame) >= 5:
                        dropped_addr = dropped_frame[1]
                        dropped_func = dropped_frame[4]
                        dropped_len = dropped_frame[2]
                        self._log_warning_ratelimited(
                            "rx_stale_dropped",
                            "dropping oldest queued frame: "
                            "addr=%s (0x%02X) func=%s (0x%02X) len=%d",
                            get_address_desc(dropped_addr), dropped_addr,
                            get_func_desc(dropped_addr, dropped_func),
                            dropped_func,
                            dropped_len
                        )
                    else:
                        self._log_warning_ratelimited(
                            "rx_stale_dropped",
                            "dropping oldest queued frame: short frame len=%d",
                            len(dropped_frame)
                        )
                self._rx_frames.append(frame)
                self._rx_cond.notify()

    def _extract_one_frame(self):
        buf = self._rx_buffer
        while True:
            while buf and buf[0] != PACK_HEAD:
                del buf[0]
                self._rx_partial_since = None
            if not buf:
                self._rx_partial_since = None
                return None
            if len(buf) < 3:
                if self._expire_partial_frame():
                    continue
                return None
            frame_len = buf[2]
            if frame_len < PACK_LEN_MIN:
                self._stats["rx_invalid_len"] += 1
                self._log_warning_ratelimited(
                    ("invalid_len", frame_len),
                    "invalid frame len=%d", frame_len)
                del buf[0]
                self._rx_partial_since = None
                continue
            total_len = 3 + frame_len
            if len(buf) < total_len:
                if self._expire_partial_frame():
                    continue
                return None
            candidate = bytes(buf[:total_len])
            crc_ok, expected_crc, actual_crc = check_485_frame_crc(candidate)
            if not crc_ok:
                self._stats["rx_invalid_crc"] += 1
                self._log_warning_ratelimited(
                    ("invalid_crc", expected_crc, actual_crc),
                    "crc mismatch expected=0x%02x actual=0x%02x",
                    expected_crc, actual_crc)
                del buf[0]
                self._rx_partial_since = None
                continue
            del buf[:total_len]
            self._rx_partial_since = None
            return candidate

    def _expire_partial_frame(self):
        now = time.monotonic()
        if self._rx_partial_since is None:
            self._rx_partial_since = now
            return False
        if now - self._rx_partial_since < self.frame_timeout:
            return False
        del self._rx_buffer[0]
        self._rx_partial_since = None
        self._stats["rx_incomplete_expired"] += 1
        return True

    def _prepare_request(self, data):
        body = bytes(data)
        if len(body) < 4:
            raise ValueError("serial485 request body must be at least 4 bytes")
        if body[0] == PACK_HEAD:
            raise ValueError("serial485 request must be body, not wire frame")
        declared_len = body[1]
        if len(body) != declared_len + 1:
            raise ValueError(
                "serial485 request body length mismatch "
                "declared_len=%d actual=%d"
                % (declared_len, len(body)))
        wire = bytes([PACK_HEAD]) + body + bytes([crc8(body[1:])])
        return {
            "wire": wire,
            "addr": body[0],
            "func": body[3],
            "request_hex": body.hex(),
        }

    def _clear_pending_frames(self):
        with self._rx_cond:
            count = len(self._rx_frames)
            if count:
                self._rx_frames.clear()
                self._stats["rx_stale_dropped"] += count
                _klog(
                    "cleared %d stale queued frame(s)", count,
                    level=logging.warning)

    def _matches_response(self, request_addr, request_func, frame):
        if len(frame) < 6 or frame[0] != PACK_HEAD:
            return False

        resp_addr = frame[1]
        resp_func = frame[4]

        if request_addr not in (0xFE, 0xFF) and resp_addr != request_addr:
            return False
        if resp_func != request_func:
            return False
        return True

    def _wait_for_response(self, request_addr, request_func, timeout):
        deadline = time.monotonic() + timeout
        with self._rx_cond:
            while True:
                if self._stop_request_worker.is_set():
                    if self._request_stop_error is not None:
                        raise self._request_stop_error
                    return None
                while self._rx_frames:
                    frame = self._rx_frames.popleft()
                    if self._matches_response(
                            request_addr, request_func, frame):
                        return frame
                    self._stats["rx_unmatched"] += 1
                    self._log_warning_ratelimited(
                        ("unmatched", request_addr, request_func,
                         frame[1], frame[4]),
                        "ignoring unmatched frame: "
                        "req=%s (0x%02X)/%s (0x%02X) "
                        "resp=%s (0x%02X)/%s (0x%02X)",
                        get_address_desc(request_addr), request_addr,
                        get_func_desc(request_addr, request_func),
                        request_func,
                        get_address_desc(frame[1]), frame[1],
                        get_func_desc(frame[1], frame[4]), frame[4]
                    )

                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    self._stats["timeouts"] += 1
                    return None
                self._rx_cond.wait(timeout=remaining)

    def _collect_discovery_responses(self, timeout):
        """Receive all replies to one CFS discovery broadcast."""
        deadline = time.monotonic() + timeout
        responses = {}
        with self._rx_cond:
            while True:
                if self._stop_request_worker.is_set():
                    raise self._request_stop_error or RuntimeError(
                        "serial485 worker stopped")
                while self._rx_frames:
                    frame = self._rx_frames.popleft()
                    if (frame[1] == CFS_DISCOVERY_ADDR
                            and frame[4] == CFS_DISCOVERY_FUNC):
                        responses.setdefault(frame, None)
                    else:
                        self._stats["rx_unmatched"] += 1
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    if not responses:
                        self._stats["timeouts"] += 1
                    return tuple(responses)
                self._rx_cond.wait(timeout=remaining)

    def _next_request_id(self):
        with self._request_cond:
            self._request_seq += 1
            return self._request_seq

    @staticmethod
    def _caller():
        import greenlet

        return greenlet.getcurrent()

    @contextmanager
    def priority_requests(self):
        """Queue this caller's requests ahead of ordinary traffic.

        Only the queue order changes: the request already on the wire still
        finishes, and an open session still runs to its end first.
        """
        caller = self._caller()
        self._priority_callers[caller] = (
            self._priority_callers.get(caller, 0) + 1)
        try:
            yield
        finally:
            depth = self._priority_callers.pop(caller) - 1
            if depth:
                self._priority_callers[caller] = depth

    def _enqueue(self, pending):
        queue = self._request_queue
        if not pending.priority:
            queue.append(pending)
            return
        # Behind earlier priority requests, ahead of everything else.
        index = 0
        while index < len(queue) and queue[index].priority:
            index += 1
        queue.insert(index, pending)

    def _submit_request(
            self, request, timeout, attempts, session=None, control=None,
            only_if_idle=False):
        with self._request_cond:
            if not self._accept_requests or self.printer.is_shutdown():
                raise RuntimeError("serial485 transport is unavailable")
            if only_if_idle and (self._active_request is not None
                                 or self._request_queue
                                 or self._request_session is not None):
                return None
            self._ensure_request_worker()
            pending = _Serial485Request(
                self._next_request_id(), request, timeout, attempts,
                self.reactor.completion(), session=session, control=control,
                priority=self._caller() in self._priority_callers)
            self._enqueue(pending)
            self._request_cond.notify()
        return pending

    def _pop_request(self):
        if not self._request_queue:
            return None
        if self._request_session is None:
            return self._request_queue.popleft()
        for pending in self._request_queue:
            if pending.session is self._request_session:
                self._request_queue.remove(pending)
                return pending
        return None

    def _can_wait_on_reactor_completion(self):
        if threading.get_ident() != self._reactor_thread_ident:
            return False
        import greenlet

        current = greenlet.getcurrent()
        return hasattr(current, "timer")

    def _await_request_completion(self, pending):
        if self._can_wait_on_reactor_completion():
            result = pending.completion.wait()
        else:
            pending.done.wait()
            result = pending
        if result is None:
            raise RuntimeError("serial485 request wait ended without result")
        if result.error is not None:
            raise result.error
        return result.response

    def _request_worker_loop(self):
        try:
            while True:
                with self._request_cond:
                    pending = self._pop_request()
                    while (pending is None
                           and not self._stop_request_worker.is_set()):
                        self._request_cond.wait()
                        pending = self._pop_request()
                    if self._stop_request_worker.is_set():
                        error = self._request_stop_error
                        queued = list(self._request_queue)
                        self._request_queue.clear()
                        if pending is None and not queued:
                            return
                        if pending is None:
                            pending = queued[0]
                            extras = queued[1:]
                        else:
                            extras = queued
                    else:
                        error = None
                        extras = ()
                    for extra in extras:
                        extra.error = error
                        extra.done.set()
                        self.reactor.async_complete(extra.completion, extra)
                    self._active_request = pending
                try:
                    if error is not None:
                        raise error
                    self._process_request(pending)
                except Exception as e:
                    pending.error = e
                finally:
                    with self._request_cond:
                        if self._active_request is pending:
                            self._active_request = None
                    pending.done.set()
                    self.reactor.async_complete(pending.completion, pending)
        finally:
            with self._request_cond:
                self._request_session = None
                self._active_request = None

    def _process_request(self, pending):
        if pending.control == "begin":
            with self._request_cond:
                if self._request_session is not None:
                    raise RuntimeError(
                        "serial485 request session is already active")
                self._request_session = pending.session
            pending.response = True
            return
        if pending.control == "end":
            with self._request_cond:
                if self._request_session is not pending.session:
                    raise RuntimeError(
                        "serial485 request session is not active")
                self._request_session = None
                self._request_cond.notify_all()
            pending.response = True
            return
        request = pending.request
        for attempt in range(1, pending.attempts + 1):
            with self._tx_lock:
                self._ensure_connected()
                self._wait_for_bus_idle()
                self._clear_pending_frames()
                try:
                    tx_end = self._write_frame(request["wire"])
                except Exception:
                    self._stats["send_errors"] += 1
                    _klog(
                        "tx failure id=%d addr=0x%02x func=0x%02x",
                        pending.req_id, request["addr"], request["func"],
                        level=logging.exception)
                    self._disconnect("send_error")
                    raise

                # write() queues bytes; the response timeout must cover
                # time after transmission, not the remaining wire time.
                response_timeout = pending.timeout + max(
                    0., tx_end - time.monotonic())
                if pending.control == "cfs_discovery":
                    pending.response = self._collect_discovery_responses(
                        response_timeout)
                    return
                response = self._wait_for_response(
                    request["addr"], request["func"], response_timeout)
                if response is not None:
                    if (request["addr"] == CFS_ASSIGN_ADDR
                            and request["func"] == CFS_ASSIGN_FUNC):
                        # Assignment sends duplicate replies. Account for
                        # their remaining wire time before the next request.
                        extra = (CFS_ASSIGN_REPLIES - 1) * len(response)
                        self._mark_bus_activity(
                            time.monotonic() + self._wire_time(extra))
                    pending.response = response
                    return

                try:
                    self._wait_tx_empty()
                except Exception:
                    if not self._stop_request_worker.is_set():
                        self._stats["send_errors"] += 1
                        _klog("transmitter drain failed",
                              level=logging.exception)
                        self._disconnect("send_error")
                    raise

                _klog(
                    "timeout waiting for response id=%d attempt=%d/%d "
                    "addr=0x%02x func=0x%02x",
                    pending.req_id, attempt, pending.attempts,
                    request["addr"], request["func"], level=logging.warning)

        pending.response = None

    def _wire_time(self, byte_count):
        return byte_count * 10.0 / self.baud  # 8N1

    def _mark_bus_activity(self, when):
        with self._rx_cond:
            self._last_bus_activity = max(self._last_bus_activity, when)

    def _wait_tx_empty(self):
        """Bound the transmitter drain after a request received no reply."""
        serial_dev = self._serial
        if serial_dev is None:
            raise RuntimeError("serial485 transport is not connected")
        deadline = time.monotonic() + TX_EMPTY_LIMIT
        while not self._stop_request_worker.is_set():
            if serial_dev is not self._serial:
                raise RuntimeError("serial485 transport is not connected")
            try:
                lsr = struct.unpack("I", fcntl.ioctl(
                    serial_dev.fileno(), TIOCSERGETLSR,
                    struct.pack("I", 0)))[0]
            except OSError as exc:
                # Ports without line status retain the wire-time estimate.
                if exc.errno in (errno.ENOTTY, errno.EOPNOTSUPP):
                    return
                raise
            if lsr & TIOCSER_TEMT:
                self._mark_bus_activity(time.monotonic())
                return
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise RuntimeError("serial485 transmitter stayed busy")
            self._stop_request_worker.wait(min(0.0005, remaining))
        raise self._request_stop_error or RuntimeError(
            "serial485 worker stopped")

    def _wait_for_bus_idle(self):
        deadline = time.monotonic() + BUS_IDLE_TIMEOUT
        while not self._stop_request_worker.is_set():
            now = time.monotonic()
            with self._rx_cond:
                quiet_at = self._last_bus_activity + BUS_IDLE
            if now >= quiet_at:
                return
            if now >= deadline:
                self._stats["timeouts"] += 1
                raise RuntimeError("serial485 bus stayed busy")
            self._stop_request_worker.wait(min(quiet_at, deadline) - now)
        raise self._request_stop_error or RuntimeError(
            "serial485 worker stopped")

    def _write_frame(self, wire_frame):
        serial_dev = self._serial
        if serial_dev is None:
            raise RuntimeError("serial485 transport is not connected")
        if serial_dev.write(wire_frame) != len(wire_frame):
            raise RuntimeError("serial485 incomplete frame write")
        tx_end = time.monotonic() + self._wire_time(len(wire_frame))
        self._mark_bus_activity(tx_end)
        self._stats["tx_frames"] += 1
        self._stats["tx_bytes"] += len(wire_frame)
        return tx_end

    def _prepare_and_submit(
            self, data, timeout, attempts, session=None, only_if_idle=False):
        request = self._prepare_request(data)
        timeout = float(
            timeout if timeout is not None else self.default_timeout)
        if not math.isfinite(timeout) or timeout <= 0.:
            raise ValueError("serial485 timeout must be finite and > 0")
        if (isinstance(attempts, bool) or not isinstance(attempts, int)
                or attempts < 1):
            raise ValueError("serial485 attempts must be >= 1")
        if session is None:
            session = self._session_callers.get(self._caller())
        return self._submit_request(
            request, timeout, attempts, session=session,
            only_if_idle=only_if_idle)

    def _send_data_with_response(
            self, data, timeout=1.0, attempts=1, session=None):
        pending = self._prepare_and_submit(data, timeout, attempts, session)
        return self._await_request_completion(pending)

    def try_send_data_with_response(self, data, timeout):
        """Offer one background request only when the bus queue is idle.

        A false first return value means no transaction was queued. A true
        value with no response means an admitted transaction timed out.
        """
        pending = self._prepare_and_submit(data, timeout, 1, only_if_idle=True)
        if pending is None:
            return False, None
        return True, self._await_request_completion(pending)

    def cmd_send_data_with_response(self, data, timeout=1.0, attempts=1):
        return self._send_data_with_response(data, timeout, attempts)

    def collect_cfs_discovery(self):
        """Collect one fixed CFS A1 round through the bus worker."""
        request = self._prepare_request(build_485_body(
            CFS_DISCOVERY_ADDR, CFS_DISCOVERY_FUNC,
            (CFS_DISCOVERY_ADDR, CFS_DISCOVERY_ADDR)))
        session = self._session_callers.get(self._caller())
        pending = self._submit_request(
            request, CFS_DISCOVERY_WINDOW, 1, session=session,
            control="cfs_discovery")
        return self._await_request_completion(pending)

    def request_session(self):
        return _Serial485Session(self)

    def _session_control(self, token, control):
        pending = self._submit_request(
            None, 0.0, 1, session=token, control=control)
        return self._await_request_completion(pending)

    def stats(self, _eventtime=None):
        fields = self._status_fields()
        names = ("connected", "tx_frames", "rx_frames", "tx_bytes",
                 "rx_bytes", "timeouts", "crc_errors", "unmatched")
        return False, "serial485: " + " ".join(
            "%s=%s" % (name, fields[name]) for name in names)

    def _status_fields(self):
        with self._rx_cond:
            queued_frames = len(self._rx_frames)
        with self._request_cond:
            queued_requests = len(self._request_queue)
            request_worker_alive = (
                self._request_thread is not None
                and self._request_thread.is_alive())
            active_req = self._active_request
            active_request_id = (
                active_req.req_id if active_req is not None else None)
        return {
            "name": self.name,
            "port": self.serial_port,
            "baud": self.baud,
            "connected": self._connected,
            "queued_frames": queued_frames,
            "queued_requests": queued_requests,
            "active_request_id": active_request_id,
            "request_worker_alive": request_worker_alive,
            "buffered_bytes": len(self._rx_buffer),
            "connects": self._stats["connects"],
            "disconnects": self._stats["disconnects"],
            "tx_frames": self._stats["tx_frames"],
            "tx_bytes": self._stats["tx_bytes"],
            "rx_frames": self._stats["rx_frames"],
            "rx_bytes": self._stats["rx_bytes"],
            "crc_errors": self._stats["rx_invalid_crc"],
            "invalid_len": self._stats["rx_invalid_len"],
            "incomplete_expired": self._stats["rx_incomplete_expired"],
            "unmatched": self._stats["rx_unmatched"],
            "stale_dropped": self._stats["rx_stale_dropped"],
            "timeouts": self._stats["timeouts"],
            "send_errors": self._stats["send_errors"],
            "reader_errors": self._stats["reader_errors"],
        }

    def cmd_SERIAL_STATUS(self, gcmd):
        fields = self._status_fields()
        for prefix, names in (
                ("serial485", ("name", "port", "baud", "connected",
                               "queued_frames", "queued_requests",
                               "active_request_id", "request_worker_alive",
                               "buffered_bytes")),
                ("serial485 counters", ("connects", "disconnects",
                                        "tx_frames", "tx_bytes",
                                        "rx_frames", "rx_bytes")),
                ("serial485 errors", ("crc_errors", "invalid_len",
                                      "incomplete_expired",
                                      "unmatched", "stale_dropped",
                                      "timeouts", "send_errors",
                                      "reader_errors"))):
            gcmd.respond_info(prefix + " " + " ".join(
                "%s=%s" % (name, fields[name]) for name in names))

    def get_status(self, eventtime):
        return self._status_fields()


def load_config_prefix(config):
    return Serial_485_Wrapper(config)

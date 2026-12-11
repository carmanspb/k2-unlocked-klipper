# Tests for the K2 RS-485 transport without printer hardware.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import importlib.util
import logging
from pathlib import Path
import queue
import sys
import threading
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location(
    "k2_serial_485", ROOT / "klippy/extras/serial_485.py")
transport = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(transport)


class Completion:
    def __init__(self):
        self.event = threading.Event()
        self.result = None

    def complete(self, result):
        self.result = result
        self.event.set()


class Reactor:
    NEVER = 9999999999999999.

    def register_timer(self, callback):
        return callback

    def register_async_callback(self, callback):
        callback(0.)

    def update_timer(self, timer, when):
        pass

    def completion(self):
        return Completion()

    def async_complete(self, completion, result):
        completion.complete(result)


class Printer:
    def __init__(self):
        self.reactor = Reactor()
        self.handlers = {}
        self.shutdown = False
        self.events = []

    def get_reactor(self):
        return self.reactor

    def lookup_object(self, name):
        if name == "gcode":
            return mock.Mock()
        raise KeyError(name)

    def register_event_handler(self, event, callback):
        self.handlers[event] = callback

    def send_event(self, event, *args):
        self.events.append(event)

    def is_shutdown(self):
        return self.shutdown


class Config:
    def __init__(self, printer):
        self.printer = printer

    def get_printer(self):
        return self.printer

    def get_name(self):
        return "serial_485 serial485"

    def get(self, name, default):
        return default

    def getint(self, name, default, **kwargs):
        return default

    def getfloat(self, name, default, **kwargs):
        return 0. if name == "connect_settle" else default


class SerialDevice:
    def __init__(self):
        self.rx = queue.Queue()
        self.writes = []
        self.closed = False
        self.written = threading.Event()
        self.on_write = self.reply

    def reset_input_buffer(self):
        pass

    def reset_output_buffer(self):
        pass

    def fileno(self):
        raise OSError("fake serial device")

    def read(self, count):
        try:
            data = self.rx.get(timeout=.01)
        except queue.Empty:
            return b""
        if isinstance(data, Exception):
            raise data
        return data

    def reply(self, wire):
        self.rx.put(transport.build_485_frame(
            wire[1], wire[4], b"\x01", header_byte=0))

    def write(self, wire):
        self.writes.append(wire)
        if self.on_write is not None:
            self.on_write(wire)
        self.written.set()
        return len(wire)

    def flush(self):
        pass

    def close(self):
        self.closed = True
        self.rx.put(b"")


class FramingTests(unittest.TestCase):
    def setUp(self):
        self.bus = transport.Serial_485_Wrapper(Config(Printer()))

    def test_belt_request_waits_for_bus_silence(self):
        self.bus._last_bus_activity = 1.
        with mock.patch.object(transport.time, "monotonic",
                               side_effect=[1., 1.01]):
            with mock.patch.object(self.bus._stop_request_worker,
                                   "wait") as wait:
                self.bus._wait_for_bus_idle(0x21)
        wait.assert_called_once()
        self.assertAlmostEqual(
            wait.call_args.args[0], transport.BELT_BUS_IDLE)

    def test_non_belt_request_skips_bus_silence(self):
        self.bus._last_bus_activity = 1.
        with mock.patch.object(self.bus._stop_request_worker, "wait") as wait:
            self.bus._wait_for_bus_idle(0x81)
        wait.assert_not_called()

    def test_captured_motor_frames(self):
        for mode, captured in (
                (1, "f781040011011d"), (2, "f7810400110214")):
            wire = transport.build_485_frame(0x81, 0x11, bytes([mode]))
            self.assertEqual(wire.hex(), captured)
            self.assertTrue(transport.check_485_frame_crc(wire)[0])

    def test_partial_and_concatenated_replies(self):
        first = transport.build_485_frame(1, 0x0a, b"\xf7\x01")
        second = transport.build_485_frame(0x81, 0x0c)
        self.bus._feed_rx(b"noise" + first[:4])
        self.assertFalse(self.bus._rx_frames)
        self.bus._feed_rx(first[4:] + second)
        self.assertEqual(list(self.bus._rx_frames), [first, second])

    def test_invalid_length_does_not_strand_buffered_reply(self):
        good = transport.build_485_frame(1, 0x0a)
        self.bus._feed_rx(b"\xf7\x01\x00" + good)
        self.assertEqual(list(self.bus._rx_frames), [good])
        self.assertEqual(self.bus._stats["rx_invalid_len"], 1)

    def test_bad_crc_does_not_strand_buffered_reply(self):
        good = transport.build_485_frame(1, 0x0a)
        bad = good[:-1] + bytes([good[-1] ^ 1])
        self.bus._feed_rx(bad + good)
        self.assertEqual(list(self.bus._rx_frames), [good])
        self.assertEqual(self.bus._stats["rx_invalid_crc"], 1)

    def test_queue_is_bounded(self):
        self.bus.max_queued_frames = 2
        frames = [transport.build_485_frame(a, 0x0a) for a in (1, 2, 3)]
        self.bus._feed_rx(b"".join(frames))
        self.assertEqual(list(self.bus._rx_frames), frames[1:])
        self.assertEqual(self.bus._stats["rx_stale_dropped"], 1)

    def test_incomplete_length_expires_without_new_bytes(self):
        good = transport.build_485_frame(1, 0x0a)
        with mock.patch.object(transport.time, "monotonic") as clock:
            clock.return_value = 100.
            self.bus._feed_rx(b"\xf7\x01\xff" + good)
            self.assertFalse(self.bus._rx_frames)
            clock.return_value += self.bus.frame_timeout + .001
            self.bus._feed_rx(b"")
        self.assertEqual(list(self.bus._rx_frames), [good])
        self.assertEqual(self.bus.get_status(0.)["incomplete_expired"], 1)

    def test_fragmented_maximum_frame_survives_before_deadline(self):
        frame = transport.build_485_frame(1, 0x0a, b"\xf7" * 252)
        with mock.patch.object(transport.time, "monotonic") as clock:
            clock.return_value = 100.
            self.bus._feed_rx(frame[:3])
            clock.return_value += self.bus.frame_timeout / 2.
            self.bus._feed_rx(frame[3:100])
            self.bus._feed_rx(b"")
            self.assertFalse(self.bus._rx_frames)
            self.bus._feed_rx(frame[100:])
        self.assertEqual(list(self.bus._rx_frames), [frame])
        self.assertEqual(self.bus.get_status(0.)["incomplete_expired"], 0)

    def test_reject_malformed_frames_and_requests(self):
        good = transport.build_485_frame(1, 0x0a)
        for bad in (b"", good[:3], good[:-1], good + b"x",
                    b"\x00" + good[1:]):
            with self.subTest(frame=bad):
                self.assertFalse(transport.check_485_frame_crc(bad)[0])
        for bad in (b"", good, b"\x01\x09\x00\x0a"):
            with self.subTest(body=bad):
                with self.assertRaises(ValueError):
                    self.bus._prepare_request(bad)

    def test_payload_and_address_bounds(self):
        wire = transport.build_485_frame(4, 0x0a, b"x" * 252)
        self.assertEqual(len(wire), 258)
        self.assertTrue(transport.check_485_frame_crc(wire)[0])
        with self.assertRaises(ValueError):
            transport.build_485_frame(1, 0x0a, b"x" * 253)
        for address in (-1, 256, True):
            with self.assertRaises(ValueError):
                transport.build_485_frame(address, 0x0a)


class RequestTests(unittest.TestCase):
    def setUp(self):
        self.printer = Printer()
        self.bus = transport.Serial_485_Wrapper(Config(self.printer))
        self.bus._caller = threading.current_thread
        self.bus._can_wait_on_reactor_completion = lambda: False
        self.device = SerialDevice()
        self.serial_patch = mock.patch(
            "serial.Serial", return_value=self.device)
        self.serial_patch.start()
        self.bus._handle_connect()
        self.body = transport.build_485_body(1, 0x0a)

    def tearDown(self):
        self.bus._handle_disconnect()
        self.serial_patch.stop()
        self.assertFalse(self.bus.get_status(0.)["request_worker_alive"])

    def submit(self, **kwargs):
        return self.bus._submit_request(
            self.bus._prepare_request(self.body),
            kwargs.pop("timeout", .5), 1, **kwargs)

    def result(self, pending):
        self.assertTrue(pending.done.wait(2.), "request worker did not finish")
        if pending.error is not None:
            raise pending.error
        return pending.response

    def test_matching_ignores_wrong_address_and_function(self):
        expected = transport.build_485_frame(1, 0x0a, header_byte=2)
        self.device.on_write = lambda wire: self.device.rx.put(
            transport.build_485_frame(2, 0x0a)
            + transport.build_485_frame(1, 0x05) + expected)
        self.assertEqual(self.bus.cmd_send_data_with_response(self.body),
                         expected)
        self.assertEqual(self.bus.get_status(0.)["unmatched"], 2)

    def test_broadcast_accepts_reply_from_assigned_device(self):
        body = transport.build_485_body(0xfe, 0xa1)
        reply = transport.build_485_frame(4, 0xa1)
        self.device.on_write = lambda wire: self.device.rx.put(reply)
        self.assertEqual(self.bus.cmd_send_data_with_response(body), reply)

    def test_timeout_does_not_retry_without_explicit_request(self):
        self.device.on_write = None
        self.assertIsNone(self.bus.cmd_send_data_with_response(
            self.body, timeout=.01))
        self.assertEqual(len(self.device.writes), 1)
        self.assertIsNone(self.bus.cmd_send_data_with_response(
            self.body, timeout=.01, attempts=2))
        self.assertEqual(len(self.device.writes), 3)
        self.assertEqual(self.bus.get_status(0.)["timeouts"], 3)

    def test_reader_recovers_incomplete_frame_on_empty_reads(self):
        expected = transport.build_485_frame(1, 0x0a)
        self.bus.frame_timeout = .02
        self.device.on_write = lambda wire: self.device.rx.put(
            b"\xf7\x01\xff" + expected)
        self.assertEqual(self.bus.cmd_send_data_with_response(
            self.body, timeout=.5), expected)
        self.assertEqual(self.bus.get_status(0.)["incomplete_expired"], 1)

    def test_invalid_wait_parameters_do_not_send(self):
        for timeout in (0, -1, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                self.bus.cmd_send_data_with_response(self.body, timeout)
        for attempts in (0, -1, True, 1.5, "2"):
            with self.assertRaises(ValueError):
                self.bus.cmd_send_data_with_response(
                    self.body, attempts=attempts)
        self.assertEqual(self.device.writes, [])

    def test_disconnect_cancels_active_and_queued_requests(self):
        self.device.on_write = None
        active = self.submit(timeout=30.)
        self.assertTrue(self.device.written.wait(1.))
        queued = self.submit()
        self.bus._handle_disconnect()
        for pending in (active, queued):
            with self.assertRaisesRegex(RuntimeError, "disconnected"):
                self.result(pending)
        self.assertTrue(self.device.closed)
        with self.assertRaisesRegex(RuntimeError, "unavailable"):
            self.bus.cmd_send_data_with_response(self.body)

    def test_shutdown_and_restart_cancel_requests(self):
        for event in ("klippy:shutdown", "klippy:firmware_restart"):
            with self.subTest(event=event):
                self.device.on_write = None
                self.device.written.clear()
                pending = self.submit(timeout=30.)
                self.assertTrue(self.device.written.wait(1.))
                self.printer.handlers[event]()
                with self.assertRaisesRegex(RuntimeError, "disconnected"):
                    self.result(pending)
                self.bus._handle_connect()

    def test_short_write_disconnects_instead_of_retrying(self):
        with mock.patch.object(self.device, "write", return_value=1):
            with self.assertRaisesRegex(RuntimeError, "incomplete"):
                self.bus.cmd_send_data_with_response(self.body)
        self.assertFalse(self.bus.get_status(0.)["connected"])

    def test_reader_failure_cancels_waiters(self):
        self.device.on_write = None
        pending = self.submit(timeout=30.)
        self.assertTrue(self.device.written.wait(1.))
        self.device.rx.put(OSError("UART disconnected"))
        with self.assertRaisesRegex(RuntimeError, "reader_error"):
            self.result(pending)
        self.assertFalse(self.bus.get_status(0.)["connected"])

    def test_session_excludes_foreign_requests_even_with_priority(self):
        with self.bus.request_session() as session:
            with self.bus.priority_requests():
                foreign = self.submit()
            self.assertIsNotNone(session.cmd_send_data_with_response(self.body))
            self.assertFalse(foreign.done.is_set())
            # Calls through the wrapper inherit their caller's session.
            self.assertIsNotNone(
                self.bus.cmd_send_data_with_response(self.body))
            self.assertFalse(foreign.done.is_set())
            with self.assertRaisesRegex(RuntimeError, "nested sessions"):
                with self.bus.request_session():
                    pass
        self.assertIsNotNone(self.result(foreign))

    def test_session_releases_after_exception(self):
        with self.assertRaisesRegex(ValueError, "operation failed"):
            with self.bus.request_session():
                raise ValueError("operation failed")
        self.assertIsNotNone(self.bus.cmd_send_data_with_response(self.body))

    def test_priority_does_not_interrupt_inflight_request(self):
        self.device.on_write = None
        active = self.submit()
        self.assertTrue(self.device.written.wait(1.))
        ordinary = self.submit()
        with self.bus.priority_requests():
            priority = self.submit()
        self.assertFalse(active.done.is_set())
        with self.bus._request_cond:
            self.assertEqual(list(self.bus._request_queue),
                             [priority, ordinary])
        self.device.on_write = self.device.reply
        self.device.reply(self.device.writes[0])
        for pending in (active, priority, ordinary):
            self.assertIsNotNone(self.result(pending))

    def test_ready_event_and_status(self):
        self.bus._ready_timer_handler(0.)
        self.assertEqual(self.printer.events, ["serial_485:ready"])
        self.assertTrue(self.bus.get_status(0.)["connected"])
        self.bus._handle_disconnect()
        self.bus._ready_timer_handler(0.)
        self.assertEqual(self.printer.events,
                         ["serial_485:ready", "serial_485:disconnect"])


class RealReactorTests(unittest.TestCase):
    def setUp(self):
        sys.path.insert(0, str(ROOT / "klippy"))
        import reactor

        self.printer = Printer()
        self.reactor = self.printer.reactor = reactor.SelectReactor()
        self.bus = transport.Serial_485_Wrapper(Config(self.printer))
        self.device = SerialDevice()
        self.ticks = 0
        self.completed = False

    def tearDown(self):
        self.bus._handle_disconnect()
        self.reactor.finalize()
        sys.path.remove(str(ROOT / "klippy"))

    def run_operation(self, operation):
        def heartbeat(eventtime):
            self.ticks += 1
            return eventtime + .005

        def watchdog(eventtime):
            self.bus._handle_disconnect()
            self.reactor.end()
            return self.reactor.NEVER

        def run(eventtime):
            self.bus._handle_connect()
            try:
                operation()
                self.completed = True
            finally:
                self.reactor.end()

        self.reactor.register_timer(heartbeat, self.reactor.NOW)
        self.reactor.register_timer(
            watchdog, self.reactor.monotonic() + 2.)
        self.reactor.register_callback(run)
        with mock.patch("serial.Serial", return_value=self.device):
            self.reactor.run()
        self.assertTrue(self.completed, "reactor operation did not finish")
        self.assertGreater(self.ticks, 1, "transport blocked the reactor")

    def test_requests_yield_to_reactor_during_session(self):
        timers = []

        def delayed_reply(wire):
            timer = threading.Timer(.03, self.device.reply, (wire,))
            timers.append(timer)
            timer.start()

        self.device.on_write = delayed_reply

        def operation():
            self.assertTrue(self.bus._can_wait_on_reactor_completion())
            with self.bus.request_session() as session:
                body = transport.build_485_body(1, 0x0a)
                self.assertIsNotNone(session.cmd_send_data_with_response(body))
                self.assertIsNotNone(
                    self.bus.cmd_send_data_with_response(body))

        try:
            self.run_operation(operation)
        finally:
            for timer in timers:
                timer.join(timeout=1.)

    def test_disconnect_unblocks_reactor_completion(self):
        self.device.on_write = None

        def disconnect(eventtime):
            self.bus._handle_disconnect()

        def operation():
            self.reactor.register_callback(
                disconnect, self.reactor.monotonic() + .03)
            with self.assertRaisesRegex(RuntimeError, "disconnected"):
                self.bus.cmd_send_data_with_response(
                    transport.build_485_body(1, 0x0a), timeout=30.)

        self.run_operation(operation)


if __name__ == "__main__":
    logging.disable(logging.CRITICAL)
    unittest.main()

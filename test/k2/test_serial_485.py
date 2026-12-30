# Tests for the K2 RS-485 transport without printer hardware.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import errno
import importlib.util
import logging
from pathlib import Path
import queue
import struct
import sys
import threading
import time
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
        self.write_times = []
        self.closed = False
        self.written = threading.Event()
        self.on_write = self.reply

    def reset_input_buffer(self):
        pass

    def reset_output_buffer(self):
        pass

    def fileno(self):
        raise OSError(errno.ENOTTY, "fake serial device")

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
        self.write_times.append(time.monotonic())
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

    def test_waits_for_bus_silence_rechecking_new_rx(self):
        self.bus._last_bus_activity = 1.
        clock = [1.]

        def wait(duration):
            clock[0] += duration
            if len(waits.call_args_list) == 1:
                self.bus._mark_bus_activity(clock[0] - .001)

        with mock.patch.object(transport.time, "monotonic",
                               side_effect=lambda: clock[0]):
            with mock.patch.object(self.bus._stop_request_worker, "wait",
                                   side_effect=wait) as waits:
                self.bus._wait_for_bus_idle()
        self.assertEqual(waits.call_count, 2)
        self.assertAlmostEqual(waits.call_args_list[0].args[0],
                               transport.BUS_IDLE)
        self.assertAlmostEqual(clock[0], 1. + 2 * transport.BUS_IDLE - .001)

    def test_busy_bus_is_bounded_without_a_write(self):
        self.bus._last_bus_activity = 1.
        clock = [1.]

        def wait(duration):
            clock[0] += duration
            self.bus._mark_bus_activity(clock[0])

        with mock.patch.object(transport.time, "monotonic",
                               side_effect=lambda: clock[0]):
            with mock.patch.object(self.bus._stop_request_worker, "wait",
                                   side_effect=wait):
                with self.assertRaisesRegex(RuntimeError, "bus stayed busy"):
                    self.bus._wait_for_bus_idle()
        self.assertAlmostEqual(clock[0], 1. + transport.BUS_IDLE_TIMEOUT)
        self.assertEqual(self.bus._stats["timeouts"], 1)

    def test_wait_for_idle_stops_without_sending(self):
        self.bus._last_bus_activity = 1.
        self.bus._request_stop_error = RuntimeError("disconnect")
        with mock.patch.object(transport.time, "monotonic", return_value=1.):
            with mock.patch.object(self.bus._stop_request_worker, "wait",
                                   side_effect=lambda *_:
                                   self.bus._stop_request_worker.set()):
                with self.assertRaisesRegex(RuntimeError, "disconnect"):
                    self.bus._wait_for_bus_idle()

    def test_activity_timestamp_never_moves_backwards(self):
        self.bus._mark_bus_activity(2.)
        self.bus._mark_bus_activity(1.)
        self.assertEqual(self.bus._last_bus_activity, 2.)

    def test_tx_accounting_is_wire_time_not_flush(self):
        serial = self.bus._serial = mock.Mock()
        wire = transport.build_485_frame(1, 0x0a, bytes(range(100)))
        serial.write.return_value = len(wire)
        with mock.patch.object(transport.time, "monotonic", return_value=1.):
            self.bus._write_frame(wire)
        serial.flush.assert_not_called()
        self.assertAlmostEqual(self.bus._last_bus_activity,
                               1. + len(wire) * 10. / self.bus.baud)
        self.assertEqual(self.bus._stats["tx_bytes"], len(wire))

    def test_tx_empty_uses_actual_uart_and_never_shortens_estimate(self):
        serial = self.bus._serial = mock.Mock()
        serial.fileno.return_value = 7
        self.bus._last_bus_activity = 2.
        line_status = [struct.pack("I", 0),
                       struct.pack("I", transport.TIOCSER_TEMT)]
        with mock.patch.object(transport.time, "monotonic", return_value=1.):
            with mock.patch.object(transport.fcntl, "ioctl",
                                   side_effect=line_status) as ioctl:
                with mock.patch.object(self.bus._stop_request_worker,
                                       "wait") as wait:
                    self.bus._wait_tx_empty()
        self.assertEqual(ioctl.call_count, 2)
        ioctl.assert_called_with(7, transport.TIOCSERGETLSR,
                                 struct.pack("I", 0))
        wait.assert_called_once()
        self.assertEqual(self.bus._last_bus_activity, 2.)

    def test_tx_empty_unsupported_uses_wire_estimate(self):
        serial = self.bus._serial = mock.Mock()
        serial.fileno.return_value = 7
        self.bus._last_bus_activity = 2.
        for code in (errno.ENOTTY, errno.EOPNOTSUPP):
            with self.subTest(errno=code):
                with mock.patch.object(transport.fcntl, "ioctl",
                                       side_effect=OSError(
                                           code, "unsupported")):
                    self.bus._wait_tx_empty()
                self.assertEqual(self.bus._last_bus_activity, 2.)

    def test_tx_empty_is_bounded(self):
        serial = self.bus._serial = mock.Mock()
        serial.fileno.return_value = 7
        clock = [1.]

        def wait(duration):
            clock[0] += duration

        with mock.patch.object(transport.time, "monotonic",
                               side_effect=lambda: clock[0]):
            with mock.patch.object(transport.fcntl, "ioctl",
                                   return_value=struct.pack("I", 0)):
                with mock.patch.object(self.bus._stop_request_worker, "wait",
                                       side_effect=wait):
                    with self.assertRaisesRegex(
                            RuntimeError, "transmitter stayed busy"):
                        self.bus._wait_tx_empty()
        self.assertAlmostEqual(clock[0], 1. + transport.TX_EMPTY_LIMIT)

    def test_tx_empty_stop_does_not_poll_again(self):
        serial = self.bus._serial = mock.Mock()
        serial.fileno.return_value = 7
        self.bus._request_stop_error = RuntimeError("disconnect")
        with mock.patch.object(transport.fcntl, "ioctl",
                               return_value=struct.pack("I", 0)) as ioctl:
            with mock.patch.object(self.bus._stop_request_worker, "wait",
                                   side_effect=lambda *_:
                                   self.bus._stop_request_worker.set()):
                with self.assertRaisesRegex(RuntimeError, "disconnect"):
                    self.bus._wait_tx_empty()
        ioctl.assert_called_once()

    def test_response_timeout_starts_after_estimated_wire_end(self):
        # With the UART queued, a 258-byte request takes ~11.2 ms at
        # 230400 baud. A reply one ms after transmission is valid even
        # when the caller only grants a five-ms response timeout.
        maximum = transport.build_485_body(
            1, 0x0a, bytes(transport.PACK_LEN_MAX - transport.PACK_LEN_MIN))
        request = self.bus._prepare_request(maximum)
        wire_time = self.bus._wire_time(len(request["wire"]))
        self.assertEqual(len(request["wire"]), 258)
        serial = self.bus._serial = mock.Mock()
        serial.write.return_value = 258
        self.bus._ensure_connected = mock.Mock()
        self.bus._wait_for_bus_idle = mock.Mock()
        response = transport.build_485_frame(1, 0x0a)
        clock = [1.]

        def wait_response(addr, func, timeout):
            self.assertEqual((addr, func), (1, 0x0a))
            # A real write is asynchronous; simulate the receiver's arrival
            # independently of the host's response deadline.
            arrival = 1. + wire_time + .001
            deadline = clock[0] + timeout
            clock[0] = min(arrival, deadline)
            return response if arrival <= deadline else None

        pending = transport._Serial485Request(
            1, request, .005, 1, Completion())
        with mock.patch.object(transport.time, "monotonic",
                               side_effect=lambda: clock[0]):
            with mock.patch.object(self.bus, "_wait_for_response",
                                   side_effect=wait_response) as wait:
                with mock.patch.object(self.bus, "_wait_tx_empty") as drain:
                    self.bus._process_request(pending)
        self.assertEqual(pending.response, response)
        wait.assert_called_once()
        self.assertAlmostEqual(wait.call_args.args[2], wire_time + .005)
        drain.assert_not_called()
        serial.write.assert_called_once()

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

    def test_bus_wide_idle_with_sustained_mixed_requests(self):
        checked = []

        def check_and_reply(wire):
            with self.bus._rx_cond:
                prior = self.bus._last_bus_activity
            elapsed = self.device.write_times[-1] - prior
            self.assertGreaterEqual(elapsed, transport.BUS_IDLE)
            checked.append(wire[1])
            self.device.reply(wire)

        self.device.on_write = check_and_reply
        for model, motors, belts in (
                ("plus", (0x81, 0x82, 0x83, 0x84), (0x21, 0x22)),
                ("pro", (0x81, 0x82), ())):
            for units in range(5):
                with self.subTest(model=model, cfs_units=units):
                    traffic = ([(addr, 0x0a) for addr in range(1, units + 1)]
                               + [(addr, 0x0c) for addr in motors]
                               + [(addr, 0) for addr in belts])
                    for address, func in traffic * 2:
                        response = self.bus.cmd_send_data_with_response(
                            transport.build_485_body(address, func),
                            timeout=.1)
                        self.assertEqual(response[1], address)
                        self.assertEqual(response[4], func)
        self.assertGreater(len(checked), 100)

    def test_cfs_assignment_reserves_duplicate_reply_wire_time(self):
        sys.path.insert(0, str(ROOT / "klippy"))
        try:
            from extras.box_protocol import AutoAddressClient
        finally:
            sys.path.remove(str(ROOT / "klippy"))

        id1, id2 = bytes(range(1, 13)), bytes(range(2, 14))
        first = transport.build_485_frame(1, 0xa0, b"\x01\x00" + id1)
        second = transport.build_485_frame(2, 0xa0, b"\x01\x00" + id2)
        client = AutoAddressClient(self.bus)
        self.device.on_write = lambda wire: self.device.rx.put(first)
        with mock.patch.object(self.bus, "_wire_time",
                               wraps=self.bus._wire_time) as wire_time:
            self.assertEqual(client.assign(id1, 1).uniid, id1)
            wire_time.assert_any_call(2 * len(first))
        reserved = self.bus._last_bus_activity
        idle = self.bus._wait_for_bus_idle

        def enter_idle():
            # The two duplicate replies arrive after the first assignment
            # returned, but before the second broadcast can be sent.
            self.device.rx.put(first * 2)
            with self.bus._rx_cond:
                if not self.bus._rx_cond.wait_for(
                        lambda: len(self.bus._rx_frames) == 2, timeout=1.):
                    raise RuntimeError("assignment replies not observed")
            idle()

        self.device.on_write = lambda wire: self.device.rx.put(second)
        with mock.patch.object(self.bus, "_wait_for_bus_idle",
                               side_effect=enter_idle):
            self.assertEqual(client.assign(id2, 2).uniid, id2)
        self.assertGreaterEqual(self.device.write_times[-1] - reserved,
                                transport.BUS_IDLE)
        self.assertEqual(self.bus._stats["rx_stale_dropped"], 2)

    def test_startup_a1_retry_keeps_late_identity_in_discovery(self):
        sys.path.insert(0, str(ROOT / "klippy"))
        try:
            from extras.box_protocol import AutoAddressClient
        finally:
            sys.path.remove(str(ROOT / "klippy"))

        uid = bytes(range(1, 13))
        late = transport.build_485_frame(0xfe, 0xa1, b"\x01\x00" + uid)
        first_write = threading.Event()
        attempts = []

        def reply_to_write(wire):
            attempts.append((wire[1], wire[4]))
            if wire[4] == 0xa1:
                if len(attempts) == 1:
                    first_write.set()
                else:
                    # The response arrives only after the first deadline.
                    self.device.rx.put(late)
            else:
                self.device.reply(wire)

        self.device.on_write = reply_to_write
        client = AutoAddressClient(self.bus)
        found = []
        thread = threading.Thread(target=lambda: found.append(
            client.discover(timeout=.05, attempts=2)))
        thread.start()
        self.assertTrue(first_write.wait(1.))
        self.body = transport.build_485_body(0xff, 0x0e)
        motor = self.submit()
        thread.join(2.)
        self.assertFalse(thread.is_alive())
        self.assertEqual(found[0].uniid, uid)
        self.assertIsNotNone(self.result(motor))
        self.assertEqual(attempts, [(0xfe, 0xa1), (0xfe, 0xa1), (0xff, 0x0e)])
        self.assertEqual(self.bus.get_status(0.)["timeouts"], 1)

    def test_startup_enumeration_recovers_the_missing_last_unit(self):
        sys.path.insert(0, str(ROOT / "klippy"))
        try:
            from extras.box_addr import AutoAddressManager
            from extras.box_protocol import AutoAddressClient
        finally:
            sys.path.remove(str(ROOT / "klippy"))

        for count, assigned in ((1, []), (4, [2, 4])):
            with self.subTest(count=count, assigned=assigned):
                ids = [bytes([number]) * 12
                       for number in range(1, count + 1)]
                online = dict(zip(assigned, ids))
                remaining = ids[len(assigned):]
                last_missed = False

                def respond(wire):
                    nonlocal last_missed
                    address, command = wire[1], wire[4]
                    if command == 0xa1:
                        if not remaining:
                            return
                        if len(remaining) == 1 and not last_missed:
                            last_missed = True
                            return
                        uid = remaining[0]
                    elif command == 0xa0:
                        address = wire[5]
                        uid = bytes(wire[6:-1])
                        self.assertEqual(remaining.pop(0), uid)
                        self.assertNotIn(address, online)
                        online[address] = uid
                    elif command == 0xa2 and address in online:
                        uid = online[address]
                    else:
                        return
                    self.device.rx.put(transport.build_485_frame(
                        address, command, b"\x01\x00" + uid))

                self.device.on_write = respond
                client = AutoAddressClient(self.bus)
                query, discover = client.query, client.discover
                with (mock.patch.object(client, "query",
                        side_effect=lambda address: query(
                            address, timeout=.02)),
                      mock.patch.object(client, "discover",
                        side_effect=lambda **kwargs: discover(
                            timeout=.02, **kwargs))):
                    verified = []
                    result = AutoAddressManager(4).enumerate(
                        client, on_verified=verified.append)
                self.assertTrue(last_missed)
                self.assertEqual(result.online, online)
                self.assertEqual(set(result.online.values()), set(ids))
                self.assertEqual(result.errors, ())
                self.assertEqual(set(verified), set(online))
                self.assertEqual(remaining, [])

    def test_startup_a1_reply_during_retry_idle_is_not_discarded(self):
        sys.path.insert(0, str(ROOT / "klippy"))
        try:
            from extras.box_protocol import AutoAddressClient
        finally:
            sys.path.remove(str(ROOT / "klippy"))

        uid = bytes(range(1, 13))
        other_uid = bytes(range(2, 14))
        stale = transport.build_485_frame(
            0xfe, 0xa1, b"\x01\x00" + other_uid)
        late = transport.build_485_frame(0xfe, 0xa1, b"\x01\x00" + uid)
        unrelated = transport.build_485_frame(0xff, 0x0e)
        wrong_address = transport.build_485_frame(
            2, 0xa1, b"\x01\x00" + other_uid)
        bad_crc = late[:-1] + bytes([late[-1] ^ 1])
        client = AutoAddressClient(self.bus)
        idle = self.bus._wait_for_bus_idle
        self.device.on_write = None

        def enter_idle():
            frames = (stale if not self.device.writes else
                      unrelated + wrong_address + bad_crc + late)
            self.device.rx.put(frames)
            with self.bus._rx_cond:
                if not self.bus._rx_cond.wait_for(
                        lambda: len(self.bus._rx_frames) >= (
                            1 if not self.device.writes else 3), timeout=1.):
                    raise RuntimeError("discovery frame not observed")
            idle()

        with mock.patch.object(self.bus, "_wait_for_bus_idle",
                               side_effect=enter_idle):
            result = client.discover(timeout=.02, attempts=2)
        self.assertEqual(result.uniid, uid)
        self.assertEqual(len(self.device.writes), 1)
        self.assertEqual(self.bus.get_status(0.)["timeouts"], 1)
        self.assertEqual(self.bus.get_status(0.)["stale_dropped"], 3)
        self.assertEqual(self.bus.get_status(0.)["crc_errors"], 1)

    def test_startup_a1_retry_does_not_accept_after_worker_stop(self):
        sys.path.insert(0, str(ROOT / "klippy"))
        try:
            from extras.box_protocol import AutoAddressClient
        finally:
            sys.path.remove(str(ROOT / "klippy"))

        client = AutoAddressClient(self.bus)
        late = transport.build_485_frame(
            0xfe, 0xa1, b"\x01\x00" + bytes(range(1, 13)))
        idle = self.bus._wait_for_bus_idle
        self.device.on_write = None

        def enter_idle():
            idle()
            if self.device.writes:
                with self.bus._rx_cond:
                    self.bus._rx_frames.append(late)
                    self.bus._stop_request_worker.set()

        with mock.patch.object(self.bus, "_wait_for_bus_idle",
                               side_effect=enter_idle):
            with self.assertRaisesRegex(RuntimeError, "worker stopped"):
                client.discover(timeout=.01, attempts=2)
        self.assertEqual(len(self.device.writes), 1)

    def test_startup_a1_absent_after_two_attempts(self):
        sys.path.insert(0, str(ROOT / "klippy"))
        try:
            from extras.box_protocol import AutoAddressClient
        finally:
            sys.path.remove(str(ROOT / "klippy"))
        self.device.on_write = None
        client = AutoAddressClient(self.bus)
        self.assertIsNone(client.discover(timeout=.01, attempts=2))
        self.assertEqual(len(self.device.writes), 2)
        self.assertEqual(self.bus.get_status(0.)["timeouts"], 2)

    def test_very_late_assignment_reply_cannot_verify_wrong_identity(self):
        sys.path.insert(0, str(ROOT / "klippy"))
        try:
            from extras.box_protocol import AutoAddressClient, ProtocolError
        finally:
            sys.path.remove(str(ROOT / "klippy"))

        # This reply arrives after the next request is already on the wire:
        # generic broadcast matching cannot distinguish it. The existing
        # CFS decoder must still reject both a wrong address and wrong ID.
        id1, id2 = bytes(range(1, 13)), bytes(range(2, 14))
        client = AutoAddressClient(self.bus)
        for stale, error in (
                (transport.build_485_frame(1, 0xa0, b"\x01\x00" + id1),
                 "unexpected address"),
                (transport.build_485_frame(2, 0xa0, b"\x01\x00" + id1),
                 "UniID does not match")):
            with self.subTest(error=error):
                self.device.on_write = lambda wire: self.device.rx.put(stale)
                with self.assertRaisesRegex(ProtocolError, error):
                    client.assign(id2, 2)

    def test_max_frame_short_timeout_respects_wire_time_before_retry(self):
        self.device.on_write = None
        payload = bytes(transport.PACK_LEN_MAX - transport.PACK_LEN_MIN)
        maximum = transport.build_485_body(1, 0x0a, payload)
        # SerialDevice.fileno raises ENOTTY: no hardware TEMT available.
        self.assertIsNone(self.bus.cmd_send_data_with_response(
            maximum, timeout=.002, attempts=2))
        self.assertEqual(len(self.device.writes), 2)
        wire_len = len(self.device.writes[0])
        self.assertEqual(wire_len, 258)
        gap = self.device.write_times[1] - self.device.write_times[0]
        self.assertGreaterEqual(gap, self.bus._wire_time(wire_len)
                                + transport.BUS_IDLE)
        self.assertTrue(self.bus.get_status(0.)["connected"])

    def test_late_reply_extends_idle_and_is_not_next_response(self):
        stale = transport.build_485_frame(1, 0x0a, b"\x07")
        fresh = transport.build_485_frame(1, 0x0a, b"\x08")
        self.device.on_write = None
        with mock.patch.object(self.device, "fileno", return_value=7):
            with mock.patch.object(transport.fcntl, "ioctl",
                                   return_value=struct.pack(
                                       "I", transport.TIOCSER_TEMT)):
                self.assertIsNone(self.bus.cmd_send_data_with_response(
                    self.body, timeout=.01))

        marked = threading.Event()
        late_at = []
        mark = self.bus._mark_bus_activity
        idle = self.bus._wait_for_bus_idle

        def record(when):
            mark(when)
            if not marked.is_set():
                late_at.append(when)
                marked.set()

        def enter_idle():
            # A delayed reply to the timed-out transaction arrives while
            # the next request has not yet been allowed to write.
            self.device.rx.put(stale)
            if not marked.wait(1.):
                raise RuntimeError("late reply not observed by reader")
            with self.bus._rx_cond:
                if not self.bus._rx_cond.wait_for(
                        lambda: stale in self.bus._rx_frames, timeout=1.):
                    raise RuntimeError("late reply was not queued")
            idle()

        self.device.on_write = lambda wire: self.device.rx.put(fresh)
        with mock.patch.object(self.bus, "_mark_bus_activity",
                               side_effect=record):
            with mock.patch.object(self.bus, "_wait_for_bus_idle",
                                   side_effect=enter_idle):
                self.assertEqual(self.bus.cmd_send_data_with_response(
                    self.body), fresh)
        self.assertEqual(len(self.device.writes), 2)
        self.assertGreaterEqual(self.device.write_times[-1] - late_at[0],
                                transport.BUS_IDLE)
        self.assertGreaterEqual(self.bus._stats["rx_stale_dropped"], 1)

    def test_busy_bus_worker_fails_without_sending(self):
        self.bus._mark_bus_activity(
            time.monotonic() + 2 * transport.BUS_IDLE_TIMEOUT)
        with self.assertRaisesRegex(RuntimeError, "bus stayed busy"):
            self.bus.cmd_send_data_with_response(self.body, attempts=2)
        self.assertEqual(self.device.writes, [])
        self.assertTrue(self.bus.get_status(0.)["connected"])

    def test_busy_transmitter_after_timeout_disconnects(self):
        self.device.on_write = None
        with mock.patch.object(self.device, "fileno", return_value=7):
            with mock.patch.object(transport.fcntl, "ioctl",
                                   return_value=struct.pack("I", 0)):
                with self.assertRaisesRegex(
                        RuntimeError, "transmitter stayed busy"):
                    self.bus.cmd_send_data_with_response(self.body, timeout=.01)
        self.assertFalse(self.bus.get_status(0.)["connected"])
        self.assertEqual(self.bus._stats["send_errors"], 1)
        self.assertEqual(len(self.device.writes), 1)

    def test_disconnection_during_idle_wait_does_not_send(self):
        self.bus._mark_bus_activity(time.monotonic() + .03)
        started = threading.Event()
        idle = self.bus._wait_for_bus_idle

        def entered():
            started.set()
            idle()

        with mock.patch.object(self.bus, "_wait_for_bus_idle",
                               side_effect=entered):
            pending = self.submit()
            self.assertTrue(started.wait(1.))
            self.bus._handle_disconnect()
            with self.assertRaisesRegex(RuntimeError, "disconnected"):
                self.result(pending)
        self.assertEqual(self.device.writes, [])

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

    def test_idle_background_request_never_queues_during_session(self):
        with self.bus.request_session() as session:
            self.assertEqual(
                self.bus.try_send_data_with_response(self.body, .5),
                (False, None))
            self.assertEqual(self.device.writes, [])
            self.assertIsNotNone(session.cmd_send_data_with_response(self.body))
        admitted, response = self.bus.try_send_data_with_response(self.body, .5)
        self.assertTrue(admitted)
        self.assertIsNotNone(response)
        self.assertEqual(len(self.device.writes), 2)

    def test_idle_background_request_does_not_disturb_foreign_queue(self):
        self.device.on_write = None
        active = self.submit()
        self.assertTrue(self.device.written.wait(1.))
        ordinary = self.submit()
        self.assertEqual(
            self.bus.try_send_data_with_response(self.body, .5),
            (False, None))
        with self.bus._request_cond:
            self.assertEqual(list(self.bus._request_queue), [ordinary])
        self.device.on_write = self.device.reply
        self.device.reply(self.device.writes[0])
        self.assertIsNotNone(self.result(active))
        self.assertIsNotNone(self.result(ordinary))
        self.assertEqual(len(self.device.writes), 2)

    def test_idle_background_timeout_is_distinct_from_busy(self):
        self.device.on_write = None
        self.assertEqual(self.bus.try_send_data_with_response(self.body, .02),
                         (True, None))
        self.assertEqual(len(self.device.writes), 1)
        self.assertEqual(self.bus.get_status(0.)['timeouts'], 1)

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

# SPDX-License-Identifier: GPL-3.0-or-later
"""Replacement shared-bus transport tests; actual C scheduler + real IPC.

The former Python worker tests remain on the old pinned baseline. Pure codec
assertions are retained here. Wire-parser/scheduler internals are covered in
the native project's C tests and PTY fault scenarios, not mocked old workers.
"""
import threading
import sys
from pathlib import Path
import time
import unittest
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "klippy"))
from extras import serial_485 as transport
from hardware_bus_native_fixture import Fixture, Printer
from extras.k2_hardware_bus_client import (
    SESSION, SESSION_BEGIN, SESSION_END, CONTROL_BUDGET, OK,
)
from gcode import GCodeDispatch, CommandError


class CodecTests(unittest.TestCase):
    def test_captured_motor_frames(self):
        for mode, captured in ((1, "f781040011011d"), (2, "f7810400110214")):
            wire = transport.build_485_frame(0x81, 0x11, bytes([mode]))
            self.assertEqual(wire.hex(), captured)
            self.assertTrue(transport.check_485_frame_crc(wire)[0])

    def test_reject_malformed_frames_and_requests(self):
        good = transport.build_485_frame(1, 0x0a)
        for bad in (b"", good[:3], good[:-1], good + b"x", b"\x00" + good[1:]):
            with self.subTest(frame=bad):
                self.assertFalse(transport.check_485_frame_crc(bad)[0])
        for bad in (b"", good, b"\x01\x09\x00\x0a"):
            with self.subTest(body=bad):
                with self.assertRaises(ValueError):
                    transport.K2HardwareBusClient._prepare_body(bad)

    def test_payload_and_address_bounds(self):
        wire = transport.build_485_frame(4, 0x0a, b"x" * 252)
        self.assertEqual(len(wire), 258)
        self.assertTrue(transport.check_485_frame_crc(wire)[0])
        with self.assertRaises(ValueError):
            transport.build_485_frame(1, 0x0a, b"x" * 253)
        for address in (-1, 256, True):
            with self.assertRaises(ValueError):
                transport.build_485_frame(address, 0x0a)


class NativeTransportTests(unittest.TestCase):
    def setUp(self):
        self.fixture = Fixture()
        self.addCleanup(self.fixture.close)
        self.fixture.start_background()
        self.bus = self.fixture.bus
        self.device = self.fixture.device
        self.query = transport.build_485_body(1, 0xa2)
        self.reply = transport.build_485_frame(1, 0xa2,
                                              bytes([1, 0, 1])+bytes(11))
        self.side = transport.build_485_body(0x11, 2, header_byte=0xff)
        self.side_reply = transport.build_485_frame(0x11, 2, b"unknown")

    def test_matching_ignores_wrong_address_function(self):
        wrong_addr = transport.build_485_frame(2, 0xa2, bytes([1, 0,
            2])+bytes(11))
        wrong_func = transport.build_485_frame(1, 0xa1, bytes([1, 0,
            1])+bytes(11))
        self.device.on_write = lambda wire: self.device.rx.put(
            wrong_addr+wrong_func+self.reply)
        self.assertEqual(self.bus.cmd_send_data_with_response(self.query, .5),
            self.reply)
        self.assertEqual(len(self.device.writes), 1)

    def test_fragmented_reply_matching(self):
        def fragmented(wire):
            self.device.rx.put(self.reply[:3])
            time.sleep(.01)
            self.device.rx.put(self.reply[3:])
        self.device.on_write = fragmented
        self.assertEqual(self.bus.cmd_send_data_with_response(self.query, .5),
            self.reply)

    def test_empty_discovery_round_is_one_broadcast(self):
        self.device.on_write = None
        self.assertEqual(self.bus.collect_cfs_discovery(), ())
        self.assertEqual(len(self.device.writes), 1)
        self.assertEqual(self.device.writes[0][1], 0xfe)
        self.assertEqual(self.device.writes[0][4], 0xa1)

    def test_belt_write_requires_model_address_and_idle_proof(self):
        move = b"\x00\x00\x00\x00\x01"
        def response(packet):
            data = bytes([1,2,3,4]) if packet[4] == 0 else packet[5:-1]
            self.device.rx.put(transport.build_485_frame(packet[1],packet[4],
                data))
        self.device.on_write = response
        def send_move(addr):
            return self.bus.cmd_send_data_with_response(
                transport.build_485_body(addr,8,move),1.)
        with self.assertRaisesRegex(RuntimeError,"invalid"):
            send_move(0x21)
        self.assertEqual(self.device.writes,[])
        reply=self.bus.cmd_send_data_with_response(
            transport.build_485_body(0x21,0),1.)
        self.assertEqual(reply[5:-1],bytes([1,2,3,4]))
        with self.assertRaisesRegex(RuntimeError,"invalid"):
            send_move(0x22)
        assert send_move(0x21)
        self.fixture.printer.objects["print_stats"].state="printing"
        with self.assertRaisesRegex(RuntimeError,"invalid"):
            send_move(0x21)
        self.assertEqual([(f[1],f[4]) for f in self.device.writes],
                         [(0x21,0),(0x21,8)])

    def test_undeclared_belt_capability_rejects_read_no_tx(self):
        for model in ("pro",None):
            with self.subTest(model=model):
                f=Fixture(model=model)
                try:
                    f.start_background()
                    with self.assertRaisesRegex(RuntimeError,"invalid"):
                        f.bus.cmd_send_data_with_response(
                            transport.build_485_body(0x21,0),1.)
                    self.assertEqual(f.device.writes,[])
                finally:
                    f.close()

    def test_generic_configured_capability_rebind_after_clean_quiesce(self):
        # No emulator board model: actual declared capability is authoritative
        # for the principal generation, without claiming physical Base support.
        f=Fixture(model=None)
        self.addCleanup(f.close)
        f.start_background()
        first=f.bus
        self.assertEqual((first._expected_motors,first._expected_belts),(3,0))
        generation=first._generation
        done=threading.Event()
        failures=[]

        def handoff(_now):
            try:
                self.assertTrue(first._quiesce_if_safe())
                f.printer.motor.axes.serial_target_addrs=lambda:[0x81,0x82,0x83]
                f.printer.objects["k2_belt_tension"]=type("Belt",(),{
                    "addresses":{"X":0x21}})()
                f.bus=None
                f.connect()
                self.assertNotEqual(f.bus._generation,generation)
                self.assertEqual((f.bus._expected_motors,f.bus._expected_belts),
                    (7,1))
            except BaseException as error:
                failures.append(error)
            finally:
                done.set()
        f.loop.register_async_callback(handoff)
        self.assertTrue(done.wait(5.))
        self.assertFalse(failures,failures)
        self.assertEqual(f.device.writes,[])

    def _restart_entrypoint(self):
        printer = self.fixture.printer
        printer.command_error = CommandError
        exits = []
        printer.request_exit = exits.append
        toolhead = printer.objects["toolhead"]
        toolhead.get_last_move_time = lambda: 0.
        toolhead.wait_moves = lambda: None
        toolhead.dwell = lambda _: None
        dispatch = SimpleNamespace(is_printer_ready=True, printer=printer)
        return dispatch, exits

    def _run_restart_on_reactor(self, action):
        done = threading.Event()
        failures = []

        def run(_now):
            try:
                action()
            except BaseException as exc:
                failures.append(exc)
            finally:
                done.set()

        self.fixture.loop.register_async_callback(run)
        self.assertTrue(done.wait(5.))
        self.assertFalse(failures, failures)

    def test_idle_firmware_restart_requires_native_quiesce_ack(self):
        f, first = self.fixture, self.bus
        dispatch, exits = self._restart_entrypoint()

        def action():
            instance, generation = first._instance, first._generation
            # Model a native session that has not been released: a local
            # idle snapshot does not authorize stealing it. Use real IPC
            # so QUIESCE receives the daemon's actual BUSY response.
            revision = first._ensure_context()
            session = SESSION.pack(17, revision, generation, 0)
            self.assertEqual(first._rpc(SESSION_BEGIN, session,
                CONTROL_BUDGET, control=True), (OK, b""))
            with self.assertRaisesRegex(CommandError, "Hardware Bus"):
                GCodeDispatch.request_restart(dispatch, "firmware_restart")
            self.assertEqual(exits, [])
            self.assertTrue(first._connected)
            self.assertEqual(first._rpc(SESSION_END, session,
                CONTROL_BUDGET, control=True), (OK, b""))

            GCodeDispatch.request_restart(dispatch, "firmware_restart")
            self.assertEqual(exits, ["firmware_restart"])
            self.assertFalse(first._connected)
            first._handle_firmware_restart()
            first._handle_disconnect()
            f.printer = Printer(f.loop, [0x81, 0x82, 0x83, 0x84],
                                {"X": 0x21, "Y": 0x22})
            f.bus = None
            f.connect()
            self.assertEqual(f.bus._instance, instance)
            self.assertNotEqual(f.bus._generation, generation)
            self.assertTrue(f.bus._connected)
            self.assertIsNone(f.proc.poll())

        self._run_restart_on_reactor(action)
        self.assertEqual(f.device.writes, [])

    def test_idle_restart_without_restored_strap_proof_stays_connected(self):
        dispatch, exits = self._restart_entrypoint()

        def action():
            self.bus._strap_proof = None
            with self.assertRaisesRegex(CommandError, "Hardware Bus"):
                GCodeDispatch.request_restart(dispatch, "firmware_restart")
            self.assertEqual(exits, [])
            self.assertTrue(self.bus._connected)

        self._run_restart_on_reactor(action)
        self.assertEqual(self.device.writes, [])

    def test_active_firmware_restart_retains_terminal_owner_loss(self):
        dispatch, exits = self._restart_entrypoint()

        def action():
            self.fixture.printer.objects["print_stats"].state = "printing"
            self.bus._ensure_context()
            GCodeDispatch.request_restart(dispatch, "firmware_restart")
            self.assertEqual(exits, ["firmware_restart"])
            self.bus._handle_firmware_restart()
            self.bus._handle_disconnect()

        self._run_restart_on_reactor(action)
        self.assertNotEqual(self.fixture.proc.wait(timeout=2), 0)
        self.assertEqual(self.device.writes, [])

    def test_invalid_wait_parameters_no_transmission(self):
        for timeout in (0., -1., float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                self.bus.cmd_send_data_with_response(self.query, timeout)
        for attempts in (0, 4, True):
            with self.assertRaises(ValueError):
                self.bus.cmd_send_data_with_response(self.query, .5, attempts)
        self.assertEqual(self.device.writes, [])

    def test_explicit_timeout_no_retry_and_key_quarantine(self):
        self.assertIsNone(self.bus.cmd_send_data_with_response(self.query, .05))
        self.assertEqual(len(self.device.writes), 1)
        # Identical remote late reply has no request ID. Host timeout cannot
        # authorize reusing its wire key. The daemon fails closed.
        with self.assertRaises(transport.BusReadFenced):
            self.bus.cmd_send_data_with_response(self.query, .05)
        self.assertEqual(len(self.device.writes), 1)

    def test_idle_background_request_does_not_enter_open_session(self):
        self.device.on_write = lambda wire: self.device.rx.put(self.side_reply)
        with self.bus.request_session():
            self.assertEqual(self.bus.try_send_data_with_response(self.side,
                .5),
                             (False, None))
            self.assertEqual(self.device.writes, [])
        # The next eligible observation may still see a physical quiet guard;
        # admission refusal remains no-TX. Bound the synthetic test wait.
        deadline = time.monotonic() + 1.
        while True:
            admitted, reply = self.bus.try_send_data_with_response(self.side,
                .5)
            if admitted:
                break
            self.assertEqual(self.device.writes, [])
            self.assertLess(time.monotonic(), deadline)
            time.sleep(.005)
        self.assertEqual(reply, self.side_reply)
        self.assertEqual(len(self.device.writes), 1)

    def test_idle_read_timeout_is_not_admission_busy(self):
        self.device.on_write = None
        deadline = time.monotonic() + 1.
        while True:
            try:
                admitted, _ = self.bus.try_send_data_with_response(self.side,
                    .05)
            except transport.BusReadTimeout:
                break
            self.assertFalse(admitted, "an admitted timeout must be typed")
            self.assertEqual(self.device.writes, [])
            self.assertLess(time.monotonic(), deadline)
            time.sleep(.005)
        self.assertEqual(len(self.device.writes), 1)
        with self.assertRaises(transport.BusReadFenced):
            self.bus.try_send_data_with_response(self.side, .05)
        self.assertEqual(len(self.device.writes), 1)

    def test_ready_event_and_native_status(self):
        status = self.bus.get_status(time.monotonic())
        self.assertTrue(status["connected"])
        self.assertGreater(status["instance"], 0)
        self.assertGreater(status["client_generation"], 0)
        self.device.on_write = lambda wire: self.device.rx.put(self.reply)
        self.assertEqual(self.bus.cmd_send_data_with_response(self.query, .5),
                         self.reply)
        status = self.bus.get_status(time.monotonic())
        self.assertEqual(status["queued_requests"], 0)
        self.assertGreater(status["completions"], 0)
        self.assertGreater(status["max_wire_pending_age_ms"], 0.)

    def test_session_excludes_foreign_critical_motor_request(self):
        self.fixture.verify_motor(0x81)
        def reply(wire):
            size = 8 if wire[4] == 0xc else 4
            self.device.rx.put(transport.build_485_frame(0x81,wire[4],
                bytes(size)))
        self.device.on_write = reply
        result = []
        def foreign():
            with self.bus.priority_requests():
                result.append(self.bus.cmd_send_data_with_response(
                    transport.build_485_body(0x81,0xc,b"\x0b"),.5))
        worker = threading.Thread(target=foreign)
        with self.bus.request_session() as session:
            worker.start()
            until=time.monotonic()+1.
            while self.bus.get_status(time.monotonic())["queued_requests"] < 1:
                self.assertLess(time.monotonic(),until)
                time.sleep(.001)
            self.assertFalse(result)
            self.assertEqual(self.device.writes,[])
            assert session.cmd_send_data_with_response(
                transport.build_485_body(0x81,8,b"\x11"),.5)
            self.assertFalse(result)
        worker.join(1.)
        self.assertFalse(worker.is_alive())
        self.assertEqual(len(result),1)
        self.assertEqual([wire[4] for wire in self.device.writes],[8,0xc])

    def test_session_releases_after_exception(self):
        self.device.on_write = lambda wire: self.device.rx.put(self.reply)
        with self.assertRaisesRegex(RuntimeError, "test body"):
            with self.bus.request_session():
                raise RuntimeError("test body")
        with self.bus.request_session() as session:
            self.assertEqual(session.cmd_send_data_with_response(self.query,
                .5),
                             self.reply)

    def test_loss_cancels_active_and_queued_requests(self):
        entered = threading.Event()
        self.device.on_write = lambda wire: entered.set()
        results = []
        def request(body):
            try:
                self.bus.cmd_send_data_with_response(body, .5)
            except RuntimeError as exc:
                results.append(str(exc))
        one = threading.Thread(target=request, args=(self.query,))
        two = threading.Thread(target=request, args=(transport.build_485_body(2,
            0xa2),))
        one.start()
        try:
            self.assertTrue(entered.wait(1.))
            two.start()
            until = time.monotonic() + .3
            while self.bus.get_status(time.monotonic())["queued_requests"] < 2:
                self.assertLess(time.monotonic(), until)
                time.sleep(.001)
            self.fixture.proc.terminate()
            one.join(1.)
            two.join(1.)
            self.assertFalse(one.is_alive())
            self.assertFalse(two.is_alive())
            self.assertEqual(len(results), 2)
            self.assertEqual(len(self.device.writes), 1)
        finally:
            one.join(1.)
            if two.ident is not None:
                two.join(1.)

    def test_unexpected_loss_unblocks_inflight_completion(self):
        entered = threading.Event()
        self.device.on_write = lambda wire: entered.set()
        result = []
        def request():
            try:
                self.bus.cmd_send_data_with_response(self.query, .5)
            except RuntimeError as exc:
                result.append(str(exc))
        waiter = threading.Thread(target=request)
        waiter.start()
        try:
            self.assertTrue(entered.wait(1.))
            self.fixture.proc.terminate()
            waiter.join(1.)
            self.assertFalse(waiter.is_alive())
            self.assertTrue(result and "disconnected" in result[0], result)
            self.assertFalse(self.bus.get_status(0.)["connected"])
        finally:
            waiter.join(1.)

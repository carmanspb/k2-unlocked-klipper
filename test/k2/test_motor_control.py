# K2 motor protocol and upstream host integration regression tests.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import configparser
from contextlib import contextmanager, nullcontext
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "klippy"))
from configfile import ConfigWrapper
from gcode import CommandError, GCodeDispatch
import mcu
from extras import motor_control as motor
from extras import serial_485
from extras.pause_resume import PauseResume


class Completion:
    def __init__(self, reactor):
        self.reactor = reactor
        self.result = None

    def complete(self, result):
        self.result = result

    def wait(self, deadline=None):
        if self.result is None and deadline is not None:
            self.reactor.pause(deadline)
        return self.result


class Reactor:
    NOW = 0.
    NEVER = 9999999999999999.

    def __init__(self):
        self.now = 100.
        self.callbacks = []
        self.timers = {}

    def monotonic(self):
        return self.now

    def pause(self, deadline):
        self.now = max(self.now, deadline)

    def register_timer(self, callback, deadline=NEVER):
        self.timers[callback] = deadline
        return callback

    def update_timer(self, callback, deadline):
        self.timers[callback] = deadline

    def completion(self):
        return Completion(self)

    def mutex(self):
        return nullcontext()

    def async_complete(self, completion, result):
        completion.result = result

    def register_async_callback(self, callback):
        self.callbacks.append(callback)


class Firmware:
    def __init__(self):
        self.registry = motor.MotorParamRegistry.from_file(
            motor.DEFAULT_REGISTRY_PATH)
        self.requests = []
        self.values = {}
        self.xy_enabled = False
        self.errors = {}
        self.missing = set()

    def reply(self, packet, framed=False, **kwargs):
        body = bytes(packet)[1:-1] if framed else bytes(packet)
        addr, length, header, func = body[:4]
        data = body[4:]
        self.requests.append((addr, func, data))
        if addr in self.missing:
            return None
        if func == motor.FUNC_READ_ADDR and data == b"\x01":
            return None
        response_addr = 0x85 if framed and addr == 0xff else addr
        if func == motor.FUNC_READ_ADDR:
            payload = bytes([response_addr])
        elif func == motor.FUNC_STALL_MODE:
            payload = data
        elif func == motor.FUNC_PROTECTION:
            if data == b"\x05":
                self.errors.pop(addr, None)
                return None
            payload = struct.pack("<II", self.errors.get(addr, 0), 0)
        elif func == motor.FUNC_SYS_PARAM:
            if data[0] == 3:
                payload = b"\x01"
            else:
                key = (response_addr, data[1])
                axis = next(a for a, v in self.registry.axis_addr.items()
                            if v == response_addr)
                param = self.registry.get_by_id(axis, data[1])
                if data[0] == 1:
                    self.values[key] = motor.deserialize_value(
                        data[2:], param.value_type)
                value = self.values.get(key, param.value)
                payload = motor.serialize_value(
                    .5 if value is None else value, param.value_type)
        elif func == motor.FUNC_GET:
            payload = struct.pack("<f", 45.)
        elif func == motor.FUNC_CONTROL:
            payload = (b"\x00\x01\x01" if self.xy_enabled
                       else b"\x01\x00\x00")
        else:
            raise AssertionError("Unexpected motor operation: %r" % func)
        return serial_485.build_485_frame(
            response_addr, func, payload,
            header_byte=2 if self.errors.get(response_addr) else 0)


class Nozzle:
    def __init__(self, printer, firmware):
        self.printer = printer
        self.firmware = firmware
        self.callbacks = []
        self.response = None
        self.config_commands = []
        self._serial = mock.Mock()
        self._serial.raw_send_wait_ack.side_effect = self.send

    def get_printer(self):
        return self.printer

    def create_oid(self):
        return 7

    def alloc_command_queue(self):
        return object()

    def register_config_callback(self, callback):
        self.callbacks.append(callback)

    def add_config_cmd(self, cmd):
        self.config_commands.append(cmd)

    def lookup_command(self, fmt, cq=None):
        cmd = mock.Mock()
        cmd._cmd.encode.side_effect = tuple
        return cmd

    def register_serial_response(self, callback, fmt, oid):
        if fmt != motor.NozzleTransparentTransportAdapter.RESPONSE_FORMAT:
            raise AssertionError("Expected the full upstream response format")
        self.response = callback
        subscription = mock.Mock()
        subscription.unregister.side_effect = self.unregister
        return subscription

    def unregister(self):
        self.response = None

    def send(self, encoded, minclock, reqclock, cq):
        oid, packet, timeout = encoded
        reply = self.firmware.reply(packet, framed=True)
        if reply is not None:
            self.response({"#sent_time": self.printer.reactor.monotonic(),
                           "read": reply})


class Printer:
    command_error = RuntimeError

    def __init__(self):
        self.reactor = Reactor()
        self.firmware = Firmware()
        self.events = {}
        self.objects = {}
        self.shutdown = None
        self.state = "ready"
        self.gcode = mock.Mock()
        self.objects["gcode"] = self.gcode
        self.objects["homing"] = object()
        self.objects["pause_resume"] = mock.Mock()
        self.objects["buttons"] = mock.Mock()
        self.objects["toolhead"] = mock.Mock()
        self.objects["toolhead"].check_busy.return_value = (0., 100., True)
        self.steppers = {}
        for axis in ("x", "y", "z", "z1"):
            stepper = mock.Mock()
            stepper.get_name.return_value = "stepper_" + axis
            stepper.get_last_dir_level.return_value = 0
            self.steppers[axis] = stepper
        self.objects["toolhead"].get_kinematics().get_steppers.return_value = (
            list(self.steppers.values()))
        self.xy_endstop = mock.Mock()
        self.xy_endstop.get_steppers.return_value = [
            self.steppers["x"], self.steppers["y"]]
        self.objects["toolhead"].get_kinematics().rails = [
            mock.Mock(), mock.Mock(), mock.Mock()]
        self.objects["toolhead"].get_kinematics().rails[
            1].get_endstops.return_value = [
                (self.xy_endstop, "stepper_y")]
        self.objects["stepper_enable"] = mock.Mock()
        self.objects["stepper_enable"].set_motors_enable.side_effect = (
            lambda names, enabled: setattr(
                self.firmware, "xy_enabled", enabled)
            if "stepper_x" in names or "stepper_y" in names else None)
        self.objects["stepper_enable"].get_status.return_value = {
            "steppers": {"stepper_x": False, "extruder": False}}
        self.objects["pins"] = mock.Mock()
        gpio_levels = {}
        def setup_pin(_kind, desc):
            oid = len(gpio_levels)
            gpio_levels[oid] = 0
            pin = mock.Mock(get_mcu=lambda: self.objects["mcu"], _oid=oid)
            invert = desc.startswith("!")
            pin.set_digital.side_effect = (
                lambda when, value: gpio_levels.__setitem__(
                    oid, value ^ invert))
            return pin
        self.objects["pins"].setup_pin.side_effect = setup_pin
        self.objects["pins"].parse_pin.side_effect = (
            lambda desc, **kw: {
                "invert": desc.startswith("!"),
                "chip_name": desc.lstrip("!").split(":")[0]
                if ":" in desc else "mcu",
                "pin": desc.lstrip("!").split(":")[-1]})
        self.objects["pins"].get_pin_resolver.return_value.aliases = {}
        self.objects["mcu"] = mock.Mock()
        self.objects["mcu"].estimated_print_time.side_effect = lambda t: t
        query = self.objects["mcu"].lookup_query_command.return_value
        query.send.side_effect = lambda args: {"status": gpio_levels[args[0]]}
        self.nozzle = self.objects["mcu nozzle_mcu"] = Nozzle(
            self, self.firmware)
        bus = self.objects["serial_485 serial485"] = mock.Mock()
        bus.cmd_send_data_with_response.side_effect = (
            lambda packet, timeout=1., attempts=1:
            self.firmware.reply(packet))
        bus.wait_motor_driver_ready.side_effect = (
            lambda packet, timeout: bus.cmd_send_data_with_response(
                packet, timeout, attempts=1))
        bus.send_periodic_protection.side_effect = (
            lambda packet, timeout: bus.cmd_send_data_with_response(
                packet, timeout, attempts=1))
        bus.send_event_protection.side_effect = (
            lambda packet, timeout: bus.cmd_send_data_with_response(
                packet, timeout, attempts=1))
        bus._status_fields.return_value = {"connected": True}
        bus.priority_requests.side_effect = nullcontext

    def get_reactor(self):
        return self.reactor

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)

    def load_object(self, config, name):
        return self.objects[name]

    def add_object(self, name, obj):
        self.objects[name] = obj

    def register_event_handler(self, name, callback):
        self.events.setdefault(name, []).append(callback)

    def send_event(self, name, *args):
        for callback in self.events.get(name, []):
            callback(*args)

    def get_state_message(self):
        return self.state, self.state

    def is_shutdown(self):
        return self.shutdown is not None

    def invoke_shutdown(self, message):
        self.shutdown = message
        for callback in self.events.get("klippy:shutdown", []):
            callback()


def make_config(printer, **options):
    parser = configparser.RawConfigParser()
    parser.add_section("motor_control")
    for key, value in options.items():
        parser.set("motor_control", key, str(value))
    for axis in ("x", "y", "z", "z1"):
        parser.add_section("stepper_" + axis)
        parser.set("stepper_" + axis, "step_pin", "P" + axis + "1")
        parser.set("stepper_" + axis, "dir_pin", "!P" + axis + "2")
    return ConfigWrapper(printer, parser, {}, "motor_control")


def prepare_fault_pause(printer):
    # Actual PauseResume with a simulated virtual SD and printer status.
    stats = printer.objects["print_stats"] = mock.Mock()
    stats.state = "printing"
    stats.print_start_time = 100.
    stats.filename = "job.gcode"
    stats.get_status.side_effect = lambda now: {"state": stats.state}
    printer.objects["webhooks"] = mock.Mock()
    printer.send_event = mock.Mock()
    pause = PauseResume(make_config(printer))
    printer.objects["pause_resume"] = pause
    pause.v_sd = mock.Mock()
    pause.v_sd.is_active.side_effect = lambda: stats.state == "printing"
    pause.v_sd.bed_inspection_retry_pending = False
    pause.v_sd.file_error_pending = False
    printer.gcode.get_mutex.return_value = nullcontext()

    def run_script(script):
        if script == "PAUSE":
            pause.cmd_PAUSE(mock.Mock())

    printer.gcode.run_script_from_command.side_effect = run_script
    printer.gcode.run_script.side_effect = run_script
    return pause, stats


class ProtocolTests(unittest.TestCase):
    def test_incomplete_protection_masks_are_rejected(self):
        for size in range(8):
            with self.subTest(size=size):
                with self.assertRaisesRegex(RuntimeError, "both 32-bit"):
                    motor.decode_protection_payload(b"\x00" * size)

    def test_error_status_with_zero_masks_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "does not match"):
            motor.decode_protection_payload(
                b"\x00" * 8, motor.FRAME_STATUS_ERROR)

    def test_unknown_protection_status_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "Unknown motor"):
            motor.decode_protection_payload(b"\x00" * 8, 0x80)
    def test_fault_codes_are_decoded_in_faulted_replies(self):
        firmware = Firmware()
        firmware.errors[0x82] = 1 << 8
        transport = mock.Mock()
        transport.send.side_effect = firmware.reply
        client = motor.MotorFirmwareClient(transport)
        result = client.protection(0x82)
        self.assertEqual(result["error_code"], 1 << 8)
        self.assertTrue(result["has_error"])

    def test_crc_address_and_function_must_match(self):
        reply = serial_485.build_485_frame(0x82, 0x0c, b"\x00" * 8)
        bad_crc = reply[:-1] + bytes([reply[-1] ^ 1])
        for response in (bad_crc,
                         serial_485.build_485_frame(0x81, 0x0c),
                         serial_485.build_485_frame(0x82, 0x0e)):
            with self.subTest(response=response):
                transport = mock.Mock()
                transport.send.return_value = response
                with self.assertRaises(RuntimeError):
                    motor.MotorFirmwareClient(transport).protection(0x82)

    def test_read_retries_are_owned_by_client(self):
        transport = mock.Mock()
        transport.send.side_effect = [None, serial_485.build_485_frame(
            0x82, 0x0e, b"\x82")]
        result = motor.MotorFirmwareClient(transport).read_addr(0x82)
        self.assertEqual(result["reported_addr"], 0x82)
        self.assertEqual(transport.send.call_count, 2)
        self.assertTrue(all(c.kwargs["attempts"] == 1
                            for c in transport.send.call_args_list))

    def test_driver_ready_requires_exact_service_result_no_raw_fallback(self):
        transport = mock.Mock()
        client = motor.MotorFirmwareClient(transport)
        transport.wait_motor_driver_ready.return_value = (
            serial_485.build_485_frame(0x82, motor.FUNC_CONTROL,
                                       b"\x00\x01\x01"))
        self.assertTrue(client.wait_driver_ready(0x82)["driver_enabled"])
        for response in (None, serial_485.build_485_frame(
                0x82, motor.FUNC_CONTROL, b"\x01\x00\x00"),
                serial_485.build_485_frame(0x81, motor.FUNC_CONTROL,
                                           b"\x00\x01\x01"),
                serial_485.build_485_frame(0x82, motor.FUNC_CONTROL,
                                           b"\x00\x01\x01", header_byte=2)):
            transport.wait_motor_driver_ready.return_value = response
            with self.assertRaises(RuntimeError):
                client.wait_driver_ready(0x82)
        self.assertEqual(transport.wait_motor_driver_ready.call_count, 5)
        transport.send.assert_not_called()
        with self.assertRaises(RuntimeError):
            client.wait_driver_ready(0x83)

    def test_stall_mode_acknowledgment_is_checked(self):
        transport = mock.Mock()
        transport.send.return_value = serial_485.build_485_frame(
            0x82, 0x11, b"\x02")
        with self.assertRaisesRegex(RuntimeError, "ack mismatch"):
            motor.MotorFirmwareClient(transport).set_stall_mode(0x82, 1)
        # Invalid semantic ACK is not safe proof that a write did not happen.
        self.assertEqual(transport.send.call_count, 1)


class HostTests(unittest.TestCase):
    def setUp(self):
        self.printer = Printer()
        self.control = motor.MotorControl(make_config(self.printer))
        for callback in self.printer.nozzle.callbacks:
            callback()

    def start(self):
        self.control._handle_serial485_ready()
        for _ in range(20):
            when = self.control._startup_handler(
                self.printer.reactor.monotonic())
            if when == self.printer.reactor.NEVER:
                break
        self.assertTrue(self.control.is_ready, self.control._startup_error)

    def test_startup_completion_token_and_event_follow_terminal_attempt(self):
        ctl = self.control
        self.printer.send_event = mock.Mock()
        self.assertIsNone(ctl.startup_completion_token())
        ctl._handle_serial485_ready()
        self.assertIsNone(ctl.startup_completion_token())
        generation = ctl._startup_generation
        fail = mock.Mock(side_effect=RuntimeError('failure'))
        with mock.patch.object(ctl, '_startup_steps', return_value=(
                ('test', fail),)):
            self.assertEqual(ctl._startup_handler(
                self.printer.reactor.monotonic()), self.printer.reactor.NEVER)
            self.assertEqual(ctl._startup_handler(
                self.printer.reactor.monotonic()), self.printer.reactor.NEVER)
        fail.assert_called_once()
        self.assertEqual(ctl._startup_generation, generation)
        self.assertEqual(self.printer.send_event.call_args_list, [
            mock.call("motor_control:bus_strap_state", "invalidated"),
            mock.call("motor_control:startup_settled")])
        self.printer.send_event.reset_mock()
        failed_epoch = ctl.startup_completion_token()
        self.assertIsNotNone(failed_epoch)
        self.assertFalse(ctl.is_ready)
        ctl._reset_startup_state()
        self.assertIsNone(ctl.startup_completion_token())
        self.printer.send_event.assert_called_once_with(
            "motor_control:bus_strap_state", "invalidated")
        self.printer.send_event.reset_mock()
        with mock.patch.object(ctl, '_startup_steps', return_value=()):
            ctl._startup_handler(self.printer.reactor.monotonic())
        self.assertTrue(ctl.is_ready)
        self.assertNotEqual(ctl.startup_completion_token(), failed_epoch)
        self.printer.send_event.assert_called_once_with(
            'motor_control:startup_settled')
        ctl._handle_shutdown()
        self.assertIsNone(ctl.startup_completion_token())

    def test_automatic_startup_waits_for_actual_mcu_motion_boundary(self):
        ctl = self.control
        reactor = self.printer.reactor
        toolhead = self.printer.objects["toolhead"]
        # The ready callback can precede a reserved print-time watermark.
        # It is not a serial motor failure and must not consume a retry.
        toolhead.check_busy.side_effect = lambda now: (100.25, now, True)
        ctl._handle_serial485_ready()
        generation = ctl._startup_generation
        before = list(self.printer.firmware.requests)
        self.assertAlmostEqual(ctl._startup_handler(100.), 100.25)
        self.assertEqual(ctl._startup_step_index, 0)
        self.assertEqual(ctl._startup_generation, generation)
        self.assertEqual(ctl._startup_error, "")
        self.assertEqual(self.printer.firmware.requests, before)
        self.assertFalse(ctl.pin_manager._strapped)
        toolhead.flush_step_generation.assert_not_called()
        self.printer.gcode.respond_info.assert_not_called()
        # A fresh watermark can move during the first wait. Recompute the
        # boundary from actual current facts, with no periodic fixed delay.
        reactor.now = 100.25
        toolhead.check_busy.side_effect = lambda now: (100.4, now, True)
        self.assertAlmostEqual(ctl._startup_handler(100.25), 100.4)
        self.assertEqual(self.printer.firmware.requests, before)
        reactor.now = 100.4
        for _ in range(20):
            if ctl._startup_handler(reactor.monotonic()) == reactor.NEVER:
                break
        self.assertTrue(ctl.is_ready, ctl._startup_error)
        self.assertIn("attempt 1",
                      self.printer.gcode.respond_info.call_args.args[0])
        self.assertIsNone(ctl._startup_motion_waiting)

    def test_automatic_startup_boundary_does_not_authorize_motion(self):
        # Each variant must retain the original failure semantics and
        # never transmit or manipulate motor discovery pins.
        for block in ("lookahead", "enabled", "printing", "paused",
                      "homing", "cleanup"):
            with self.subTest(block=block):
                printer = Printer()
                ctl = motor.MotorControl(make_config(printer))
                for callback in printer.nozzle.callbacks:
                    callback()
                printer.objects["toolhead"].check_busy.return_value = (
                    101., 100., block != "lookahead")
                if block == "enabled":
                    printer.objects[
                        "stepper_enable"].get_status.return_value = {
                        "steppers": {"stepper_x": True}}
                if block in ("printing", "paused"):
                    stats = printer.objects["print_stats"] = mock.Mock()
                    stats.get_status.return_value = {"state": block}
                if block == "homing":
                    ctl.is_homing = True
                ctl._handle_serial485_ready()
                if block == "cleanup":
                    ctl._fault_cleanup_pending = True
                before = list(printer.firmware.requests)
                self.assertEqual(ctl._startup_handler(100.),
                                 printer.reactor.NEVER)
                self.assertFalse(ctl.is_ready)
                self.assertTrue(ctl._startup_complete)
                self.assertEqual(printer.firmware.requests, before)
                self.assertFalse(ctl.pin_manager._strapped)
                self.assertIsNone(ctl._startup_motion_waiting)

    def test_startup_boundary_rechecks_authority_before_first_motor_io(self):
        ctl = self.control
        toolhead = self.printer.objects["toolhead"]
        toolhead.check_busy.side_effect = lambda now: (100.25, now, True)
        ctl._handle_serial485_ready()
        self.assertAlmostEqual(ctl._startup_handler(100.), 100.25)
        self.printer.reactor.now = 100.25
        stats = self.printer.objects["print_stats"] = mock.Mock()
        stats.get_status.return_value = {"state": "printing"}
        before = list(self.printer.firmware.requests)
        self.assertEqual(ctl._startup_handler(100.25),
                         self.printer.reactor.NEVER)
        self.assertFalse(ctl.is_ready)
        self.assertIn("during a print", ctl._startup_error)
        self.assertEqual(self.printer.firmware.requests, before)
        self.assertFalse(ctl.pin_manager._strapped)

    def test_startup_boundary_restart_cancels_before_pin_ownership(self):
        ctl = self.control
        toolhead = self.printer.objects["toolhead"]
        toolhead.check_busy.return_value = (101., 100., True)
        ctl._handle_serial485_ready()
        before = list(self.printer.firmware.requests)
        self.assertAlmostEqual(ctl._startup_handler(100.), 101.)
        self.assertIsNone(ctl._startup_step_completion)
        ctl._handle_request_restart(100.)
        self.assertEqual(self.printer.reactor.timers[ctl._startup_timer],
                         self.printer.reactor.NEVER)
        self.assertEqual(ctl._startup_handler(101.), self.printer.reactor.NEVER)
        self.assertFalse(ctl.pin_manager._strapped)
        self.assertEqual(self.printer.firmware.requests, before)

    def test_startup_boundary_shutdown_cancels_before_pin_ownership(self):
        ctl = self.control
        toolhead = self.printer.objects["toolhead"]
        toolhead.check_busy.return_value = (101., 100., True)
        ctl._handle_serial485_ready()
        before = list(self.printer.firmware.requests)
        self.assertAlmostEqual(ctl._startup_handler(100.), 101.)
        ctl._handle_shutdown()
        self.assertIsNone(ctl._startup_motion_waiting)
        self.assertEqual(ctl._startup_handler(101.), self.printer.reactor.NEVER)
        self.assertFalse(ctl.pin_manager._strapped)
        self.assertEqual(self.printer.firmware.requests, before)

    def test_cold_start_initializes_all_axes_without_flash_writes(self):
        self.start()
        operations = self.printer.firmware.requests
        addresses = {addr for addr, _, _ in operations}
        self.assertTrue({0x81, 0x82, 0x83, 0x84, 0x85} <= addresses)
        self.assertFalse(any(func == motor.FUNC_FLASH_PARAM
                             for _, func, _ in operations))
        self.assertFalse(any(func in (motor.FUNC_ENCODER_CALIBRATE,
                                      motor.FUNC_ELEC_OFFSET_CALIBRATE)
                             for _, func, _ in operations))
        self.assertTrue(self.control.motor_params_init)
        self.assertIsNone(self.control.get_homing_fault_blocker())
        self.assertIsNone(self.printer.nozzle.response)
        self.assertEqual(self.printer.nozzle.config_commands,
                         ["config_transparent oid=7"])

    def test_startup_enables_and_settles_xy_before_reporting_ready(self):
        self.start()
        enable = self.printer.objects["stepper_enable"]
        toolhead = self.printer.objects["toolhead"]
        enable.set_motors_enable.assert_called_once_with(
            ["stepper_x", "stepper_y"], True)
        toolhead.dwell.assert_not_called()
        self.assertEqual(toolhead.wait_moves.call_count, 2)
        self.printer.xy_endstop.reset_steppers.assert_called_once_with(
            toolhead.get_last_move_time.return_value)
        self.assertTrue(self.control.is_ready)
        self.assertIn("startup succeeded",
                      self.printer.gcode.respond_info.call_args.args[0])

    def test_startup_does_not_request_readiness_before_actual_mcu_boundary(
        self
    ):
        toolhead = self.printer.objects["toolhead"]
        toolhead.check_busy.side_effect = lambda now: (now + .01, now, True)
        bus = self.printer.objects["serial_485 serial485"]
        with self.assertRaisesRegex(RuntimeError, "motion boundary"):
            self.control._startup_prepare_xy_drivers()
        bus.wait_motor_driver_ready.assert_not_called()
        self.assertFalse(self.printer.firmware.xy_enabled)
        self.assertFalse(self.control.is_ready)

    def test_startup_rejects_endstop_without_both_corexy_motors(self):
        self.printer.xy_endstop.get_steppers.return_value = [
            self.printer.steppers["y"]]
        self.control._handle_serial485_ready()
        for _ in range(20):
            if (self.control._startup_handler(
                    self.printer.reactor.monotonic())
                    == self.printer.reactor.NEVER):
                break
        self.assertFalse(self.control.is_ready)
        self.printer.xy_endstop.reset_steppers.assert_not_called()

    def test_startup_rejects_direction_pin_mismatch_after_reset(self):
        self.control._xy_pin_snapshot = mock.Mock(return_value={
            "mcu_pins": {"motor_x_dir": 1, "motor_y_dir": 0},
            "cached_dir_levels": {"stepper_x": 0, "stepper_y": 0}})
        self.control._handle_serial485_ready()
        for _ in range(20):
            if (self.control._startup_handler(
                    self.printer.reactor.monotonic())
                    == self.printer.reactor.NEVER):
                break
        self.assertFalse(self.control.is_ready)
        self.assertIn("direction pins did not reset",
                      self.control._startup_error)

    def test_homing_waits_for_asynchronous_startup(self):
        self.control._handle_serial485_ready()
        original_pause = self.printer.reactor.pause
        running_step = False

        def advance(deadline):
            nonlocal running_step
            original_pause(deadline)
            if not running_step and not self.control._startup_complete:
                running_step = True
                try:
                    # The real reactor completion wakes on terminal startup,
                    # rather than requiring multiple polling pauses. The
                    # host test double advances actual pending startup stages.
                    for _ in range(20):
                        if (self.control._startup_handler(deadline)
                                == self.printer.reactor.NEVER):
                            break
                finally:
                    running_step = False

        self.printer.reactor.pause = advance
        self.control.wait_for_homing_ready()
        self.assertTrue(self.control.is_ready)
        self.assertEqual(self.control._startup_step_index,
                         len(self.control._startup_steps()))
        enable = self.printer.objects['stepper_enable']
        enable.set_motors_enable.assert_called_with(
            ['stepper_x', 'stepper_y'], True)

    def test_homing_startup_wait_times_out_without_motion(self):
        self.control._handle_serial485_ready()
        with self.assertRaisesRegex(RuntimeError, 'timed out'):
            self.control.wait_for_homing_ready(timeout=.1)
        self.assertFalse(self.control.is_ready)
        enable = self.printer.objects['stepper_enable']
        enable.set_motors_enable.assert_not_called()

    def test_startup_rejects_a_driver_that_did_not_enable(self):
        original = self.printer.firmware.reply

        def driver_off(packet, **kwargs):
            if bytes(packet)[3] == motor.FUNC_CONTROL:
                return serial_485.build_485_frame(
                    bytes(packet)[0], motor.FUNC_CONTROL, b"\x01\x00\x00")
            return original(packet, **kwargs)

        bus = self.printer.objects["serial_485 serial485"]
        bus.cmd_send_data_with_response.side_effect = (
            lambda packet, *args, **kwargs: driver_off(packet))
        self.control._handle_serial485_ready()
        for _ in range(20):
            result = self.control._startup_handler(100.)
            if result == self.printer.reactor.NEVER:
                break
        self.assertFalse(self.control.is_ready)
        self.assertIn("driver did not enable", self.control._startup_error)
        self.assertFalse(self.printer.firmware.xy_enabled)
        enable = self.printer.objects["stepper_enable"]
        enable.set_motors_enable.assert_called_with(
            ["stepper_x", "stepper_y"], False)

    def test_transient_xy_readiness_failure_leaves_motors_disabled(self):
        self.start()
        enable = self.printer.objects["stepper_enable"]
        enable.set_motors_enable.reset_mock()
        ready = {"enable_pin": 0, "controller_enabled": True,
                 "driver_enabled": True}
        with mock.patch.object(
            motor.MotorAxisTarget, "wait_driver_ready",
            side_effect=[RuntimeError("query timeout"), ready, ready],
        ):
            with self.assertRaisesRegex(RuntimeError, "query timeout"):
                self.control._startup_prepare_xy_drivers()
            self.assertFalse(self.printer.firmware.xy_enabled)
            self.control._startup_prepare_xy_drivers()
        self.assertTrue(self.printer.firmware.xy_enabled)
        self.assertEqual(
            enable.set_motors_enable.call_args_list,
            [mock.call(["stepper_x", "stepper_y"], True),
             mock.call(["stepper_x", "stepper_y"], False),
             mock.call(["stepper_x", "stepper_y"], True)])

    def test_controller_disable_synchronizes_host_and_unhomes(self):
        self.start()
        for axis, cleared in (("x", "xy"), ("z1", "z"), ("e", None)):
            with self.subTest(axis=axis):
                kin = self.printer.objects["toolhead"].get_kinematics()
                kin.clear_homing_state.reset_mock()
                gcmd = mock.Mock()
                gcmd.get.side_effect = lambda key, *args: {
                    "AXIS": axis, "OP": "disable"}[key]
                self.control.cmd_MOTOR_CONTROL(gcmd)
                name = "extruder" if axis == "e" else "stepper_" + axis
                enable = self.printer.objects["stepper_enable"]
                enable.set_motors_enable.assert_called_with([name], False)
                if cleared is not None:
                    kin.clear_homing_state.assert_called_once_with(cleared)
                else:
                    kin.clear_homing_state.assert_not_called()

    def test_discovery_restores_measured_mcu_levels_not_cached_direction(self):
        for levels in ((0, 1, 0, 1), (1, 0, 1, 0)):
            for axis, level in zip(("x", "y", "z", "z1"), levels):
                self.printer.steppers[axis].get_last_dir_level.return_value = (
                    1 - level)
            manager = self.control.pin_manager
            measured = tuple(
                (option, levels[("x", "y", "z", "z1").index(
                    option.split("_")[1])] if option.endswith("_dir") else 0)
                for option, _level in manager.dir_sequence)
            with mock.patch.object(manager, "_read_pin_levels",
                                   side_effect=[measured, manager.dir_sequence,
                                                measured]):
                manager.set_motor_pin_dir()
                self.assertEqual(manager.normal_sequence, measured)
                manager.set_motor_pin_normal()
            for axis, level in zip(("x", "y", "z", "z1"), levels):
                option = "motor_%s_dir" % axis
                written = manager.outputs[option].set_digital.call_args.args[1]
                self.assertEqual(written, level ^ manager._inverted[option])

    def test_discovery_outputs_start_at_physical_zero(self):
        manager = self.control.pin_manager
        for option, _level in manager.dir_sequence:
            pin = manager.outputs[option]
            pin.setup_start_value.assert_called_once_with(
                manager._inverted[option], manager._inverted[option])

    def test_startup_logs_xy_mcu_and_cached_pin_state(self):
        self.start()
        with self.assertLogs(level="INFO") as captured:
            self.control._startup_prepare_xy_drivers()
        self.assertTrue(any("startup XY pin snapshot:" in line and
                            "'mcu_pins':" in line and
                            "'cached_dir_levels':" in line
                            for line in captured.output))

    def test_discovery_queries_mcu_pin_levels_before_writing(self):
        manager = self.control.pin_manager
        query = self.printer.objects["mcu"].lookup_query_command.return_value
        query.send.side_effect = [
            {"status": i % 2} for i in range(len(manager.dir_sequence))]
        levels = manager._read_pin_levels()
        self.assertEqual([level for _option, level in levels],
                         [i % 2 for i in range(len(manager.dir_sequence))])
        self.assertEqual(query.send.call_count, len(manager.dir_sequence))

    def test_discovery_queries_resolved_alias_without_chip_prefix(self):
        manager = self.control.pin_manager
        manager._pin_names["motor_x_dir"] = ("mcu", "X_DIR_ALIAS")
        self.printer.objects["pins"].get_pin_resolver.return_value.aliases = {
            "X_DIR_ALIAS": "PB7"}
        manager._read_pin_levels(("motor_x_dir",))
        query = self.printer.objects["mcu"].lookup_query_command.return_value
        query.send.assert_called_once_with(
            [manager.outputs["motor_x_dir"]._oid, "PB7"])

    def test_discovery_queries_explicit_main_mcu_pin(self):
        self.control.config_model.pins["motor_x_dir"] = motor.MotorPinConfig(
            raw="!mcu:PB7", pin_desc="!mcu:PB7")
        manager = motor.MotorPinManager(
            self.printer, self.control.config_model)
        self.assertEqual(manager._pin_names["motor_x_dir"], ("mcu", "PB7"))
        manager._read_pin_levels(("motor_x_dir",))
        query = self.printer.objects["mcu"].lookup_query_command.return_value
        query.send.assert_called_once_with(
            [manager.outputs["motor_x_dir"]._oid, "PB7"])

    def test_discovery_readback_failure_does_not_write_default_levels(self):
        manager = self.control.pin_manager
        query = self.printer.objects["mcu"].lookup_query_command.return_value
        query.send.side_effect = RuntimeError("GPIO read failed")
        with self.assertRaisesRegex(RuntimeError, "GPIO read failed"):
            manager.set_motor_pin_dir()
        manager.set_motor_pin_normal()
        for pin in manager.outputs.values():
            pin.set_digital.assert_not_called()

    def test_discovery_strap_events_follow_verified_readback(self):
        manager = self.control.pin_manager
        events = mock.Mock()
        self.printer.send_event = events
        manager.set_motor_pin_dir()
        manager.set_motor_pin_normal()
        self.assertEqual(events.call_args_list, [
            mock.call("motor_control:bus_strap_state", "unknown"),
            mock.call("motor_control:bus_strap_state", "held"),
            mock.call("motor_control:bus_strap_state", "restored")])

    def test_discovery_failed_strap_never_signals_held(self):
        manager = self.control.pin_manager
        self.printer.send_event = mock.Mock()
        before = tuple((option, 0) for option, _ in manager.dir_sequence)
        with mock.patch.object(manager, "_read_pin_levels",
                               side_effect=[before, before, before]):
            with self.assertRaisesRegex(RuntimeError, "strap did not match"):
                manager.set_motor_pin_dir()
            manager.set_motor_pin_normal()
        self.assertEqual(self.printer.send_event.call_args_list, [
            mock.call("motor_control:bus_strap_state", "unknown"),
            mock.call("motor_control:bus_strap_state", "restored")])

    def test_discovery_rejects_restore_level_mismatch(self):
        manager = self.control.pin_manager
        before = tuple((option, 0) for option, _level in manager.dir_sequence)
        after = tuple((option, 1) for option, _level in manager.dir_sequence)
        with mock.patch.object(manager, "_read_pin_levels",
                               side_effect=[before, manager.dir_sequence,
                                            after]):
            manager.set_motor_pin_dir()
            with self.assertRaisesRegex(RuntimeError, "restore did not match"):
                manager.set_motor_pin_normal()

    def test_discovery_unverified_read_does_not_repeat_arm_or_probe(self):
        original = self.control.axes.poll_serial_addr
        attempts = []

        def poll(addr, timeout):
            attempts.append(addr)
            if addr == 0x83:
                raise RuntimeError("motor still booting; response unverified")
            return original(addr, timeout)

        prepare = self.control.axes.prepare_serial_bus
        with mock.patch.object(self.control.axes, "prepare_serial_bus",
                               wraps=prepare) as arm:
            with mock.patch.object(self.control.axes, "poll_serial_addr",
                                   side_effect=poll):
                with self.assertRaisesRegex(RuntimeError,
                                            "response unverified"):
                    self.control._startup_discover_serial_targets()
        arm.assert_called_once()
        self.assertEqual(attempts, self.control.axes.serial_target_addrs())
        self.assertFalse(self.control.pin_manager._strapped)
        self.assertFalse(self.control.is_ready)

    def test_missing_motor_never_reaches_ready(self):
        self.printer.firmware.missing.add(0x83)
        self.control._handle_serial485_ready()
        with mock.patch.object(motor, "STARTUP_DISCOVERY_WINDOW", .01):
            self.control._startup_handler(self.printer.reactor.monotonic())
        self.assertFalse(self.control.is_ready)
        self.assertIn("startup failed", self.control.get_homing_fault_blocker())

    def test_homing_is_rejected_before_ready(self):
        with self.assertRaisesRegex(RuntimeError, "not ready"):
            self.control._handle_homing_move_begin(None)
        self.assertEqual(self.control._homing_move_depth, 0)

    def test_plain_upstream_homing_uses_event_state(self):
        self.start()
        self.control._handle_homing_move_begin(None)
        self.assertTrue(self.control._is_homing_context_active())
        self.control._handle_gcode_command_error()
        self.assertFalse(self.control._is_homing_context_active())

    def test_xy_homing_logs_driver_and_direction_state_after_move(self):
        self.start()
        hmove = SimpleNamespace(
            endstops=[(None, "stepper_y")],
            stepper_positions=[SimpleNamespace(
                stepper_name="stepper_x", start_pos=0, halt_pos=100,
                trig_pos=98)],
            triggered_endstops=("stepper_y",))
        self.printer.objects["stepper_enable"].get_status.return_value = {
            "steppers": {"stepper_x": True, "stepper_y": True}}
        state = {"enable_pin": 1, "controller_enabled": True,
                 "driver_enabled": True}
        self.printer.objects["mcu"]._serial.dump_debug.return_value = (
            "Sent 01: set_next_step_dir oid=2 dir=1\n"
            "Sent 02: queue_step oid=2 count=100")
        with mock.patch.object(motor.MotorAxisTarget, "control_query",
                               return_value=state):
            with self.assertLogs(level="INFO") as captured:
                self.control._handle_homing_move_begin(hmove)
                self.control._handle_homing_move_end(hmove)
        self.assertEqual(self.control._homing_move_depth, 0)
        self.assertTrue(any("xy homing pin snapshot axis=y pass=1" in line
                            and "'mcu_pins':" in line
                            for line in captured.output))
        self.assertIn("steps(start,halt,trigger)={'stepper_x': (0, 100, 98)}",
                      captured.output[-1])
        self.assertIn("'driver_enabled': True", captured.output[-1])
        self.assertIn("sent_directions=[(2, 1)]", captured.output[-1])
        self.assertNotIn("queue_step", captured.output[-1])

    def test_xy_homing_live_pin_samples_are_bounded_and_cancelled(self):
        self.start()
        hmove = SimpleNamespace(
            endstops=[(None, "stepper_y")], stepper_positions=[],
            triggered_endstops=())
        with self.assertLogs(level="INFO") as captured:
            self.control._handle_homing_move_begin(hmove)
            sample = self.control._xy_direction_sample
            self.assertIsNotNone(sample)
            started = sample[2]
            for offset in (0.12, 0.35, 0.75):
                self.control._sample_xy_homing_direction(started + offset)
            self.assertIsNone(self.control._xy_direction_sample)
            self.control._handle_homing_move_end(hmove)
            self.assertIsNone(self.control._xy_direction_sample)
        self.assertEqual(sum("xy homing live pins" in line
                             for line in captured.output), 3)

    def test_xy_homing_driver_query_failure_blocks_move(self):
        self.start()
        hmove = SimpleNamespace(
            endstops=[(None, "stepper_y")], stepper_positions=[],
            triggered_endstops=())
        self.printer.objects["stepper_enable"].get_status.return_value = {
            "steppers": {"stepper_x": True, "stepper_y": True}}
        with mock.patch.object(motor.MotorAxisTarget, "control_query",
                               side_effect=RuntimeError("driver offline")):
            with self.assertRaisesRegex(RuntimeError, "driver offline"):
                self.control._handle_homing_move_begin(hmove)
        self.assertEqual(self.control._homing_move_depth, 0)

    def test_cutter_service_rejects_busy_without_shutdown(self):
        for reason in ("printing", "paused", "homing", "cleanup",
                       "queued", "executing"):
            with self.subTest(reason=reason):
                self.setUp()
                self.start()
                printer = self.printer
                printer.get_start_args = lambda: {}
                printer.send_event = mock.Mock()
                stats = printer.objects["print_stats"] = mock.Mock()
                stats.get_status.return_value = {
                    "state": reason if reason in (
                        "printing", "paused") else "standby"}
                toolhead = printer.objects["toolhead"]
                toolhead.reset_mock()
                if reason == "homing":
                    self.control.is_homing = True
                elif reason == "cleanup":
                    self.control._fault_cleanup_pending = True
                elif reason == "queued":
                    toolhead.check_busy.return_value = (0., 100., False)
                elif reason == "executing":
                    toolhead.check_busy.return_value = (101., 100., True)
                self.control.cut_calibration = mock.Mock()
                gcode = GCodeDispatch(printer)
                gcode.register_command(
                    "CALIBRATE_CUT_POS", self.control.cmd_CALIBRATE_CUT_POS)
                gcode._handle_ready()
                with self.assertRaisesRegex(CommandError, "did not start"):
                    gcode.run_script("CALIBRATE_CUT_POS")
                self.assertIsNone(printer.shutdown)
                self.control.cut_calibration.run_gcode.assert_not_called()
                toolhead.flush_step_generation.assert_not_called()

    def test_cutter_service_unexpected_failure_still_shuts_down(self):
        self.start()
        printer = self.printer
        printer.get_start_args = lambda: {}
        printer.send_event = mock.Mock()
        self.control.cut_calibration = mock.Mock()
        toolhead = printer.objects["toolhead"]
        toolhead.flush_step_generation.side_effect = ValueError("flush failed")
        gcode = GCodeDispatch(printer)
        gcode.register_command(
            "CALIBRATE_CUT_POS", self.control.cmd_CALIBRATE_CUT_POS)
        gcode._handle_ready()
        with self.assertRaisesRegex(ValueError, "flush failed"):
            gcode.run_script("CALIBRATE_CUT_POS")
        self.assertIn("Internal error", printer.shutdown)
        self.control.cut_calibration.run_gcode.assert_not_called()

    def test_cutter_service_idle_still_calibrates(self):
        self.start()
        self.control.cut_calibration = mock.Mock()
        command = mock.Mock(error=CommandError)
        self.control.cmd_CALIBRATE_CUT_POS(command)
        self.control.cut_calibration.run_gcode.assert_called_once_with(command)

    def test_fault_cleanup_drains_requests_arriving_during_clear(self):
        self.start()
        control = self.control
        reactor = self.printer.reactor
        control._fault_cleanup_ready = mock.Mock(return_value=True)
        control._invalidate_axes_homing = mock.Mock()
        control.query_protection_status = mock.Mock(return_value={})
        cleared = []

        def clear(axes, data=5):
            cleared.append(axes)
            if len(cleared) == 1:
                control._schedule_fault_cleanup(
                    reactor.monotonic(), ("x", "y"), during_homing=True)
            return {}

        control.clear_fault_latches = clear
        control._schedule_fault_cleanup(reactor.monotonic(), ("x",))
        deadline = control._fault_cleanup_handler(reactor.monotonic())
        self.assertNotEqual(deadline, reactor.NEVER)
        self.assertTrue(control._fault_cleanup_pending)
        self.assertEqual(control._fault_cleanup_axes, {"x", "y"})
        self.assertTrue(control._fault_cleanup_homing_fault)
        self.assertEqual(control._fault_cleanup_handler(deadline),
                         reactor.NEVER)
        self.assertEqual(cleared, [("x",), ("x", "y")])
        self.assertFalse(control._fault_cleanup_pending)

    def test_unmanaged_homing_fault_stops_instead_of_waiting(self):
        self.start()
        self.assertTrue(self.control._request_homing_fault_abort({"axis": "x"}))
        self.assertIn("Motor protection fault", self.printer.shutdown)
        self.assertFalse(self.control.is_ready)

    def test_disconnect_clears_readiness_and_stops_timers(self):
        self.start()
        for callback in self.printer.events["klippy:disconnect"]:
            callback()
        self.assertFalse(self.control.is_ready)
        self.assertFalse(self.control.motor_params_init)
        self.assertFalse(self.control.temp_sensors._started)
        for timer in (self.control._startup_timer,
                      self.control._protection_poll_timer):
            self.assertEqual(self.printer.reactor.timers[timer],
                             self.printer.reactor.NEVER)

    def test_handshake_capabilities_follow_constructed_motor_config(self):
        from extras.k2_hardware_bus_client import K2HardwareBusClient
        for axes, expected in (("x,y,z,z1",15),("x,y",3),("x,y,z",7)):
            with self.subTest(axes=axes):
                printer = Printer()
                owner = SimpleNamespace(printer=printer,
                    _capability_mask=K2HardwareBusClient._capability_mask)
                with self.assertRaisesRegex(RuntimeError,
                                            "configured motor_control"):
                    K2HardwareBusClient._configured_capabilities(owner)
                printer.add_object("motor_control", motor.MotorControl(
                    make_config(printer,motor_axes=axes)))
                self.assertEqual(
                    K2HardwareBusClient._configured_capabilities(owner),
                                 (expected,0))

    def test_xy_only_profile_does_not_initialize_z_motors(self):
        printer = Printer()
        control = motor.MotorControl(make_config(printer, motor_axes="x,y"))
        self.assertEqual(control.managed_axes, ("x", "y", "e"))
        self.assertNotIn("motor_z_dir", control.pin_manager.outputs)

    def test_transport_failure_shuts_down_and_clears_readiness(self):
        self.start()
        self.control._handle_transport_disconnect("reader_error")
        self.assertEqual(self.printer.shutdown,
                         "Motor bus disconnected: reader_error")
        self.assertFalse(self.control.is_ready)

    def test_small_offset_errors_allow_startup_and_status_on_all_axes(self):
        firmware = self.printer.firmware
        for addr in (0x81, 0x82, 0x83, 0x84, 0x85):
            firmware.values[(addr, 9)] = 12.
            firmware.values[(addr, 25)] = .06 if addr == 0x85 else .15
        self.start()
        self.assertTrue(self.control.motor_params_init)
        gcmd = mock.Mock()
        gcmd.get.side_effect = {}.get
        status = self.control.cmd_MOTOR_STATUS(gcmd)
        self.assertTrue(status["motor_ready"])
        self.assertEqual(len(status["calibration"]), 5)
        for entry in status["calibration"]:
            error = entry["values"]["param_elec_offset_err_deg"]
            self.assertAlmostEqual(error["value"],
                                   .06 if entry["axis"] == "e" else .15)
            self.assertEqual(error["near_zero_threshold"], 1e-6)
            self.assertFalse(entry["near_zero"])
        for call in gcmd.respond_info.call_args_list:
            self.assertNotIn("UNSAFE", call.args[0])
        forbidden = (motor.FUNC_FLASH_PARAM, motor.FUNC_ENCODER_CALIBRATE,
                     motor.FUNC_ELEC_OFFSET_CALIBRATE)
        self.assertFalse(any(func in forbidden
                             for _, func, _ in firmware.requests))

    def test_invalid_calibration_still_blocks_startup(self):
        for param_id, value in ((9, .15), (9, -.06), (25, 0.), (25, 1e-7),
                                (25, 1e-6), (25, -1e-6),
                                (25, float("nan")), (25, float("inf"))):
            with self.subTest(param_id=param_id, value=value):
                printer = Printer()
                control = motor.MotorControl(make_config(printer))
                for callback in printer.nozzle.callbacks:
                    callback()
                printer.firmware.values[(0x82, param_id)] = value
                control._handle_serial485_ready()
                for _ in range(20):
                    if control._startup_handler(100.) == printer.reactor.NEVER:
                        break
                self.assertFalse(control.is_ready)
                self.assertIn("calibration", control._startup_error)

    def test_offset_error_keeps_sign_and_precision_in_status(self):
        self.printer.firmware.values[(0x85, 25)] = -2e-6
        self.start()
        entry = self.control._read_axis_calibration_status("e")
        line = self.control._format_calibration_status_line(entry)
        self.assertIn("offset_err=-0.000002 deg", line)
        self.assertNotIn("UNSAFE", line)

    def test_unknown_or_near_zero_calibration_blocks_startup(self):
        self.printer.firmware.values[(0x82, 9)] = 0.
        self.control._handle_serial485_ready()
        for _ in range(15):
            when = self.control._startup_handler(100.)
            if when == self.printer.reactor.NEVER:
                break
        self.assertFalse(self.control.is_ready)
        self.assertIn("calibration", self.control._startup_error)

    def test_configured_stall_pin_is_used(self):
        printer = Printer()
        control = motor.MotorControl(make_config(
            printer, motor_e_stall="nozzle_mcu:PC1"))
        self.assertEqual(control.stall_monitor.pin_map["e"].raw,
                         "nozzle_mcu:PC1")

    def test_runtime_override_is_verified_without_flash(self):
        printer = Printer()
        registry = printer.firmware.registry
        param = registry.get_by_id("x", 0x46)
        control = motor.MotorControl(make_config(
            printer, **{param.cfg_key: "123.0"}))
        for callback in printer.nozzle.callbacks:
            callback()
        control._handle_serial485_ready()
        for _ in range(15):
            if control._startup_handler(100.) == printer.reactor.NEVER:
                break
        self.assertTrue(control.is_ready, control._startup_error)
        self.assertEqual(printer.firmware.values[(0x82, 0x46)], 123.)
        self.assertFalse(any(func == motor.FUNC_FLASH_PARAM
                             for _, func, _ in printer.firmware.requests))

    def test_runtime_kinematic_fault_shuts_down(self):
        self.start()
        self.printer.firmware.errors[0x82] = 1 << 8
        self.control._process_protection_poll()
        self.assertIsNotNone(self.printer.shutdown)
        self.assertFalse(self.control.is_ready)

    def test_runtime_extruder_fault_pauses_and_verifies_clear(self):
        self.start()
        self.printer.objects["print_stats"] = SimpleNamespace(state="printing")
        pause = self.printer.objects["pause_resume"]
        pause.pause_command_sent = False
        self.printer.objects["stepper_enable"] = mock.Mock()
        self.printer.firmware.errors[0x85] = 1 << 8
        self.control._process_protection_poll()
        pause.request_fault_pause.assert_called_once()
        self.assertIsNone(self.printer.shutdown)
        self.assertNotIn(0x85, self.printer.firmware.errors)

    def test_motor_fault_pause_does_not_outlive_print(self):
        for transition in ("same_print", "cancel", "replacement",
                           "cancel_while_waiting", "pending_cancel"):
            with self.subTest(transition=transition):
                self.setUp()
                self.start()
                printer = self.printer
                pause, stats = prepare_fault_pause(printer)
                self.control.pause_resume = pause
                printer.objects["stepper_enable"] = mock.Mock()
                printer.firmware.errors[0x85] = 1 << 8
                self.control._process_protection_poll()
                pause.v_sd.do_pause.assert_called_once()
                self.assertNotIn(0x85, printer.firmware.errors)
                self.assertIsNone(printer.shutdown)
                callback, = printer.reactor.callbacks
                def cancel():
                    stats.state = "cancelled"
                    stats.print_start_time = None
                    pause.cmd_CANCEL_PRINT(mock.Mock())

                if transition == "cancel_while_waiting":
                    @contextmanager
                    def mutex():
                        cancel()
                        yield
                    printer.gcode.get_mutex.return_value = mutex()
                elif transition == "pending_cancel":
                    pause.cancel_request_pending = True
                elif transition != "same_print":
                    cancel()
                    if transition == "replacement":
                        # New print, including another run of the same file.
                        stats.state = "printing"
                        stats.print_start_time = 200.
                callback(0.)
                self.assertEqual(pause.is_paused, transition == "same_print")
                if transition != "pending_cancel":
                    self.assertEqual(pause.pause_command_sent,
                                     transition == "same_print")
                self.assertIsNone(printer.shutdown)

    def test_factory_calibration_cannot_be_written_by_startup_config(self):
        param = self.printer.firmware.registry.get_by_id("x", 9)
        with self.assertRaisesRegex(ValueError, "Factory motor calibration"):
            motor.MotorControl(make_config(
                self.printer, **{param.cfg_key: "2.0"}))

    def test_nonfinite_calibration_is_rejected(self):
        for value in (float("nan"), float("inf"), None):
            self.assertTrue(motor.is_near_zero_calibration_value(value))

    def test_connection_restart_reinitializes_motors(self):
        self.start()
        self.control._handle_shutdown()
        self.control._handle_serial485_ready()
        self.assertFalse(self.control.is_ready)
        self.assertEqual(self.control._startup_step_index, 0)
        for _ in range(15):
            when = self.control._startup_handler(100.)
            if when == self.printer.reactor.NEVER:
                break
        self.assertTrue(self.control.is_ready)

    def test_shutdown_during_startup_cannot_restore_readiness(self):
        self.control._startup_steps = lambda: (
            ("shutdown", lambda: self.printer.invoke_shutdown("test")),)
        self.control._handle_serial485_ready()
        self.assertEqual(self.control._startup_handler(100.),
                         self.printer.reactor.NEVER)
        self.assertFalse(self.control.is_ready)
        self.assertFalse(self.control.motor_params_init)

    def test_dropped_override_write_blocks_readiness(self):
        printer = Printer()
        param = printer.firmware.registry.get_by_id("x", 0x46)
        original = printer.firmware.reply

        def drop_write(packet, **kwargs):
            body = bytes(packet)
            if body[:4] == bytes([0x82, body[1], 0, motor.FUNC_SYS_PARAM]):
                if body[4:6] == b"\x01\x46":
                    return serial_485.build_485_frame(
                        0x82, motor.FUNC_SYS_PARAM, struct.pack("<f", 300.))
            return original(packet, **kwargs)

        bus = printer.objects["serial_485 serial485"]
        bus.cmd_send_data_with_response.side_effect = (
            lambda packet, *args, **kw: drop_write(packet))
        control = motor.MotorControl(make_config(
            printer, **{param.cfg_key: "123.0"}))
        for callback in printer.nozzle.callbacks:
            callback()
        control._handle_serial485_ready()
        for _ in range(15):
            if control._startup_handler(100.) == printer.reactor.NEVER:
                break
        self.assertFalse(control.is_ready)
        self.assertIn("verify_mismatch", control._startup_error)

    def test_truncated_protection_blocks_startup(self):
        original = self.printer.firmware.reply

        def truncated(packet, **kwargs):
            body = bytes(packet)
            if body[3] == motor.FUNC_PROTECTION and body[4:] == b"\x0b":
                return serial_485.build_485_frame(
                    body[0], motor.FUNC_PROTECTION, b"", header_byte=2)
            return original(packet, **kwargs)

        bus = self.printer.objects["serial_485 serial485"]
        bus.cmd_send_data_with_response.side_effect = (
            lambda packet, *args, **kw: truncated(packet))
        self.control._handle_serial485_ready()
        for _ in range(15):
            when = self.control._startup_handler(100.)
            if when == self.printer.reactor.NEVER:
                break
        self.assertFalse(self.control.is_ready)
        self.assertIn("both 32-bit masks", self.control._startup_error)

    def test_periodic_scope_has_single_read_and_actual_stall_is_distinct(self):
        self.start()
        bus = self.printer.objects["serial_485 serial485"]
        bus.send_periodic_protection.reset_mock()
        self.control._process_protection_poll()
        calls = bus.send_periodic_protection.call_args_list
        self.assertEqual(len(calls), len(self.control.kinematic_axes))
        self.assertTrue(all(bytes(c.args[0])[2:] == b"\x00\x0c\x0b"
                            for c in calls))
        bus.send_periodic_protection.reset_mock()
        callbacks=len(self.printer.reactor.callbacks)
        self.control.note_stall_pin_event("x", 1, 110.)
        self.assertEqual(len(self.printer.reactor.callbacks),callbacks+1)
        self.printer.reactor.callbacks[-1](110.)
        bus.send_periodic_protection.assert_not_called()
        bus.send_event_protection.assert_called_once()
        self.assertIsNone(self.printer.shutdown)

    def test_verified_unexpected_kinematic_fault_still_shuts_down(self):
        self.start()
        self.printer.firmware.errors[0x82] = 1 << 8
        bus = self.printer.objects["serial_485 serial485"]
        callbacks=len(self.printer.reactor.callbacks)
        self.control.note_stall_pin_event("x", 1, 110.)
        self.assertEqual(len(self.printer.reactor.callbacks),callbacks+1)
        self.printer.reactor.callbacks[-1](110.)
        bus.send_event_protection.assert_called_once()
        self.assertIsNotNone(self.printer.shutdown)
        self.assertFalse(
            self.control.motor_fault_detail["x"].get("unverified", False))

    def test_unexpected_kinematic_conflict_uses_existing_shutdown_no_retry(
        self
    ):
        self.start()
        bus = self.printer.objects["serial_485 serial485"]
        bus.send_event_protection.side_effect = (
            serial_485.BusProtectionLeaseConflict(
                "unresolved extended lease; no request sent"))
        emergency = mock.Mock()
        independent_mcu = SimpleNamespace(
            _emergency_stop_cmd=emergency, _is_shutdown=False)
        self.printer.register_event_handler(
            "klippy:shutdown",
            lambda: mcu.MCUConnectHelper._shutdown(independent_mcu))
        bus.cmd_send_data_with_response.reset_mock()
        callbacks=len(self.printer.reactor.callbacks)
        self.control.note_stall_pin_event("x", 1, 110.)
        self.assertEqual(len(self.printer.reactor.callbacks),callbacks+1)
        self.printer.reactor.callbacks[-1](110.)
        bus.send_event_protection.assert_called_once()
        bus.cmd_send_data_with_response.assert_not_called()
        emergency.send.assert_called_once_with()
        self.assertIn("lease_conflict", self.printer.shutdown)
        self.assertTrue(self.control.motor_fault_detail["x"]["unverified"])

    def test_homing_cutter_startup_and_inactive_do_not_use_event_admission(
        self
    ):
        self.start()
        bus = self.printer.objects["serial_485 serial485"]
        bus.send_event_protection.reset_mock()
        self.control.is_homing = True
        self.control.note_stall_pin_event("x", 1, 109.)
        self.printer.reactor.callbacks[-1](109.)
        self.control.is_homing = False
        self.control.note_stall_pin_event("x", 0, 110.)
        self.control.is_check_cut_pos_start = True
        self.control.note_stall_pin_event("x", 1, 111.)
        self.assertTrue(self.control.cut_state)
        self.control.is_check_cut_pos_start = False
        self.control._startup_complete = False
        self.control.note_stall_pin_event("x", 1, 112.)
        bus.send_event_protection.assert_not_called()
        self.assertIsNone(self.printer.shutdown)

    def test_periodic_timeout_sends_once_and_stops(self):
        self.start()
        bus = self.printer.objects["serial_485 serial485"]
        bus.send_periodic_protection.reset_mock()
        bus.send_periodic_protection.side_effect = lambda packet, timeout: None
        self.control._process_protection_poll()
        self.assertEqual(bus.send_periodic_protection.call_count, 1)
        self.assertIsNotNone(self.printer.shutdown)

    def test_invalid_periodic_protection_cannot_be_ignored(self):
        self.start()
        self.control.query_protection_status = mock.Mock(
            side_effect=RuntimeError("truncated protection response"))
        self.control._process_protection_poll()
        self.assertIsNotNone(self.printer.shutdown)
        self.assertFalse(self.control.is_ready)

    def test_startup_retry_rejects_prints_motion_and_enabled_motors(self):
        self.start()
        gcmd = mock.Mock()
        gcmd.error = RuntimeError
        count = len(self.printer.firmware.requests)
        for state in ("printing", "paused"):
            stats = self.printer.objects["print_stats"] = mock.Mock()
            stats.get_status.return_value = {"state": state}
            with self.assertRaisesRegex(RuntimeError, "during a print"):
                self.control.cmd_MOTOR_RETRY_STARTUP(gcmd)
        del self.printer.objects["print_stats"]
        toolhead = self.printer.objects["toolhead"]
        for busy in ((101., 100., True), (0., 100., False)):
            toolhead.check_busy.return_value = busy
            with self.assertRaisesRegex(RuntimeError, "idle motion queue"):
                self.control.cmd_MOTOR_RETRY_STARTUP(gcmd)
        toolhead.check_busy.return_value = (0., 100., True)
        enable = self.printer.objects["stepper_enable"]
        enable.get_status.return_value = {"steppers": {"extruder": True}}
        with self.assertRaisesRegex(RuntimeError, "Disable motors"):
            self.control.cmd_MOTOR_RETRY_STARTUP(gcmd)
        self.assertTrue(self.control.is_ready)
        self.assertEqual(len(self.printer.firmware.requests), count)

    def test_startup_retry_does_not_reset_inflight_step(self):
        control = self.control
        control._handle_serial485_ready()
        control._startup_step_index = 1
        command = mock.Mock(error=CommandError)

        def during_step():
            with self.assertRaisesRegex(CommandError, "already running"):
                control.cmd_MOTOR_RETRY_STARTUP(command)
            self.assertEqual(control._startup_step_index, 1)

        control._startup_steps = lambda: (
            ("serial", lambda: None), ("next_step", during_step))
        control._startup_handler(self.printer.reactor.monotonic())
        self.assertEqual(control._startup_step_index, 2)
        command.respond_info.assert_not_called()

    def test_startup_retry_rechecks_after_idle_guard_yields(self):
        control = self.control
        command = mock.Mock(error=CommandError)
        control._require_service_idle = control._handle_serial485_ready
        control._invalidate_axes_homing = mock.Mock()
        with self.assertRaisesRegex(CommandError, "already running"):
            control.cmd_MOTOR_RETRY_STARTUP(command)
        self.assertTrue(control._startup_started)
        self.assertEqual(control._startup_step_index, 0)
        control._invalidate_axes_homing.assert_not_called()

    def test_startup_retry_invalidates_homing_before_strapping(self):
        self.start()
        gcmd = mock.Mock()
        gcmd.error = RuntimeError
        kin = self.printer.objects["toolhead"].get_kinematics()
        kin.clear_homing_state.reset_mock()
        self.control.cmd_MOTOR_RETRY_STARTUP(gcmd)
        kin.clear_homing_state.assert_called_once_with("xyz")
        self.assertFalse(self.control.is_ready)


class MotorRestartLifecycleTests(unittest.TestCase):
    def run_lifecycle(self, model, phase, result):
        # Actual profile pin assignments from the shipped Plus/Pro model cfgs.
        # No physical GPIO or serial I/O is performed by the test.
        from reactor import Reactor as NativeReactor
        printer = Printer()
        reactor = printer.reactor = NativeReactor()
        axes = "x,y,z,z1" if model == "plus" else "x,y"
        cfg = make_config(printer, motor_axes=axes)
        for axis, (step, direction) in {
            "x": ("PB8", "!PB7"), "y": ("PB10", "PB9"),
            "z": ("PB6", "PB5" if model == "plus" else "!PB5"),
            "z1": ("PB15", "PA1"),
        }.items():
            cfg.fileconfig.set("stepper_" + axis, "step_pin", step)
            cfg.fileconfig.set("stepper_" + axis, "dir_pin", direction)
        if model == "pro":
            cfg.fileconfig.remove_section("stepper_z1")
        control = motor.MotorControl(cfg)
        for callback in printer.nozzle.callbacks:
            callback()
        manager = control.pin_manager
        self.assertEqual(len(manager.outputs), 8 if model == "plus" else 4)
        original = {option: index % 2 for index, (option, _) in
                    enumerate(manager.dir_sequence)}
        levels = dict(original)
        connected = True
        writes = []
        events = []
        errors = []
        late_io = []
        requested = False
        reads = 0

        def send_event(name, *args):
            events.append(name)
            for callback in printer.events.get(name, []):
                callback(*args)

        printer.send_event = send_event

        def request_exit(reason):
            self.assertEqual(reason, result)
            events.append(reason)
            reactor.end()

        printer.request_exit = request_exit
        printer.objects["toolhead"].get_last_move_time.return_value = 0.

        def trigger(eventtime):
            nonlocal connected, requested
            requested = True
            try:
                if result in ("disconnect", "shutdown"):
                    if result == "shutdown":
                        printer.invoke_shutdown("test MCU shutdown")
                    # Model the real post-run disconnect before finalizing
                    # the sleeping discovery callback.
                    reactor.end()
                else:
                    GCodeDispatch.request_restart(SimpleNamespace(
                        is_printer_ready=True, printer=printer), result)
            except Exception as exc:
                errors.append(exc)
                reactor.end()

        def schedule_trigger():
            if not requested:
                reactor.register_callback(trigger)

        for option, pin in manager.outputs.items():
            def write(when, value, option=option):
                if not connected:
                    late_io.append("write")
                    raise RuntimeError("GPIO write after disconnect")
                levels[option] = value ^ manager._inverted[option]
                writes.append((option, levels[option]))
            pin.set_digital.side_effect = write

        def read_levels(options=None):
            nonlocal reads
            if not connected:
                late_io.append("read")
                raise RuntimeError("GPIO read after disconnect")
            reads += 1
            if phase == "restore_readback" and reads == 3:
                schedule_trigger()
                reactor.pause(reactor.monotonic() + .01)
            return tuple((option, levels[option]) for option, _ in
                         manager.dir_sequence if options is None or
                         option in options)

        manager._read_pin_levels = read_levels
        strap = manager.set_motor_pin_dir

        def set_motor_pin_dir():
            if phase == "strap_settle":
                schedule_trigger()
            strap()
            if phase == "address_wait":
                schedule_trigger()

        manager.set_motor_pin_dir = set_motor_pin_dir
        prepare = control.axes.prepare_serial_bus

        def prepare_bus():
            reply = prepare()
            if phase == "pending_rs485":
                # A submitted transaction has a pending completion, like the
                # production RS485 worker; restart must not race that reply.
                pending = reactor.completion()
                schedule_trigger()
                reactor.register_callback(lambda _: pending.complete(reply),
                                          reactor.monotonic() + .01)
                reply = pending.wait(reactor.monotonic() + 1.)
            if phase == "wake_wait":
                schedule_trigger()
            return reply

        control.axes.prepare_serial_bus = prepare_bus
        discover = control._startup_discover_serial_targets
        control._startup_steps = lambda: (
            ("serial_target_discovery", discover),)
        if phase == "success":
            printer.gcode.respond_info.side_effect = lambda msg: (
                reactor.end() if "startup succeeded" in msg else None)

        def watchdog(eventtime):
            errors.append(RuntimeError("lifecycle test timed out"))
            reactor.end()

        reactor.register_callback(watchdog, reactor.monotonic() + 15.)
        control._handle_serial485_ready()
        try:
            reactor.run()
            was_ready = control.is_ready
            # Same order as Printer.run()/main(): disconnect, then finalize.
            connected = False
            printer.send_event("klippy:disconnect")
            reactor.finalize()
        finally:
            reactor.end()
        self.assertEqual(errors, [])
        self.assertEqual(late_io, [])
        self.assertTrue(writes)
        if result in ("disconnect", "shutdown"):
            self.assertNotIn("gcode:request_restart", events)
            self.assertTrue(manager._strapped)
            self.assertFalse(control.is_ready)
        else:
            self.assertEqual(levels, original)
            self.assertFalse(manager._strapped)
            self.assertGreaterEqual(reads, 2)
            if phase == "success":
                self.assertTrue(was_ready)
            else:
                self.assertFalse(was_ready)
                self.assertIn("gcode:request_restart", events)
                self.assertIn(result, events)
                self.assertLess(events.index(result),
                                events.index("klippy:disconnect"))
                self.assertFalse(control.is_ready)

    def test_restart_quiesces_motor_discovery(self):
        for model in ("plus", "pro"):
            for phase, result in (
                ("strap_settle", "restart"),
                ("address_wait", "firmware_restart"),
                ("pending_rs485", "restart"),
                ("wake_wait", "firmware_restart"),
                ("restore_readback", "restart"),
            ):
                with self.subTest(model=model, phase=phase, result=result):
                    self.run_lifecycle(model, phase, result)

    def test_disconnect_does_not_restore_over_closed_mcu(self):
        for model in ("plus", "pro"):
            for result in ("disconnect", "shutdown"):
                with self.subTest(model=model, result=result):
                    self.run_lifecycle(model, "address_wait", result)

    def test_discovery_waits_for_native_ready(self):
        printer = Printer()
        printer.state = "startup"
        control = motor.MotorControl(make_config(printer))
        control._handle_serial485_ready()
        self.assertFalse(control._startup_started)
        self.assertEqual(printer.reactor.timers[control._startup_timer],
                         printer.reactor.NEVER)
        printer.state = "ready"
        for callback in printer.events["klippy:ready"]:
            callback()
        self.assertTrue(control._startup_started)
        self.assertEqual(printer.reactor.timers[control._startup_timer],
                         printer.reactor.monotonic())
        control._handle_serial485_ready()
        self.assertTrue(control._startup_started)

    def test_restart_refuses_incomplete_or_failed_restore(self):
        printer = Printer()
        control = motor.MotorControl(make_config(printer))
        pending = printer.reactor.completion()
        control._startup_step_completion = pending
        before = printer.reactor.monotonic()
        with self.assertRaisesRegex(RuntimeError, "has not safely stopped"):
            control._handle_request_restart(0.)
        self.assertEqual(printer.reactor.monotonic() - before,
                         motor.STARTUP_DISCOVERY_WINDOW)
        self.assertFalse(control.is_ready)
        pending.complete(False)
        control._startup_error = "GPIO readback failed"
        with self.assertRaisesRegex(RuntimeError, "GPIO readback failed"):
            control._handle_request_restart(0.)
        self.assertFalse(control.is_ready)

    def test_normal_discovery_still_restores_and_completes(self):
        for model in ("plus", "pro"):
            with self.subTest(model=model):
                self.run_lifecycle(model, "success", "normal")


class StepperDirectionResetTests(unittest.TestCase):
    def test_endstop_resets_mcu_and_host_stepper_state_without_motion(self):
        endstop = mcu.MCU_endstop.__new__(mcu.MCU_endstop)
        endstop._dispatch = mock.Mock()
        endstop._dispatch.stop.return_value = mcu.MCU_trsync.REASON_HOST_REQUEST
        endstop.reset_steppers(123.0)
        endstop._dispatch.start.assert_called_once_with(123.0)
        endstop._dispatch.stop.assert_called_once_with()

    def test_endstop_rejects_failed_stepper_reset(self):
        endstop = mcu.MCU_endstop.__new__(mcu.MCU_endstop)
        endstop._dispatch = mock.Mock()
        endstop._dispatch.stop.return_value = (
            mcu.MCU_trsync.REASON_COMMS_TIMEOUT)
        with self.assertRaisesRegex(mcu.error, "Unable to reset"):
            endstop.reset_steppers(123.0)


class NozzleConcurrencyTests(unittest.TestCase):
    def test_overlapping_nozzle_requests_are_serialized_on_real_reactor(self):
        import reactor

        printer = Printer()
        printer.reactor = loop = reactor.SelectReactor()
        adapter = motor.NozzleTransparentTransportAdapter(printer.nozzle)
        adapter._build_config()
        results = []
        errors = []
        sent = []

        def send(encoded, *args):
            oid, packet, timeout = encoded
            sent.append(packet)
            callback = printer.nozzle.response
            loop.register_callback(
                lambda eventtime: callback(
                    {"#sent_time": loop.monotonic(), "read": packet}),
                loop.monotonic() + .02)

        printer.nozzle._serial.raw_send_wait_ack.side_effect = send

        def request(eventtime, packet):
            try:
                results.append(adapter.send(packet))
            except Exception as exc:
                errors.append(exc)
            if len(results) + len(errors) == 2:
                loop.end()

        loop.register_callback(lambda eventtime: request(eventtime, b"first"))
        loop.register_callback(lambda eventtime: request(eventtime, b"second"))
        loop.register_callback(lambda eventtime: loop.end(),
                               loop.monotonic() + 2.)
        try:
            loop.run()
        finally:
            loop.finalize()
        self.assertEqual(errors, [])
        self.assertEqual(results, [b"first", b"second"])
        self.assertEqual(sent, [b"first", b"second"])
        self.assertIsNone(printer.nozzle.response)


if __name__ == "__main__":
    unittest.main()

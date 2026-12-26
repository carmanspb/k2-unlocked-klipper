# K2 motor protocol and upstream host integration regression tests.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import configparser
from contextlib import nullcontext
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "klippy"))
from configfile import ConfigWrapper
from gcode import CommandError
import mcu
from extras import motor_control as motor
from extras import serial_485


class Completion:
    def __init__(self, reactor):
        self.reactor = reactor
        self.result = None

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
        self.objects["pins"].setup_pin.side_effect = (
            lambda *a: mock.Mock(get_mcu=lambda: self.objects["mcu"]))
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
        query.send.return_value = {"status": 0}
        self.nozzle = self.objects["mcu nozzle_mcu"] = Nozzle(
            self, self.firmware)
        bus = self.objects["serial_485 serial485"] = mock.Mock()
        bus.cmd_send_data_with_response.side_effect = (
            lambda packet, timeout=1., attempts=1:
            self.firmware.reply(packet))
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

    def test_stall_mode_acknowledgment_is_checked(self):
        transport = mock.Mock()
        transport.send.return_value = serial_485.build_485_frame(
            0x82, 0x11, b"\x02")
        with self.assertRaisesRegex(RuntimeError, "ack mismatch"):
            motor.MotorFirmwareClient(transport).set_stall_mode(0x82, 1)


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
        toolhead.dwell.assert_called_once_with(0.250)
        self.assertEqual(toolhead.wait_moves.call_count, 2)
        self.printer.xy_endstop.reset_steppers.assert_called_once_with(
            toolhead.get_last_move_time.return_value)
        self.assertTrue(self.control.is_ready)
        self.assertIn("startup succeeded",
                      self.printer.gcode.respond_info.call_args.args[0])

    def test_startup_rejects_endstop_without_both_corexy_motors(self):
        self.printer.xy_endstop.get_steppers.return_value = [
            self.printer.steppers["y"]]
        self.control.auto_retry = False
        self.control._handle_serial485_ready()
        for _ in range(20):
            if (self.control._startup_handler(
                    self.printer.reactor.monotonic())
                    == self.printer.reactor.NEVER):
                break
        self.assertFalse(self.control.is_ready)
        self.printer.xy_endstop.reset_steppers.assert_not_called()

    def test_startup_rejects_direction_pin_mismatch_after_reset(self):
        self.control.auto_retry = False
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
                    self.control._startup_handler(deadline)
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
        self.control.auto_retry = False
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

    def test_transient_xy_query_failure_leaves_startup_retryable(self):
        self.start()
        enable = self.printer.objects["stepper_enable"]
        enable.set_motors_enable.reset_mock()
        ready = {"enable_pin": 0, "controller_enabled": True,
                 "driver_enabled": True}
        with mock.patch.object(
            motor.MotorAxisTarget, "control_query",
            side_effect=[RuntimeError("query timeout"), ready, ready],
        ):
            with self.assertRaisesRegex(RuntimeError, "query timeout"):
                self.control._startup_prepare_xy_drivers()
            self.assertFalse(self.printer.firmware.xy_enabled)
            self.assertTrue(self.control._startup_allow_auto_retry)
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
                                   return_value=measured):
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

    def test_discovery_rejects_restore_level_mismatch(self):
        manager = self.control.pin_manager
        before = tuple((option, 0) for option, _level in manager.dir_sequence)
        after = tuple((option, 1) for option, _level in manager.dir_sequence)
        with mock.patch.object(manager, "_read_pin_levels",
                               side_effect=[before, after]):
            manager.set_motor_pin_dir()
            with self.assertRaisesRegex(RuntimeError, "restore did not match"):
                manager.set_motor_pin_normal()

    def test_discovery_retries_a_late_motor(self):
        original = self.control.axes.poll_serial_addr
        attempts = []

        def poll(addr, timeout):
            attempts.append(addr)
            if addr == 0x83 and attempts.count(addr) == 1:
                raise RuntimeError("motor still booting")
            return original(addr, timeout)

        with mock.patch.object(self.control.axes, "poll_serial_addr",
                               side_effect=poll):
            result = self.control._startup_discover_serial_targets()
        self.assertIn("0x83", result["targets"])
        self.assertEqual(attempts.count(0x83), 2)

    def test_missing_motor_never_reaches_ready(self):
        self.printer.firmware.missing.add(0x83)
        self.control.auto_retry = False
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
        with mock.patch.object(motor.MotorAxisTarget, "control_query",
                               side_effect=RuntimeError("driver offline")):
            with self.assertRaisesRegex(RuntimeError, "driver offline"):
                self.control._handle_homing_move_begin(hmove)
        self.assertEqual(self.control._homing_move_depth, 0)

    def test_cut_calibration_refused_during_print_is_a_command_error(self):
        # Any other exception from a command would stop the running print.
        self.start()
        self.printer.objects["print_stats"] = mock.Mock()
        self.printer.objects["print_stats"].get_status.return_value = {
            "state": "paused"}
        self.control.cut_calibration = mock.Mock()
        with self.assertRaisesRegex(
                CommandError, "did not start: .* unavailable during a print"):
            self.control.cmd_CALIBRATE_CUT_POS(mock.Mock(error=CommandError))
        self.control.cut_calibration.run_gcode.assert_not_called()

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
                control.auto_retry = False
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
        self.control.auto_retry = False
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
        pause.send_pause_command.assert_called_once()
        self.assertIsNone(self.printer.shutdown)
        self.assertNotIn(0x85, self.printer.firmware.errors)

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
        control.auto_retry = False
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
        self.control.auto_retry = False
        self.control._handle_serial485_ready()
        for _ in range(15):
            when = self.control._startup_handler(100.)
            if when == self.printer.reactor.NEVER:
                break
        self.assertFalse(self.control.is_ready)
        self.assertIn("both 32-bit masks", self.control._startup_error)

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

    def test_startup_retry_invalidates_homing_before_strapping(self):
        self.start()
        gcmd = mock.Mock()
        gcmd.error = RuntimeError
        kin = self.printer.objects["toolhead"].get_kinematics()
        kin.clear_homing_state.reset_mock()
        self.control.cmd_MOTOR_RETRY_STARTUP(gcmd)
        kin.clear_homing_state.assert_called_once_with("xyz")
        self.assertFalse(self.control.is_ready)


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

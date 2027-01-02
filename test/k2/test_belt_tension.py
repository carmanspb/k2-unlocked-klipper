# Motor-bus and qualification guards for K2 Plus belt tensioners.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.

import configparser
import unittest
from types import SimpleNamespace
from unittest import mock

from test_managed_homing import EventPrinter
from test_thermal_supervision import config_for
from extras import k2_belt_tension as belt
from extras.serial_485 import crc8


class BeltTensionTest(unittest.TestCase):
    def setUp(self):
        printer = EventPrinter()
        printer.command_error = RuntimeError
        printer.get_reactor = mock.Mock()
        printer.get_reactor.return_value.monotonic.return_value = 0.
        printer.objects["gcode"] = mock.Mock()
        printer.objects["z_align"] = mock.Mock(zmax=350.)
        printer.objects["k2_homing_sequence"] = mock.Mock(
            center_height=30., xy_service_speed=120., z_service_speed=5.)
        printer.objects["stepper_enable"] = mock.Mock()
        printer.objects["force_move"] = mock.Mock()
        self.bus = mock.Mock()
        printer.load_object = mock.Mock(return_value=self.bus)
        self.driver = belt.load_config(config_for(
            printer, "k2_belt_tension", {"tensioner_max_travel_mm": 4.25}))
        self.command = mock.Mock()
        self.command.get.side_effect = lambda name, default: default
        self.command.error.side_effect = lambda message: RuntimeError(message)

    def reply(self, address, function, payload):
        body = bytes((len(payload) + 3, 0, function)) + payload
        return bytes((0xf7, address)) + body + bytes((crc8(body),))

    def test_configured_belt_capability_is_actual_device_addresses(self):
        from extras.k2_hardware_bus_client import K2HardwareBusClient
        printer = self.driver.printer
        printer.objects["motor_control"] = SimpleNamespace(axes=SimpleNamespace(
            serial_target_addrs=lambda:[0x81,0x82,0x83,0x84]))
        printer.objects["k2_belt_tension"] = self.driver
        owner = SimpleNamespace(printer=printer,
            _capability_mask=K2HardwareBusClient._capability_mask)
        self.assertEqual(
            K2HardwareBusClient._configured_capabilities(owner), (15, 3))
        printer.objects.pop("k2_belt_tension")
        self.assertEqual(
            K2HardwareBusClient._configured_capabilities(owner), (15, 0))

    def test_enabled_adjustment_requires_configured_travel(self):
        with self.assertRaisesRegex(
                configparser.Error, "tensioner_max_travel_mm"):
            belt.load_config(config_for(
                self.driver.printer, "k2_belt_tension",
                {"enable_adjustment": True}))

    def test_existing_printer_config_travel_still_loads(self):
        driver = belt.load_config(config_for(
            self.driver.printer, "k2_belt_tension",
            {"enable_adjustment": True, "max_travel_mm": 5}))
        self.assertEqual(driver.slider_max, 500)

    def test_automatic_adjustment_range_is_110_to_180_n(self):
        self.assertEqual((self.driver.adjustment_min,
                          self.driver.adjustment_max), (110., 180.))
        for tension in (109.9, 180.1):
            with self.subTest(tension=tension), self.assertRaisesRegex(
                    RuntimeError, "outside the 110.0-180.0 N"):
                self.driver._check_tension_range(
                    self.command, "X", tension)
        for tension in (110., 140., 180.):
            self.driver._check_tension_range(self.command, "X", tension)

    def test_disabled_adjustment_allows_missing_travel(self):
        driver = belt.load_config(config_for(
            self.driver.printer, "k2_belt_tension",
            {"enable_adjustment": False}))
        self.assertIsNone(driver.slider_max)
        with self.assertRaisesRegex(RuntimeError, "needs printer"):
            driver.cmd_adjust(self.command)
        self.bus.cmd_send_data_with_response.assert_not_called()

    def test_reads_both_belts_on_the_existing_bus(self):
        lo = (-150000).to_bytes(4, "big", signed=True)
        hi = (-50000).to_bytes(4, "big", signed=True)
        adc = (-75000).to_bytes(4, "big", signed=True)

        def respond(request, **kwargs):
            address, _, _, function = request[:4]
            payloads = {belt.READ_VERSION: bytes((1, 2, 3, 4)),
                        belt.READ_FLASH: b"\x03\x00\x00\x00\x64" + lo + hi,
                        belt.READ_ADC: adc}
            return self.reply(address, function, payloads[function])

        self.bus.cmd_send_data_with_response.side_effect = respond
        self.driver.cmd_status(self.command)
        result = self.driver.get_status(0.)["belts"]
        self.assertEqual(result["X"]["tension"], 155.)
        self.assertEqual(result["Y"]["position"], 100)
        self.assertIn("adc=-75000, calibration_adc=-150000/-50000",
                      self.command.respond_info.call_args.args[0])
        self.assertEqual(
            {call.args[0][0] for call in
             self.bus.cmd_send_data_with_response.call_args_list},
            {0x21, 0x22})
        self.assertEqual(self.bus.cmd_send_data_with_response.call_count, 10)

    def test_wrong_axis_is_rejected(self):
        self.bus.cmd_send_data_with_response.return_value = self.reply(
            0x22, belt.READ_VERSION, b"1234")
        with self.assertRaisesRegex(RuntimeError, "unexpected motor-bus reply"):
            self.driver.cmd_status(self.command)

    def test_bad_checksum_stops_before_reading_adc(self):
        reply = bytearray(self.reply(0x21, belt.READ_VERSION, b"1234"))
        reply[-1] ^= 1
        self.bus.cmd_send_data_with_response.return_value = bytes(reply)
        with self.assertRaisesRegex(RuntimeError, "invalid checksum"):
            self.driver.cmd_status(self.command)
        self.bus.cmd_send_data_with_response.assert_called_once()
        self.assertEqual(self.driver.get_status(0.)["belts"], {})

    def test_adjustment_does_not_require_confirm(self):
        self.driver.adjustment_enabled = True
        self.driver.print_stats.get_status.return_value = {"state": "standby"}
        toolhead = self.driver.printer.objects["toolhead"] = mock.Mock()
        toolhead.get_status.return_value = {"homed_axes": "xyz"}
        toolhead.get_position.return_value = [175., 175., 5., 0.]
        self.command.get_int.return_value = 0
        self.command.get_float.return_value = 140.
        self.driver._read = mock.Mock(return_value={"position": 100})
        self.driver._measure = mock.Mock(return_value=None)
        self.driver._prepare_bed_and_head = mock.Mock()
        with self.assertRaisesRegex(RuntimeError, "calibration is missing"):
            self.driver.cmd_adjust(self.command)
        self.command.get_int.assert_not_called()

    def test_unhomed_z_homes_xy_before_measuring_belts(self):
        self.driver.adjustment_enabled = True
        self.driver.print_stats.get_status.return_value = {"state": "standby"}
        toolhead = self.driver.printer.objects["toolhead"] = mock.Mock()
        toolhead.get_status.side_effect = [
            {"homed_axes": ""},
            {"homed_axes": "xy", "axis_minimum": (0., 0.),
             "axis_maximum": (350., 350.)}]
        self.command.get_float.return_value = 140.
        events = []
        self.driver.gcode.run_script_from_command.side_effect = (
            lambda script: events.append(script))
        self.driver._read = mock.Mock(
            side_effect=lambda axis: events.append("read " + axis) or
            {"position": 0})
        self.driver._validate_readings = mock.Mock()
        def settle(_head):
            events.append("settle")
        self.driver._settle_head_cycle = mock.Mock(side_effect=settle)
        self.driver._run_adjustment = mock.Mock(
            side_effect=lambda gcmd, head, readings, target:
            events.append("adjust " + next(iter(readings))))
        self.driver.cmd_adjust(self.command)
        self.assertEqual(events, ["G28 X Y", "read X", "read Y",
                                  "settle", "adjust X"])
        toolhead.manual_move.assert_called_once_with([225., 345.], 120.)
        toolhead.get_position.assert_not_called()
        self.assertEqual(
            self.driver.printer.objects[
                "stepper_enable"].set_motors_enable.call_args_list[0],
            mock.call(["stepper_x", "stepper_y"], False))
        toolhead.get_kinematics().clear_homing_state.assert_called_once_with(
            "xy")
        self.driver._run_adjustment.assert_called_once()

    def test_known_z_reaches_measured_bottom_before_motor_release(self):
        toolhead = mock.Mock()
        toolhead.get_status.side_effect = [
            {"homed_axes": "z", "axis_minimum": (0., 0., 0.),
             "axis_maximum": (350., 350., 352.5)},
            {"homed_axes": "xyz", "axis_minimum": (0., 0., 0.),
             "axis_maximum": (350., 350., 352.5)}]
        toolhead.get_position.return_value = [0., 0., 10., 0.]
        self.driver.printer.objects["z_align"].get_status.return_value = {
            "bottom_z": 355., "z_limit": 357.5}
        toolhead.get_kinematics().max_z_velocity = 30.
        motion = mock.Mock()
        motion.attach_mock(toolhead.manual_move, "move")
        motion.attach_mock(toolhead.wait_moves, "wait")
        motion.attach_mock(self.driver.gcode.run_script_from_command, "gcode")
        motors = self.driver.printer.objects["stepper_enable"]
        motion.attach_mock(motors.set_motors_enable, "enable")
        self.driver._prepare_bed_and_head(self.command, toolhead)
        self.assertEqual(motion.mock_calls, [
            mock.call.wait(),
            mock.call.move([None, None, 320.], 30.),
            mock.call.move([None, None, 355.], 5.),
            mock.call.wait(),
            mock.call.gcode("G28 X Y"),
            mock.call.wait(),
            mock.call.move([225., 345.], 120.),
            mock.call.wait(),
            mock.call.enable(["stepper_x", "stepper_y"], False)])

    def test_known_z_uses_nominal_bottom_without_a_measured_switch(self):
        toolhead = mock.Mock()
        toolhead.get_status.side_effect = [
            {"homed_axes": "z", "axis_minimum": (0., 0., 0.),
             "axis_maximum": (350., 350., 352.5)},
            {"homed_axes": "xyz", "axis_minimum": (0., 0., 0.),
             "axis_maximum": (350., 350., 352.5)}]
        toolhead.get_position.return_value = [0., 0., 200., 0.]
        self.driver.printer.objects["z_align"].get_status.return_value = {
            "bottom_z": None, "z_limit": 352.5}
        self.driver._prepare_bed_and_head(self.command, toolhead)
        self.assertEqual(toolhead.manual_move.call_args_list[-2],
                         mock.call([None, None, 350.], 5.))

    def test_near_bottom_uses_only_final_speed_and_custom_park(self):
        toolhead = mock.Mock()
        toolhead.get_status.return_value = {
            "homed_axes": "xyz", "axis_minimum": (0., 0., 0.),
            "axis_maximum": (350., 350., 352.5)}
        toolhead.get_position.return_value = [0., 0., 340., 0.]
        printer = self.driver.printer
        printer.objects["z_align"].get_status.return_value = {
            "bottom_z": 349., "z_limit": 351.5}
        printer.objects["k2_homing_sequence"].z_service_speed = 4.
        driver = belt.load_config(config_for(printer, "k2_belt_tension", {
            "settle_park": "210, 330", "tensioner_max_travel_mm": 4.25}))
        driver._prepare_bed_and_head(self.command, toolhead)
        self.assertEqual(toolhead.manual_move.call_args_list, [
            mock.call([None, None, 349.], 4.),
            mock.call([210., 330.], 120.)])

    def test_adjustment_disabled_before_sending_bus_requests(self):
        with self.assertRaisesRegex(RuntimeError, "needs printer"):
            self.driver.cmd_adjust(self.command)
        self.bus.cmd_send_data_with_response.assert_not_called()

    def test_range_limit_clips_moves_and_reports_manual_adjustment(self):
        target = 150.125
        for start, measured, endpoint, direction, action in (
            (423, 125., 425, 1, "tighten"),
            (2, 158., 0, 0, "loosen"),
        ):
            with self.subTest(direction=direction):
                info = {"position": start, "flash_calibration": b"12345678"}
                self.driver._measure = mock.Mock(return_value=measured)
                self.driver._request = mock.Mock(
                    side_effect=lambda axis, fn, data, size: data)
                toolhead = mock.Mock()
                toolhead.get_status.return_value = {
                    "axis_minimum": (0., 0., 0.),
                    "axis_maximum": (350., 350., 352.5)}
                self.driver.printer.objects["force_move"] = mock.Mock()
                with self.assertRaisesRegex(
                        RuntimeError,
                        rf"Manually {action} the X belt") as raised:
                    self.driver._run_adjustment(
                        self.command, toolhead, {"X": info}, target)
                self.assertIn(
                    "BELT_TENSION AXES=X TARGET=150.125",
                    str(raised.exception))
                self.assertEqual(info["position"], endpoint)
                calls = self.driver._request.call_args_list
                self.assertEqual([c.args[1] for c in calls],
                                 [belt.MOVE, belt.WRITE_FLASH])
                self.assertEqual(calls[0].args[2],
                                 bytes((direction, 0, 0, 0, 2)))

    def test_stock_settle_returns_to_same_park_position(self):
        toolhead = mock.Mock()
        toolhead.get_status.return_value = {
            "axis_minimum": (0., 0., 0.),
            "axis_maximum": (350., 350., 352.5)}
        self.driver._adjust_axis = mock.Mock(return_value=(140., 0))
        self.driver._measure = mock.Mock(return_value=140.)
        force_move = self.driver.printer.objects["force_move"] = mock.Mock()
        force_move.lookup_stepper.side_effect = (
            lambda name: (mock.sentinel.x_stepper if name == "stepper_x"
                          else mock.sentinel.y_stepper))
        self.driver._run_adjustment(
            self.command, toolhead, {"X": {"position": 25}}, 140.)
        sweep = [mock.call(mock.sentinel.x_stepper, -200., 60.),
                 mock.call(mock.sentinel.y_stepper, 200., 60.),
                 mock.call(mock.sentinel.x_stepper, 200., 60.),
                 mock.call(mock.sentinel.y_stepper, -200., 60.)]
        self.assertEqual(force_move.manual_move.call_args_list,
                         sweep * 3)
        x, y = 225., 345.
        visited = set()
        for call in force_move.manual_move.call_args_list:
            motor, distance, _ = call.args
            if motor == mock.sentinel.x_stepper:
                x += distance / 2.
                y += distance / 2.
            else:
                x += distance / 2.
                y -= distance / 2.
            self.assertTrue(0. <= x <= 350. and 0. <= y <= 350.)
            visited.add((x, y))
        self.assertEqual(visited, {(125., 245.), (225., 145.),
                                   (325., 245.), (225., 345.)})
        self.assertEqual((x, y), (225., 345.))
        toolhead.manual_move.assert_not_called()
        self.assertEqual(self.driver._adjust_axis.call_count, 2)
        self.assertIn("tensioner slider=25 (0.250/4.250 mm)",
                      self.command.respond_info.call_args.args[0])

    def test_stock_cycle_reads_only_after_returning_to_park(self):
        toolhead = mock.Mock()
        self.driver._measure = mock.Mock()
        force_move = self.driver.printer.objects["force_move"]
        force_move.lookup_stepper.side_effect = lambda name: name
        self.driver._settle_head_cycle(toolhead)
        self.driver._measure.assert_not_called()
        self.assertEqual([c.args[:2] for c in
                          force_move.manual_move.call_args_list], [
            ("stepper_x", -200.), ("stepper_y", 200.),
            ("stepper_x", 200.), ("stepper_y", -200.)])

    def test_xy_adjusts_one_axis_then_reads_both_after_sweep(self):
        events = []
        readings = {"X": {"position": 100}, "Y": {"position": 100}}
        pairs = iter(((130., 150.), (135., 145.), (140., 145.),
                      (140., 140.), (140., 140.), (140., 140.)))
        values = iter(value for pair in pairs for value in pair)
        self.driver._measure = mock.Mock(
            side_effect=lambda axis, info:
            events.append("read " + axis) or next(values))
        def adjust(_gcmd, axis, info, target, **kwargs):
            events.append("adjust " + axis)
            info["position"] += (5 if axis == "X" else -5)
            return target, 1
        self.driver._adjust_axis = mock.Mock(side_effect=adjust)
        self.driver._settle_head_cycle = mock.Mock(
            side_effect=lambda head: events.append("settle"))
        self.driver._run_adjustment(
            self.command, mock.Mock(), readings, 140.)
        self.assertEqual([event for event in events
                          if event.startswith("adjust ")],
                         ["adjust X", "adjust Y"])
        self.assertEqual(events[:5],
                         ["read X", "read Y", "settle", "read X", "read Y"])
        self.assertEqual(events[-3:], ["settle", "read X", "read Y"])
        for index, event in enumerate(events):
            if event.startswith("adjust "):
                self.assertEqual(events[index + 1:index + 4],
                                 ["settle", "read X", "read Y"])

    def test_xy_stops_after_two_isolated_wrong_way_batches(self):
        readings = {"X": {"position": 100}, "Y": {"position": 100}}
        values = iter((130., 140., 130., 140.,
                       129., 140., 128., 140.))
        self.driver._measure = mock.Mock(
            side_effect=lambda axis, info: next(values))
        def adjust(_gcmd, axis, info, target, **kwargs):
            self.assertEqual(axis, "X")
            info["position"] += 3
            return 130., 1
        self.driver._adjust_axis = mock.Mock(side_effect=adjust)
        self.driver._settle_head_cycle = mock.Mock()
        with self.assertRaisesRegex(
                RuntimeError, "did not respond consistently"):
            self.driver._run_adjustment(
                self.command, mock.Mock(), readings, 140.)
        self.assertEqual(self.driver._adjust_axis.call_count, 2)

    def test_nonresponsive_adjustment_stops_before_travel_limit(self):
        info = {"position": 100, "flash_calibration": b"12345678"}
        self.driver.slider_max = 10000
        self.driver._measure = mock.Mock(return_value=125.)
        self.driver._request = mock.Mock(
            side_effect=lambda axis, fn, data, size: data)
        self.driver.printer.objects["force_move"] = mock.Mock()
        toolhead = mock.Mock()
        with self.assertRaisesRegex(
                RuntimeError, r"did not respond consistently"):
            self.driver._adjust_and_settle(
                self.command, toolhead, "X", info, 140.)
        self.assertLess(info["position"], self.driver.slider_max)

    def test_settle_batch_limits_moves_and_travel(self):
        info = {"position": 100, "flash_calibration": b"12345678"}
        self.driver._measure = mock.Mock(return_value=110.)
        self.driver._request = mock.Mock(
            side_effect=lambda axis, fn, data, size: data)
        tension, moves = self.driver._adjust_axis(
            self.command, "X", info, 180.)
        self.assertEqual((tension, moves), (110., 1))
        self.assertEqual(info["position"], 150)
        movement = [call.args[2][-1] for call in
                    self.driver._request.call_args_list
                    if call.args[1] == belt.MOVE]
        self.assertEqual(movement, [50])

    def test_large_gap_uses_one_larger_move_before_settling(self):
        info = {"position": 100, "flash_calibration": b"12345678"}
        self.driver._measure = mock.Mock(return_value=110.)
        self.driver._request = mock.Mock(
            side_effect=lambda axis, fn, data, size: data)
        tension, moves = self.driver._adjust_axis(
            self.command, "X", info, 140.)
        self.assertEqual((tension, moves), (110., 1))
        self.assertEqual(info["position"], 130)
        movement = [call.args[2][-1] for call in
                    self.driver._request.call_args_list
                    if call.args[1] == belt.MOVE]
        self.assertEqual(movement, [30])

    def test_large_gap_without_slope_uses_full_budget_after_probe(self):
        info = {"position": 100, "flash_calibration": b"12345678"}
        self.driver._measure = mock.Mock(return_value=110.)
        self.driver._request = mock.Mock(
            side_effect=lambda axis, fn, data, size: data)
        self.driver._adjust_axis(
            self.command, "X", info, 140., start_count=1)
        movement = [call.args[2][-1] for call in
                    self.driver._request.call_args_list
                    if call.args[1] == belt.MOVE]
        self.assertEqual(movement, [50])

    def test_near_target_move_is_capped_at_five_units(self):
        info = {"position": 100, "flash_calibration": b"12345678"}
        self.driver._measure = mock.Mock(return_value=145.)
        self.driver._request = mock.Mock(
            side_effect=lambda axis, fn, data, size: data)
        self.driver._adjust_axis(
            self.command, "X", info, 140., slope=.1)
        movement = [call.args[2][-1] for call in
                    self.driver._request.call_args_list
                    if call.args[1] == belt.MOVE]
        self.assertEqual(movement, [5, 5])

    def test_settle_rebound_increases_near_target_correction(self):
        moves = []
        for rebound in (0., 2.):
            info = {"position": 100, "flash_calibration": b"12345678"}
            self.driver._measure = mock.Mock(return_value=143.2)
            self.driver._request = mock.Mock(
                side_effect=lambda axis, fn, data, size: data)
            self.driver._adjust_axis(
                self.command, "X", info, 140., max_moves=1,
                slope=1., settle_rebound=rebound)
            moves.append(next(call.args[2][-1] for call in
                              self.driver._request.call_args_list
                              if call.args[1] == belt.MOVE))
        self.assertEqual(moves, [2, 4])

    def test_measured_slope_reduces_next_move_near_target(self):
        info = {"position": 100, "flash_calibration": b"12345678"}
        self.driver._measure = mock.Mock(return_value=125.)
        self.driver._request = mock.Mock(
            side_effect=lambda axis, fn, data, size: data)
        self.driver._adjust_axis(
            self.command, "X", info, 140., slope=2.)
        movement = [call.args[2][-1] for call in
                    self.driver._request.call_args_list
                    if call.args[1] == belt.MOVE]
        self.assertEqual(movement, [6, 6])

    def test_head_settles_between_adjustment_batches(self):
        events = []
        info = {"position": 100}
        toolhead = mock.Mock()
        outcomes = iter(((130., 2), (140., 1), (140., 0), (140., 0)))
        self.driver._adjust_axis = mock.Mock(
            side_effect=lambda *args, **kwargs:
            events.append("adjust") or next(outcomes))
        self.driver._settle_head_cycle = mock.Mock(
            side_effect=lambda head: events.append("settle"))
        readings = iter((130., 130., 140., 140., 140.))
        self.driver._measure = mock.Mock(
            side_effect=lambda axis, reading:
            events.append("measure") or next(readings))
        self.driver._run_adjustment(
            self.command, toolhead, {"X": info}, 140.)
        self.assertEqual(events, ["measure", "adjust", "settle", "measure",
                                  "adjust", "settle", "measure",
                                  "adjust", "settle", "measure",
                                  "settle", "measure"])

    def test_slope_is_learned_from_settled_readings(self):
        info = {"position": 100}
        outcomes = iter(((100., 1, 137), (120., 1, 150),
                         (140., 0, 150), (140., 0, 150)))
        seen_slopes = []
        seen_rebounds = []

        def adjust(*args, **kwargs):
            seen_slopes.append(kwargs["slope"])
            seen_rebounds.append(kwargs["settle_rebound"])
            tension, moves, position = next(outcomes)
            info["position"] = position
            return tension, moves

        self.driver._adjust_axis = mock.Mock(side_effect=adjust)
        self.driver._settle_head_cycle = mock.Mock()
        self.driver._measure = mock.Mock(
            side_effect=(100., 120., 140., 140., 140.))
        self.driver._run_adjustment(
            self.command, mock.Mock(), {"X": info}, 140.)
        self.assertIsNone(seen_slopes[0])
        self.assertAlmostEqual(seen_slopes[1], 20. / 37.)
        self.assertAlmostEqual(seen_rebounds[2], 1.5)

    def test_missing_calibration_points_to_creality_firmware(self):
        self.driver.adjustment_enabled = True
        self.driver.print_stats.get_status.return_value = {"state": "standby"}
        toolhead = self.driver.printer.objects["toolhead"] = mock.Mock()
        toolhead.get_status.return_value = {"homed_axes": "xyz"}
        toolhead.get_position.return_value = [175., 175., 5., 0.]
        self.command.get_int.return_value = 1
        self.command.get_float.return_value = 140.
        self.driver._read = mock.Mock(return_value={"position": 100})
        self.driver._measure = mock.Mock(return_value=None)
        self.driver._prepare_bed_and_head = mock.Mock()
        with self.assertRaisesRegex(
                RuntimeError, r"X belt tension module calibration.*"
                r"Creality firmware.*Module Calibration Process"):
            self.driver.cmd_adjust(self.command)
        self.bus.cmd_send_data_with_response.assert_not_called()

    def test_adjustment_writes_position_once_after_convergence(self):
        info = {"position": 10, "flash_calibration": b"12345678"}
        self.driver._measure = mock.Mock(side_effect=[130., 137., 140.])
        self.driver._request = mock.Mock(
            side_effect=lambda axis, fn, data, size: data)
        self.driver._adjust_axis(self.command, "X", info, 140.)
        self.assertEqual(info["position"], 22)
        calls = self.driver._request.call_args_list
        self.assertEqual([c.args[1] for c in calls],
                         [belt.MOVE, belt.MOVE, belt.WRITE_FLASH])
        self.assertEqual([c.args[2][-1] for c in calls[:2]], [10, 2])
        self.assertIn(
            "Belt X adjustment 1: tighten 10 units; slider 10 -> 20 "
            "(0.10 -> 0.20 mm of 4.25 mm); tension 130.0 -> 137.0 N",
            self.command.respond_info.call_args_list[0].args[0])
        self.assertIn(
            "Belt X adjustment 2: tighten 2 units; slider 20 -> 22 "
            "(0.20 -> 0.22 mm of 4.25 mm); tension 137.0 -> 140.0 N",
            self.command.respond_info.call_args_list[1].args[0])

    def test_rejects_invalid_position_on_either_axis_before_moving(self):
        with self.assertRaisesRegex(RuntimeError, r"Belt Y slider"):
            self.driver._measure = mock.Mock(return_value=140.)
            self.driver._validate_readings(
                self.command, {"X": {"position": 25},
                               "Y": {"position": 426}})
        self.bus.cmd_send_data_with_response.assert_not_called()

    def test_failed_xy_homing_still_releases_xy_motors(self):
        self.driver.adjustment_enabled = True
        self.driver.print_stats.get_status.return_value = {"state": "standby"}
        toolhead = self.driver.printer.objects["toolhead"] = mock.Mock()
        toolhead.get_status.return_value = {"homed_axes": ""}
        self.command.get_float.return_value = 140.
        calls = []

        def run_script(script):
            calls.append(script)
            if script == "G28 X Y":
                raise RuntimeError("X switch failed")

        self.driver.gcode.run_script_from_command.side_effect = run_script
        with self.assertRaisesRegex(RuntimeError, "X switch failed"):
            self.driver.cmd_adjust(self.command)
        self.assertEqual(calls, ["G28 X Y"])
        self.driver.printer.objects[
            "stepper_enable"].set_motors_enable.assert_called_once_with(
                ["stepper_x", "stepper_y"], False)
        self.bus.cmd_send_data_with_response.assert_not_called()

    def test_ambiguous_move_invalidates_flash_position(self):
        info = {"position": 10, "flash_calibration": b"12345678"}
        self.driver._measure = mock.Mock(side_effect=[130., 133.])
        moves = 0

        def request(axis, function, data, size):
            nonlocal moves
            if function == belt.MOVE:
                moves += 1
                if moves == 2:
                    raise RuntimeError("No acknowledgement")
            return data

        self.driver._request = mock.Mock(side_effect=request)
        with self.assertRaisesRegex(RuntimeError, "slider position is unknown"):
            self.driver._adjust_axis(self.command, "X", info, 140.)
        self.assertIsNone(info["position"])
        self.assertIn("X", self.driver.uncertain_axes)
        self.driver._request.assert_called_with(
            "X", belt.WRITE_FLASH, b"\x03" + belt.UNSET + b"12345678", 13)

    def test_move_waits_for_controller_step_timer(self):
        self.driver._request = mock.Mock(
            return_value=b"\x01" + (10).to_bytes(4, "big"))
        info = {"position": 0}
        self.driver._move_slider(self.command, "X", info, True, 10)
        expected = 10 * belt.MOVE_SECONDS_PER_UNIT + .15
        self.driver.reactor.pause.assert_called_once_with(expected)

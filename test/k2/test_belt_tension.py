# Motor-bus and qualification guards for K2 Plus belt tensioners.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.

import configparser
import unittest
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
        self.assertEqual(driver.slider_max, 5000)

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
        with self.assertRaisesRegex(RuntimeError, "calibration is missing"):
            self.driver.cmd_adjust(self.command)
        self.command.get_int.assert_not_called()

    def test_adjustment_disabled_before_sending_bus_requests(self):
        with self.assertRaisesRegex(RuntimeError, "needs printer"):
            self.driver.cmd_adjust(self.command)
        self.bus.cmd_send_data_with_response.assert_not_called()

    def test_range_limit_clips_moves_and_reports_manual_adjustment(self):
        target = 150.125
        for start, measured, endpoint, direction, action in (
            (4248, 118., 4250, 1, "tighten"),
            (2, 162., 0, 0, "loosen"),
        ):
            with self.subTest(direction=direction):
                info = {"position": start, "flash_calibration": b"12345678"}
                self.driver._measure = mock.Mock(return_value=measured)
                self.driver._request = mock.Mock(
                    side_effect=lambda axis, fn, data, size: data)
                toolhead = mock.Mock()
                toolhead.get_status.return_value = {
                    "axis_minimum": (0., 0.), "axis_maximum": (350., 350.)}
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
                self.assertEqual(toolhead.manual_move.call_args_list, [
                    mock.call([175., 330.], 60.),
                    mock.call([175., 130.], 60.),
                    mock.call([175., 330.], 60.),
                    mock.call([175., 130.], 60.),
                    mock.call([175., 330.], 60.),
                ])

    def test_convergence_failure_is_distinct_from_a_travel_limit(self):
        info = {"position": 100, "flash_calibration": b"12345678"}
        self.driver._measure = mock.Mock(return_value=118.)
        self.driver._request = mock.Mock(
            side_effect=lambda axis, fn, data, size: data)
        with self.assertRaisesRegex(RuntimeError, r"did not converge"):
            self.driver._adjust_axis(self.command, "X", info, 140.)
        self.assertLess(info["position"], self.driver.slider_max)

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
        self.assertEqual(info["position"], 18)
        calls = self.driver._request.call_args_list
        self.assertEqual([c.args[1] for c in calls],
                         [belt.MOVE, belt.MOVE, belt.WRITE_FLASH])
        self.assertEqual([c.args[2][-1] for c in calls[:2]], [7, 1])

    def test_rejects_invalid_position_on_either_axis_before_moving(self):
        with self.assertRaisesRegex(RuntimeError, r"Belt Y slider"):
            self.driver._measure = mock.Mock(return_value=140.)
            self.driver._validate_readings(
                self.command, {"X": {"position": 2500},
                               "Y": {"position": 4251}})
        self.bus.cmd_send_data_with_response.assert_not_called()

    def test_waits_for_queued_motion_before_reading_clearance(self):
        self.driver.adjustment_enabled = True
        self.driver.print_stats = mock.Mock()
        self.driver.print_stats.get_status.return_value = {"state": "standby"}
        toolhead = self.driver.printer.objects["toolhead"] = mock.Mock()
        toolhead.get_status.return_value = {"homed_axes": "xyz"}
        toolhead.get_position.return_value = [175., 175., 4., 0.]
        self.command.get_int.return_value = 1
        self.command.get_float.return_value = 140.
        with self.assertRaisesRegex(RuntimeError, "Z5"):
            self.driver.cmd_adjust(self.command)
        self.assertLess(
            toolhead.mock_calls.index(mock.call.wait_moves()),
            toolhead.mock_calls.index(mock.call.get_position()))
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

# Motor-bus and qualification guards for K2 Plus belt tensioners.
# This file may be distributed under the terms of the GNU GPLv3 license.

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
        self.driver = belt.load_config(config_for(printer, "k2_belt_tension"))
        self.command = mock.Mock()
        self.command.get.side_effect = lambda name, default: default
        self.command.error.side_effect = lambda message: RuntimeError(message)

    def reply(self, address, function, payload):
        body = bytes((len(payload) + 3, 0, function)) + payload
        return bytes((0xf7, address)) + body + bytes((crc8(body),))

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
        self.assertEqual(
            {call.args[0][0] for call in self.bus.cmd_send_data_with_response.call_args_list},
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

    def test_adjustment_disabled_before_sending_bus_requests(self):
        with self.assertRaisesRegex(RuntimeError, "needs printer qualification"):
            self.driver.cmd_adjust(self.command)
        self.bus.cmd_send_data_with_response.assert_not_called()

    def test_adjustment_writes_position_once_after_convergence(self):
        info = {"position": 10, "flash_calibration": b"12345678"}
        self.driver._measure = mock.Mock(side_effect=[130., 137., 140.])
        self.driver._request = mock.Mock(side_effect=lambda axis, fn, data, size: data)
        self.driver._adjust_axis(self.command, "X", info, 140.)
        self.assertEqual(info["position"], 19)
        calls = self.driver._request.call_args_list
        self.assertEqual([c.args[1] for c in calls],
                         [belt.MOVE, belt.MOVE, belt.WRITE_FLASH])

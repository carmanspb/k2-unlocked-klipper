# Stock K2 MCU ADC fault handling without printer hardware.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.

import unittest
from unittest import mock

import mcu


class CrealityFakeShutdownTests(unittest.TestCase):
    def test_adc_fault_requests_global_and_forced_mcu_shutdown(self):
        helper = mcu.MCUConnectHelper.__new__(mcu.MCUConnectHelper)
        helper._is_shutdown = False
        helper._name = "mcu"
        helper._mcu = mock.Mock()
        helper._mcu.clock32_to_clock64.return_value = 42
        helper._printer = mock.Mock()
        helper._reactor = mock.Mock()
        helper._shutdown = mock.Mock()

        helper._handle_creality_fakeshutdown(
            {"#name": "fakeshutdown", "clock": 7})

        helper._printer.invoke_async_shutdown.assert_called_once_with(
            "MCU shutdown", {
                "reason": "ADC out of range", "mcu": "mcu",
                "event_type": "fakeshutdown", "shutdown_clock": 42})
        callback = helper._reactor.register_async_callback.call_args.args[0]
        callback(0.)
        helper._shutdown.assert_called_once_with(force=True)

    def test_duplicate_adc_fault_does_not_schedule_another_shutdown(self):
        helper = mcu.MCUConnectHelper.__new__(mcu.MCUConnectHelper)
        helper._is_shutdown = True
        helper._reactor = mock.Mock()
        helper._handle_creality_fakeshutdown({"#name": "fakeshutdown"})
        helper._reactor.register_async_callback.assert_not_called()


if __name__ == "__main__":
    unittest.main()

# Copyright (C) 2026 Simon Petkov <219259732+carmanspb@users.noreply.github.com>
# This file may be distributed under the terms of the GNU GPLv3 license.
"""Regression coverage for rejecting bad Cartographer coil samples."""

import importlib.util
from pathlib import Path
import sys
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "klippy"), str(ROOT / "lib/cartographer")]

if not all(importlib.util.find_spec(name)
           for name in ("greenlet", "typing_extensions")):
    raise unittest.SkipTest("Cartographer runtime dependencies are required")

from cartographer.adapters.klipper.logging import GCodeConsoleFormatter
from cartographer.mcu.constants import (
    INVALID_FREQUENCY_COUNTS, SHORTED_FREQUENCY_VALUE,
)
from cartographer.mcu.mcu import CartographerMcu


class CartographerCoilFaultTests(unittest.TestCase):
    def setUp(self):
        self.platform = mock.Mock()
        self.platform.clock_to_print_time.return_value = 1.0
        self.platform.get_requested_position.return_value = None
        self.platform.is_disconnected.return_value = False
        self.scheduler = mock.Mock()
        self.mcu = CartographerMcu(self.platform, self.scheduler)
        self.mcu._constants = mock.Mock(minimum_count=30_000_000)
        self.mcu._constants.count_to_frequency.return_value = 24_000_000
        self.mcu._constants.calculate_temperature.return_value = 20.5

    def sample(self, count):
        self.mcu._process_raw_data({"clock": 1, "data": count, "temp": 1})

    def test_preflight_checks_a_fresh_sample_without_starting_motion(self):
        self.sample(30_000_000)
        self.mcu._sensor_ready = True

        def receive_sample(predicate, **_kwargs):
            self.assertFalse(predicate())
            self.sample(next(iter(INVALID_FREQUENCY_COUNTS)))
            self.assertFalse(predicate())
            self.sample(30_000_001)
            return predicate()

        self.scheduler.wait_until.side_effect = receive_sample
        with (mock.patch.object(self.mcu, "start_streaming") as start,
              mock.patch.object(self.mcu, "stop_streaming") as stop):
            self.mcu.check_coil()
        start.assert_called_once()
        stop.assert_called_once()
        self.assertTrue(self.mcu._sensor_ready)
        self.assertEqual(self.mcu.get_last_sample().raw_count, 30_000_001)
        dispatch = self.platform.create_trigger_dispatch.return_value
        dispatch.start.assert_not_called()

    def test_active_preflight_waits_for_a_fresh_valid_sample(self):
        def receive_sample(predicate, **_kwargs):
            self.assertFalse(predicate())
            self.assertTrue(self.mcu._sensor_ready)
            self.sample(30_000_000)
            return predicate()

        with (mock.patch.object(self.mcu, "start_streaming") as start,
              mock.patch.object(self.mcu, "stop_streaming") as stop):
            self.sample(30_000_000)
            with self.mcu.start_session() as session:
                self.scheduler.wait_until.side_effect = receive_sample
                self.mcu.check_coil()
                self.assertEqual(len(session.items), 1)
                start.assert_called_once()
                stop.assert_not_called()
        self.platform.invoke_shutdown.assert_not_called()

    def test_active_preflight_keeps_fault_detection_enabled(self):
        def receive_fault(predicate, **_kwargs):
            self.assertFalse(predicate())
            self.sample(SHORTED_FREQUENCY_VALUE)
            return predicate()

        with (mock.patch.object(self.mcu, "start_streaming"),
              mock.patch.object(self.mcu, "stop_streaming") as stop):
            self.sample(30_000_000)
            with self.mcu.start_session() as session:
                self.scheduler.wait_until.side_effect = receive_fault
                with self.assertLogs("cartographer.mcu.mcu", level="ERROR"):
                    with self.assertRaisesRegex(
                            RuntimeError, "Cartographer coil signal"):
                        self.mcu.check_coil()
                with self.assertRaisesRegex(RuntimeError, "coil is shorted"):
                    session.wait_for(bool)
                stop.assert_not_called()
        self.platform.invoke_shutdown.assert_called_once()

    def test_connect_leaves_measurement_stopped(self):
        self.mcu._commands = mock.Mock()
        with (mock.patch.object(self.mcu, "start_streaming") as start,
              mock.patch.object(self.mcu, "stop_streaming") as stop):
            self.mcu._handle_connect()
        start.assert_not_called()
        stop.assert_called_once()
        self.scheduler.wait_until.assert_not_called()

    def test_preflight_rejects_fault_or_missing_samples_without_shutdown(self):
        for count in (SHORTED_FREQUENCY_VALUE, None):
            with self.subTest(count=count):
                def receive_sample(predicate, **_kwargs):
                    if count is not None:
                        self.sample(count)
                    return predicate()

                self.scheduler.wait_until.side_effect = receive_sample
                with (mock.patch.object(self.mcu, "start_streaming"),
                      mock.patch.object(self.mcu, "stop_streaming") as stop):
                    with self.assertLogs("cartographer.mcu.mcu", level="DEBUG"):
                        with self.assertRaisesRegex(
                                RuntimeError, "Cartographer coil signal"):
                            self.mcu.check_coil()
                stop.assert_called_once()
                self.assertFalse(self.mcu._sensor_ready)
        self.platform.invoke_shutdown.assert_not_called()

    def test_idle_coil_fault_can_be_rechecked_and_keeps_diagnostics(self):
        with self.assertLogs("cartographer.mcu.mcu", level="ERROR") as logs:
            self.sample(SHORTED_FREQUENCY_VALUE)
            self.sample(SHORTED_FREQUENCY_VALUE)
        self.assertEqual(len(logs.records), 1)
        console_message = GCodeConsoleFormatter().format(logs.records[0])
        self.assertTrue(console_message.startswith("!! Cartographer coil"))
        self.assertIsNone(self.mcu.get_last_sample())
        sample = self.mcu.get_status(0)["last_sample"]
        self.assertEqual(sample["temperature"], 20.5)
        self.platform.invoke_shutdown.assert_not_called()

        self.mcu._commands = mock.Mock()

        def receive_sample(predicate, **kwargs):
            self.assertGreater(kwargs["timeout"], 0)
            self.assertFalse(predicate())
            self.sample(next(counts))
            return predicate()

        counts = iter((SHORTED_FREQUENCY_VALUE, 30_000_000))
        self.scheduler.wait_until.side_effect = receive_sample
        with self.assertLogs("cartographer.mcu.mcu", level="ERROR"):
            with self.assertRaisesRegex(RuntimeError, "coil is shorted"):
                self.mcu.start_session()
        self.assertFalse(self.mcu._stream.sessions)
        with self.mcu.start_session() as session:
            self.assertEqual(session.items[-1].raw_count, 30_000_000)
        self.assertIsNone(self.mcu.get_status(0)["data_error"])
        self.assertEqual(
            self.mcu._commands.send_stream_state.call_args_list,
            [mock.call(enable=True), mock.call(enable=False)] * 2)
        self.platform.invoke_shutdown.assert_not_called()

    def test_session_can_wait_through_sensor_initialization(self):
        def receive_sample(predicate, **_kwargs):
            self.sample(0)
            self.assertFalse(predicate())
            session = next(iter(self.mcu._stream.sessions))
            self.assertEqual(session.items, [])
            self.sample(30_000_001)
            return predicate()

        self.scheduler.wait_until.side_effect = receive_sample
        with (mock.patch.object(self.mcu, "start_streaming"),
              mock.patch.object(self.mcu, "stop_streaming")):
            with self.mcu.start_session() as session:
                self.assertEqual(session.items[-1].raw_count, 30_000_001)
        self.platform.invoke_shutdown.assert_not_called()

    def test_session_timeout_stops_streaming_without_shutdown(self):
        def receive_sample(predicate, **kwargs):
            self.assertGreater(kwargs["timeout"], 0)
            self.sample(0)
            return predicate()

        self.scheduler.wait_until.side_effect = receive_sample
        with (mock.patch.object(self.mcu, "start_streaming"),
              mock.patch.object(self.mcu, "stop_streaming") as stop):
            with self.assertRaisesRegex(RuntimeError, "not ready after"):
                self.mcu.start_session()
        self.assertFalse(self.mcu._stream.sessions)
        stop.assert_called_once()
        self.platform.invoke_shutdown.assert_not_called()

    def test_fault_during_scan_aborts_and_discards_invalid_samples(self):
        self.sample(30_000_000)
        with (mock.patch.object(self.mcu, "start_streaming"),
              mock.patch.object(self.mcu, "stop_streaming")):
            with self.mcu.start_session() as session:
                self.sample(30_000_000)
                with self.assertLogs("cartographer.mcu.mcu", level="ERROR"):
                    self.sample(SHORTED_FREQUENCY_VALUE)
                with self.assertRaisesRegex(RuntimeError, "coil is shorted"):
                    session.wait_for(bool)
                with self.assertRaisesRegex(RuntimeError, "coil is shorted"):
                    self.mcu.start_session()
                counts = [sample.raw_count for sample in session.items]
                self.assertEqual(counts, [30_000_000])
        self.platform.invoke_shutdown.assert_called_once()

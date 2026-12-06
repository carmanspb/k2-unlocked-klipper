# ADXL345 firmware protocol regressions; no hardware operations.
# Copyright (C) 2026 Simon Petkov <219259732+carmanspb@users.noreply.github.com>
# This file may be distributed under the terms of the GNU GPLv3 license.
from pathlib import Path
import sys
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
from extras import adxl345_compat as compat
from extras import bulk_sensor


class ProtocolTests(unittest.TestCase):
    def mcu(self, formats):
        mcu = mock.Mock()
        mcu.check_valid_response.side_effect = lambda fmt: fmt in formats
        mcu.get_printer.return_value.config_error = ValueError
        mcu.get_printer.return_value.command_error = ValueError
        return mcu

    def test_modern_reader_keeps_native_response_queue(self):
        mcu = self.mcu({compat.BULK_STATUS, bulk_sensor.SENSOR_BULK_FMT})
        reader = compat.ADXLFixedFreqReader(mcu, 1000, 'BBBBB')
        reader.setup_query_command('query_adxl345_status oid=%c', 4, 9)
        self.assertFalse(reader.legacy)
        self.assertIsInstance(reader, bulk_sensor.FixedFreqReader)
        mcu.register_serial_response.assert_called_once_with(
            reader.bulk_queue._handle_data, bulk_sensor.SENSOR_BULK_FMT, 4)

    def test_legacy_reader_uses_native_decoder_with_legacy_queue(self):
        mcu = self.mcu({compat.LEGACY_STATUS, compat.LEGACY_DATA})
        reader = compat.ADXLFixedFreqReader(mcu, 1000, 'BBBBB')
        reader.setup_query_command('query_adxl345_status oid=%c', 4, 9)
        self.assertTrue(reader.legacy)
        self.assertEqual(reader.samples_per_block, 10)
        mcu.register_serial_response.assert_called_once_with(
            reader.bulk_queue._handle_data, compat.LEGACY_DATA, 4)
        reader.bulk_queue._handle_data({'sequence': 0, 'data': bytes(5)})
        reader._update_clock = mock.Mock()
        reader.clock_sync = mock.Mock()
        reader.clock_sync.get_time_translation.return_value = (1., 0., .01)
        self.assertEqual(reader.pull_samples(), [(1., 0, 0, 0, 0, 0)])

    def test_incomplete_protocol_is_rejected(self):
        for formats in ({compat.BULK_STATUS}, {compat.LEGACY_DATA}, set()):
            reader = compat.ADXLFixedFreqReader(self.mcu(formats), 1, 'BBBBB')
            with self.assertRaisesRegex(ValueError, 'Unsupported'):
                reader.setup_query_command('query_adxl345_status oid=%c', 1, 2)

    def test_fifo_retry_and_normalization(self):
        query = mock.Mock()
        query.send.side_effect = [dict(fifo=63), dict(
            fifo=0x83, buffered=10, limit_count=7, clock=20)]
        printer = mock.Mock(command_error=ValueError)
        status = compat.LegacyStatusQuery(query, printer)
        status.start_clock = 100
        result = status.send([4])
        self.assertEqual(result['buffered'], 25)
        self.assertEqual(result['possible_overflows'], 7)
        self.assertEqual(status.start_clock, 0)
        self.assertEqual(query.send.call_args_list,
                         [mock.call([4], minclock=100)] * 2)

    def test_invalid_fifo_and_partial_samples_fail(self):
        for params in (dict(fifo=33), dict(fifo=0, buffered=3),
                       dict(fifo=0, buffered=55)):
            query = mock.Mock()
            query.send.return_value = params
            status = compat.LegacyStatusQuery(
                query, mock.Mock(command_error=ValueError))
            with self.assertRaises(ValueError):
                status.send([4])
            self.assertLessEqual(query.send.call_count, 5)

    def test_scheduled_start_and_fifo_draining_stop(self):
        mcu = self.mcu(set())
        mcu.get_printer.return_value.get_reactor.return_value.monotonic.\
            return_value = 2.
        mcu.estimated_print_time.return_value = 3.
        mcu.print_time_to_clock.return_value = 3100
        command, status = mock.Mock(), mock.Mock()
        reader = mock.Mock(oid=4)
        wrapper = compat.LegacyMeasurementCommand(
            mcu, command, status, reader, 9)
        wrapper.send([4, 100])
        self.assertEqual(status.start_clock, 3100)
        command.send.assert_called_once_with([4, 3100, 100], reqclock=3100)
        wrapper.send_wait_ack([4, 0])
        mcu.lookup_query_command.return_value.send.assert_called_once_with(
            [4, 0, 0])
        with self.assertRaises(ValueError):
            wrapper.send_wait_ack([4, 100])

    def test_native_start_preserves_controller_power_ownership(self):
        from extras import adxl345
        for legacy in (False, True):
            sensor = adxl345.ADXL345.__new__(adxl345.ADXL345)
            sensor.printer = mock.Mock(command_error=ValueError)
            sensor.mcu = mock.Mock()
            sensor.oid, sensor.name, sensor.data_rate = 4, 'synthetic', 3200
            sensor.read_reg = lambda reg: adxl345.ADXL345_DEV_ID
            sensor.set_reg = mock.Mock()
            sensor.query_adxl345_cmd = mock.Mock()
            sensor.ffreader = mock.Mock(legacy=legacy)
            sensor._start_measurements()
            power_on = mock.call(adxl345.REG_POWER_CTL, 8)
            self.assertEqual(power_on in sensor.set_reg.call_args_list,
                             not legacy)
            sensor.ffreader.note_start.assert_called_once()
            sensor.ffreader.note_start.side_effect = ValueError('no status')
            with self.assertRaisesRegex(ValueError, 'no status'):
                sensor._start_measurements()
            sensor.query_adxl345_cmd.send_wait_ack.assert_called_once_with(
                [4, 0])
            sensor.ffreader.note_end.assert_called_once()

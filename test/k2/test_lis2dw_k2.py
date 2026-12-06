# Legacy K2 LIS2DW protocol and native helper compatibility.
# Copyright (C) 2026 Simon Petkov <219259732+carmanspb@users.noreply.github.com>
# This file may be distributed under the terms of the GNU GPLv3 license.
from pathlib import Path
import struct
import sys
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
from extras import lis2dw_k2, bulk_sensor


class LIS2DWTests(unittest.TestCase):
    def test_legacy_queue_uses_upstream_full_response_format(self):
        config = mock.Mock()
        config.get_name.return_value = 'lis2dw_k2'
        config.get.return_value = 'x,y,z'
        spi = mock.Mock()
        spi.get_oid.return_value = 2
        spi.get_mcu.return_value.create_oid.return_value = 4
        with mock.patch.object(lis2dw_k2.bus, 'MCU_SPI_from_config',
                               return_value=spi), mock.patch.object(
                lis2dw_k2.adxl345, 'AccelCommandHelper'), mock.patch.object(
                lis2dw_k2.adxl345, 'read_axes_map',
                return_value=((0, 1.), (1, 1.), (2, 1.))):
            sensor = lis2dw_k2.LIS2DW(config)
        spi.get_mcu.return_value.register_serial_response.\
            assert_called_once_with(sensor.bulk_queue._handle_data,
                'lis2dw_data oid=%c sequence=%hu data=%*s', 4)
        self.assertIsInstance(sensor.batch_bulk, bulk_sensor.BatchBulkHelper)
        sensor._build_config()
        sensor.mcu.lookup_command.assert_called_with(
            'query_lis2dw oid=%c clock=%u rest_ticks=%u',
            cq=spi.get_command_queue.return_value)

    def test_signed_samples_axis_mapping_and_sequence_wrap(self):
        sensor = lis2dw_k2.LIS2DW.__new__(lis2dw_k2.LIS2DW)
        sensor.axes_map = ((2, -1.), (0, 2.), (1, 1.))
        sensor.last_sequence = 65536
        sensor.clock_sync = mock.Mock()
        sensor.clock_sync.get_time_translation.return_value = (1., 524280, .01)
        samples = sensor._decode_samples([{
            'sequence': 65535, 'data': struct.pack('<hhh', -2, 3, -4)}])
        self.assertEqual(samples, [(1., 4., -4., 3.)])
        sensor.clock_sync.set_last_chip_clock.assert_called_with(524280)

    def test_full_fifo_is_counted_and_invalid_status_is_bounded(self):
        sensor = lis2dw_k2.LIS2DW.__new__(lis2dw_k2.LIS2DW)
        sensor.printer = mock.Mock(command_error=ValueError)
        sensor.mcu, sensor.clock_sync = mock.Mock(), mock.Mock()
        sensor.mcu.clock32_to_clock64.side_effect = lambda clock: clock
        sensor.oid = 4
        sensor.last_sequence = sensor.last_limit_count = 0
        sensor.max_query_duration = 1 << 31
        sensor.query_lis2dw_status_cmd = mock.Mock()
        response = dict(fifo=32, buffered=6, limit_count=0, clock=100,
                        query_ticks=2, next_sequence=1)
        sensor.query_lis2dw_status_cmd.send.return_value = response
        sensor._update_clock(is_reset=True, minclock=10)
        sensor.clock_sync.reset.assert_called_once_with(101, 42)
        response['fifo'] = 63
        sensor.query_lis2dw_status_cmd.reset_mock()
        with self.assertRaisesRegex(ValueError, 'fifo'):
            sensor._update_clock()
        self.assertEqual(sensor.query_lis2dw_status_cmd.send.call_count, 5)
        response.update(fifo=0, buffered=7)
        with self.assertRaisesRegex(ValueError, 'buffered'):
            sensor._update_clock()

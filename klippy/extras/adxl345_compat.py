# ADXL345 controller protocol compatibility.
# Legacy formats and FIFO accounting follow Klipper v0.11.0, adxl345.py
# and src/sensor_adxl345.c, Copyright Kevin O'Connor and Dmitry Butyugin.
# Copyright (C) 2026 Simon Petkov <219259732+carmanspb@users.noreply.github.com>
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import bulk_sensor

BULK_STATUS = (
    'sensor_bulk_status oid=%c clock=%u query_ticks=%u next_sequence=%hu'
    ' buffered=%u possible_overflows=%hu')
LEGACY_STATUS = (
    'adxl345_status oid=%c clock=%u query_ticks=%u next_sequence=%hu'
    ' buffered=%c fifo=%c limit_count=%hu')
LEGACY_DATA = 'adxl345_data oid=%c sequence=%hu data=%*s'
MODERN_QUERY = 'query_adxl345 oid=%c rest_ticks=%u'
LEGACY_QUERY = 'query_adxl345 oid=%c clock=%u rest_ticks=%u'


class LegacyStatusQuery:
    def __init__(self, query, printer):
        self.query = query
        self.printer = printer
        self.start_clock = 0

    def send(self, data):
        for attempt in range(5):
            params = self.query.send(data, minclock=self.start_clock)
            fifo = params['fifo'] & 0x7f
            if fifo <= 32:
                break
        else:
            raise self.printer.command_error('Unable to query ADXL345 FIFO')
        self.start_clock = 0
        buffered = params['buffered']
        if not 0 <= buffered <= 50 or buffered % 5:
            raise self.printer.command_error('Invalid ADXL345 buffered data')
        result = dict(params)
        result['buffered'] = buffered + fifo * 5
        result['possible_overflows'] = params['limit_count']
        return result


class ADXLFixedFreqReader(bulk_sensor.FixedFreqReader):
    def __init__(self, mcu, chip_clock_smooth, unpack_fmt):
        super().__init__(mcu, chip_clock_smooth, unpack_fmt)
        self.legacy = False

    def setup_query_command(self, msgformat, oid, cq):
        if (self.mcu.check_valid_response(BULK_STATUS)
                and self.mcu.check_valid_response(bulk_sensor.SENSOR_BULK_FMT)):
            return super().setup_query_command(msgformat, oid, cq)
        if not (self.mcu.check_valid_response(LEGACY_STATUS)
                and self.mcu.check_valid_response(LEGACY_DATA)):
            raise self.mcu.get_printer().config_error(
                'Unsupported ADXL345 controller response formats')
        self.legacy = True
        self.oid = oid
        query = self.mcu.lookup_query_command(
            msgformat, LEGACY_STATUS, oid=oid, cq=cq)
        self.query_status_cmd = LegacyStatusQuery(query, self.mcu.get_printer())
        self.bulk_queue = bulk_sensor.BulkDataQueue(
            self.mcu, msg_fmt=LEGACY_DATA, oid=oid)


class LegacyMeasurementCommand:
    def __init__(self, mcu, command, status_query, reader, queue):
        self.mcu = mcu
        self.command = command
        self.status_query = status_query
        self.reader = reader
        self.queue = queue
        self.stop_query = mcu.lookup_query_command(
            LEGACY_QUERY, LEGACY_STATUS, oid=reader.oid, cq=queue)

    def send(self, data):
        oid, rest_ticks = data
        if not rest_ticks:
            return self.send_wait_ack(data)
        now = self.mcu.get_printer().get_reactor().monotonic()
        clock = self.mcu.print_time_to_clock(
            self.mcu.estimated_print_time(now) + .1)
        self.status_query.start_clock = clock
        self.command.send([oid, clock, rest_ticks], reqclock=clock)

    def send_wait_ack(self, data):
        oid, rest_ticks = data
        if rest_ticks:
            raise ValueError('Legacy ADXL345 stop requires zero rest_ticks')
        # The stop response follows FIFO drain; a serial ACK alone does not.
        self.stop_query.send([oid, 0, 0])

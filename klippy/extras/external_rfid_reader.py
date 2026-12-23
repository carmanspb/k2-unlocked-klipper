# Copyright (C) 2026  36573259+Jacob10383@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
# Source: https://github.com/Jacob10383/kalico
# Modified for K2 Unlocked on 2026-12-22 to share its RS-485 transport and
# RFID profile handling.
# Modifications: https://github.com/carmanspb/k2-unlocked-klipper
"""Read the side-panel RFID reader's cached tag when the MCU signals a scan."""

import logging

from . import box_protocol
from .serial_485 import build_485_body


READER_ADDRESS = 0x11
GET_RECORD = 0x02
RECORD_SIZE = 0x28
READER_NOTIFY_PIN = "!PA5"
REQUEST_TIMEOUT = 0.5
REQUEST_ATTEMPTS = 2


def decode_record(response):
    reply = box_protocol.decode_reply(response, READER_ADDRESS, GET_RECORD)
    if reply.status != box_protocol.STATUS_OK:
        raise ValueError("reader returned status 0x%02x" % (reply.status,))
    if reply.payload == b"unknown":
        return None
    if len(reply.payload) != RECORD_SIZE:
        raise ValueError("invalid RFID record length")
    record = reply.payload.decode("ascii").rstrip("\x00")
    if not record.strip():
        raise ValueError("empty RFID record")
    # Keep the fixed-width format required by the external spool handler.
    record = record.ljust(RECORD_SIZE)
    return {
        "record_ascii": record,
        "fields": {
            name: record[offset:offset + size].rstrip("\x00")
            for name, offset, size in box_protocol.RFID_RECORD_FIELDS
        },
    }


class ExternalRfidReader:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.serial = None
        self.generation = 0
        self.reading = False
        notify_pin = config.get("notify_pin", READER_NOTIFY_PIN)
        if not config.getboolean("enabled", True):
            return

        self.printer.register_event_handler("serial_485:ready", self._ready)
        for event in ("serial_485:disconnect", "klippy:disconnect",
                      "klippy:shutdown"):
            self.printer.register_event_handler(event, self._disconnect)
        buttons = self.printer.load_object(config, "buttons")
        buttons.register_buttons([notify_pin], self._notify)
        gcode = self.printer.lookup_object("gcode")
        gcode.register_command("RFID_READER_READ", self.cmd_RFID_READER_READ,
                               desc="Read the side-panel RFID reader's cache")

    def _ready(self):
        if not self.printer.is_shutdown():
            self.serial = self.printer.lookup_object("serial_485 serial485")

    def _disconnect(self, *args):
        self.serial = None
        self.generation += 1

    def _notify(self, _eventtime, state):
        if state and self.serial is not None:
            self._read_record()

    def _read_record(self):
        if self.serial is None:
            return "transport unavailable"
        if self.reading:
            return "read already in progress"
        generation = self.generation
        self.reading = True
        try:
            request = build_485_body(READER_ADDRESS, GET_RECORD,
                                     header_byte=0xFF)
            response = self.serial.cmd_send_data_with_response(
                request, timeout=REQUEST_TIMEOUT, attempts=REQUEST_ATTEMPTS)
            if generation != self.generation:
                return "transport disconnected"
            if response is None:
                return "no response"
            record = decode_record(response)
            if record is None:
                return "no recognized tag in reader cache"
            self.printer.send_event("external_rfid_reader:record", record)
            return "tag record received"
        except (OSError, RuntimeError, ValueError) as error:
            logging.warning("Side RFID read failed: %s", error)
            return "read failed (see klippy.log)"
        finally:
            self.reading = False

    def cmd_RFID_READER_READ(self, gcmd):
        gcmd.respond_info("Side RFID reader: %s" % (self._read_record(),))


def load_config(config):
    return ExternalRfidReader(config)

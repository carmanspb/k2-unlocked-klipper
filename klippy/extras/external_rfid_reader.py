# Copyright (C) 2026  36573259+Jacob10383@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
# Source: https://github.com/Jacob10383/kalico
# Modified for K2 Unlocked on 2026-12-22 to share its RS-485 transport and
# RFID profile handling.
# Modifications: https://github.com/carmanspb/k2-unlocked-klipper
"""Read the side-panel RFID reader's cached tag when the MCU signals a scan."""

import logging

from . import box_protocol
from .serial_485 import (build_485_body, BusDeferred, BusReadAmbiguous,
                         BusReadFenced)


READER_ADDRESS = 0x11
GET_RECORD = 0x02
RECORD_SIZE = 0x28
READER_NOTIFY_PIN = "!PA5"
REQUEST_TIMEOUT = 0.5
REQUEST_ATTEMPTS = 2
RETRY_DELAYS = (0.15, 0.3, 0.6)
SCAN_WINDOW = 2.0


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
        self.reactor = self.printer.get_reactor()
        self.serial = None
        self.generation = 0
        self.reading = False
        self.boot_notify = False
        self.notify_asserted = None
        self.needs_drain = False
        self.read_fenced = False
        self.drain_only = False
        self.pending = None
        self.last_record = None
        self.resolving = None
        notify_pin = config.get("notify_pin", READER_NOTIFY_PIN)
        if not config.getboolean("enabled", True):
            return

        self.timer = self.reactor.register_timer(self._poll)
        self.printer.register_event_handler("serial_485:ready", self._ready)
        self.printer.register_event_handler("klippy:ready", self._rearm)
        self.printer.register_event_handler("serial_485:disconnect",
                                            self._transport_disconnect)
        for event in ("klippy:disconnect", "klippy:shutdown"):
            self.printer.register_event_handler(event, self._disconnect)
        for event in ("virtual_sdcard:before_start",
                      "virtual_sdcard:reset_file",
                      "pause_resume:resumed", "pause_resume:cancel_requested"):
            self.printer.register_event_handler(event, self._cancel_scan)
        # Reconsider a missed asserted notification when ordinary state or
        # telemetry events already run. Drain only when idle or the side
        # spool is unrelated to verified CFS activity.
        for event in ("idle_timeout:ready", "idle_timeout:idle",
                      "print_stats:complete_printing",
                      "print_stats:cancelled_printing",
                      "print_stats:error_printing", "print_stats:reset",
                      "box:ready", "box:poll_sample",
                      "motor_control:startup_settled"):
            self.printer.register_event_handler(event, self._maybe_drain)
        buttons = self.printer.load_object(config, "buttons")
        buttons.register_buttons([notify_pin], self._notify)
        gcode = self.printer.lookup_object("gcode")
        gcode.register_command("RFID_READER_READ", self.cmd_RFID_READER_READ,
                               desc="Read the side-panel RFID reader's cache")

    def get_status(self, eventtime):
        # Last observed notification, not a synchronous GPIO read.
        return {
            "notification_asserted": self.notify_asserted,
            "deferred_cache_drain": self.needs_drain,
            "scan_pending": self.pending is not None or
                            (self.read_fenced and self.needs_drain),
            "read_scope_fenced": self.read_fenced,
        }

    def _context(self):
        if self.printer.get_state_message()[1] != "ready":
            return None
        box = self.printer.lookup_object("box", None)
        return (box.external_rfid_context(self.reactor.monotonic())
                if box is not None else None)

    def _ready(self):
        if self.printer.is_shutdown():
            return
        self.serial = self.printer.lookup_object("serial_485 serial485")
        self._rearm()

    def _rearm(self):
        # Both Klipper and its transport may become ready independently. Only
        # an observed asserted notification warrants a cache fetch on ready.
        if (self.boot_notify and self.serial is not None
                and self.printer.get_state_message()[1] == "ready"):
            self.boot_notify = False
            self._notify(self.reactor.monotonic(), True)
        self._maybe_drain()

    def _maybe_drain(self, *args):
        if (self.read_fenced or not self.needs_drain or not self.notify_asserted
                or self.serial is None or self.pending is not None
                or self.reading):
            return
        context = self._context()
        if context is None or context[0] not in ("idle", "cfs"):
            return
        # The notification predates eligibility. Clear the reader's latch
        # without treating the cached tag as a fresh spool presentation.
        self.needs_drain = False
        self.drain_only = True
        self.pending = (context, self.reactor.monotonic() + SCAN_WINDOW,
                        0, False)
        self.reactor.update_timer(self.timer, self.reactor.NOW)

    def _transport_disconnect(self, *args):
        self.serial = None
        self._cancel_scan()

    def _disconnect(self, *args):
        self._transport_disconnect()
        self.notify_asserted = None
        self.needs_drain = False

    def _cancel_scan(self, *args):
        self.generation += 1
        if self.notify_asserted and (self.pending is not None
                                     or self.boot_notify):
            self.needs_drain = True
        self.boot_notify = False
        self.pending = None
        self.drain_only = False
        self.reactor.update_timer(self.timer, self.reactor.NEVER)

    def _notify(self, _eventtime, state):
        self.notify_asserted = bool(state)
        if self.read_fenced:
            # A new physical edge is useful intent, not proof that the
            # earlier read's wire ambiguity closed. Preserve it without TX
            # or reapplying the reader cache.
            self.needs_drain = bool(state)
            return
        if not state:
            self.needs_drain = False
        if (self.serial is None
                or self.printer.get_state_message()[1] != "ready"):
            # An assertion observed during startup may be an old latched
            # record, not a fresh eligible presentation. Only preserve a
            # normal scan across a temporary transport outage while eligible.
            self.boot_notify = bool(state and self._context() is not None)
            if state and not self.boot_notify:
                self.needs_drain = True
            return
        if not state:
            return
        context = self._context()
        if context is None:
            self.needs_drain = True
            return
        # This is a fresh eligible edge, not a continuation of a stale drain.
        self.needs_drain = False
        self.drain_only = False
        now = self.reactor.monotonic()
        if self.pending is not None:
            # A new notification replaces the context, never the existing
            # retry budget. Do not publish a response overtaken by this edge.
            previous, deadline, attempt, cache_cleared = self.pending
            self.pending = (context, deadline, attempt,
                            cache_cleared and previous == context)
            return
        # A manual diagnostic may be in flight; retain one fresh scan.
        self.pending = (context, now + SCAN_WINDOW, 0, False)
        if not self.reading:
            self.reactor.update_timer(self.timer, self.reactor.NOW)

    def _query(self, timeout, attempts=1, background=False):
        request = build_485_body(READER_ADDRESS, GET_RECORD,
                                 header_byte=0xFF)
        try:
            if background:
                admitted, response = self.serial.try_send_data_with_response(
                    request, timeout)
                if not admitted:
                    return "bus busy", None
            else:
                response = self.serial.cmd_send_data_with_response(
                    request, timeout=timeout, attempts=attempts)
            if response is None:
                return "no response", None
            record = decode_record(response)
            if record is None:
                return "no recognized tag in reader cache", None
            return "tag record received", record
        except BusDeferred:
            return "bus busy", None
        except (BusReadAmbiguous, BusReadFenced):
            return "reader response scope fenced", None
        except (OSError, RuntimeError, ValueError) as error:
            logging.warning("Side RFID read failed: %s", error)
            return "read failed (see klippy.log)", None

    def _publish(self, record, context, *, fresh_scan=False):
        if context != self._context():
            return "printer state changed"
        raw = record["record_ascii"]
        if self.resolving is not None and self.resolving[0] == raw:
            return "profile resolution pending"
        request = (raw, object())
        self.resolving = request
        generation = self.generation

        def resolved(outcome):
            if self.resolving is not request or outcome == "pending":
                return
            self.resolving = None
            # Intentional rejection (manual edit/state change/conflicting link)
            # consumes the observed cache record without applying it. A later
            # edge is not proof of freshness. Genuine persistence failures
            # may be retried by a subsequent presentation.
            if outcome != "failed":
                self.last_record = raw
            # A successful current physical scan is distinct from a cached
            # diagnostic read, and may complete asynchronously.
            if (fresh_scan and outcome == "applied"
                    and generation == self.generation):
                self.printer.send_event("external_rfid_reader:applied")

        try:
            self.printer.send_event(
                "external_rfid_reader:record", record, resolved)
        except (OSError, RuntimeError, ValueError) as error:
            resolved("failed")
            logging.warning("Side RFID profile update failed: %s", error)
            return "profile update failed (see klippy.log)"
        return "tag record received"

    def _poll(self, _eventtime):
        if self.pending is None or self.serial is None:
            return self.reactor.NEVER
        request = self.pending
        drain_only = self.drain_only
        context, deadline, _attempt, cache_cleared = request
        now = self.reactor.monotonic()
        if (context != self._context()
                or (drain_only and not self.notify_asserted)):
            if self.notify_asserted:
                self.needs_drain = True
            self.pending = None
            return self.reactor.NEVER
        if now >= deadline:
            logging.info(
                "Side RFID scan ended before another query: time limit")
            if self.notify_asserted and (not drain_only or _attempt == 0):
                self.needs_drain = True
            self.pending = None
            return self.reactor.NEVER
        # Admission is atomic inside the existing bus queue, including open
        # transaction sessions. Never queue a background scan behind them.
        generation = self.generation
        self.reading = True
        try:
            message, record = self._query(
                min(REQUEST_TIMEOUT, deadline - now), background=True)
        finally:
            self.reading = False
        now = self.reactor.monotonic()
        if self.pending is None:
            return self.reactor.NEVER
        if generation != self.generation:
            # A new notification after reconnect has its own scan window.
            return self.reactor.NOW
        if message == "reader response scope fenced":
            self.read_fenced = True
            self.needs_drain = bool(self.notify_asserted)
            self.pending = None
            # Optional side reader failure never stops printing. No timer
            # or readiness event can prove recovery of this same wire key.
            logging.warning(
                "Side RFID cache read unavailable until verified recovery")
            return self.reactor.NEVER
        if message == "bus busy":
            if drain_only and self.pending is request and _attempt == 0:
                # No command was admitted. Keep the stale latch intent for
                # the next eligibility event, without a new retry timer or
                # treating worker contention as a failed reader transaction.
                self.needs_drain = bool(self.notify_asserted)
                self.pending = None
                return self.reactor.NEVER
            retry = now + RETRY_DELAYS[0]
            if retry < deadline:
                return retry
            if not drain_only and self.notify_asserted:
                self.needs_drain = True
            self.pending = None
            logging.info("Side RFID scan ended: bus busy")
            return self.reactor.NEVER
        if (drain_only and self.pending is request
                and (record is not None
                     or message == "no recognized tag in reader cache")):
            if record is not None:
                self.resolving = None
                self.last_record = record["record_ascii"]
            self.pending = None
            logging.info("Side RFID discarded deferred notification")
            return self.reactor.NEVER
        if (not drain_only and self.pending is request and now < deadline
                and record is not None
                and (self.resolving is None
                     or self.resolving[0] != record["record_ascii"])
                and (cache_cleared
                     or record["record_ascii"] != self.last_record)):
            self._publish(record, context, fresh_scan=True)
            self.pending = None
            return self.reactor.NEVER
        # A repeated cache record can precede the new tag. Retry without
        # reapplying it or restarting a Spoolman lookup.
        context, deadline, current_attempt, cleared = self.pending
        # Only an actual unknown response in this scan establishes that the
        # cache was empty; a timeout or another identical record does not.
        if (self.pending is request
                and message == "no recognized tag in reader cache"):
            cleared = True
        if (context != self._context() or current_attempt >= len(RETRY_DELAYS)
                or now + RETRY_DELAYS[current_attempt] >= deadline):
            if context == self._context():
                outcome = ("unchanged cached record" if record is not None
                           else message)
                logging.info("Side RFID scan ended: %s", outcome)
            if (not drain_only and self.notify_asserted
                    and message in ("no response",
                                    "read failed (see klippy.log)")):
                self.needs_drain = True
            self.pending = None
            return self.reactor.NEVER
        self.pending = (context, deadline, current_attempt + 1, cleared)
        return now + RETRY_DELAYS[current_attempt]

    def cmd_RFID_READER_READ(self, gcmd):
        context = self._context()
        if self.serial is None:
            message = "transport unavailable"
        elif self.read_fenced:
            message = "reader response scope fenced; verified recovery required"
        elif context is None:
            message = "reader unavailable during current printer activity"
        elif self.reading or self.pending is not None:
            message = "read already in progress"
        else:
            generation = self.generation
            self.reading = True
            try:
                message, record = self._query(
                    REQUEST_TIMEOUT, REQUEST_ATTEMPTS,
                    background=context[0] == "cfs")
                if message == "reader response scope fenced":
                    self.read_fenced = True
                    self.needs_drain = bool(self.notify_asserted)
                    self.pending = None
                elif (generation != self.generation or
                      context != self._context()):
                    message = "printer state changed"
                elif self.pending is None:
                    if (record is not None or
                            message == "no recognized tag in reader cache"):
                        self.needs_drain = False
                    if record is not None:
                        # Explicit reads may intentionally reapply a tag.
                        message = self._publish(record, context)
            finally:
                self.reading = False
                if self.pending is not None:
                    self.reactor.update_timer(self.timer, self.reactor.NOW)
        gcmd.respond_info("Side RFID reader: %s" % (message,))


def load_config(config):
    return ExternalRfidReader(config)

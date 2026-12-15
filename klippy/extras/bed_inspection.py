# Optional camera inspection during the bottom-referenced bed rise.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import math


class BedInspection:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.webhooks = self.printer.lookup_object("webhooks")
        self.enabled = config.getboolean("enabled", False)
        self.ready_timeout = config.getfloat("ready_timeout", 15., above=0.)
        self.active = False
        self.ready = False
        self.rising = False
        self.blocked = False
        self.reason = None
        self.gcode.register_command(
            "SET_BED_INSPECTION", self.cmd_SET_BED_INSPECTION)
        self.gcode.register_command(
            "RETRY_BED_INSPECTION", self.cmd_RETRY_BED_INSPECTION)
        for name, callback in (
            ("ready", self._handle_ready),
            ("debris", self._handle_debris),
            ("status", self._handle_status),
        ):
            self.webhooks.register_endpoint("print_watch/" + name, callback)

    def require_clear(self):
        if self.blocked:
            raise self.printer.command_error(
                self.reason or "Bed inspection blocked homing")

    def start_bed_rise(self):
        self.require_clear()
        if not self.enabled:
            return False
        if self.active:
            raise self.printer.command_error("Bed inspection already active")
        # The camera needs chamber illumination before the service starts
        # watching. Leave it on so the user can control it afterward.
        self.gcode.run_script_from_command("SET_PIN PIN=chamber_led VALUE=1")
        self.active = True
        self.ready = self.rising = False
        try:
            self.webhooks.call_remote_method("print_watch.bed_rise_start")
        except Exception:
            self.active = False
            raise
        return True

    def begin_monitored_rise(self, active):
        if not active:
            return
        deadline = self.reactor.monotonic() + self.ready_timeout
        while not self.ready:
            self.require_clear()
            if not self.active:
                raise self.printer.command_error("Bed inspection ended early")
            now = self.reactor.monotonic()
            if now >= deadline:
                raise self.printer.command_error(
                    "Bed inspection service did not become ready")
            self.reactor.pause(min(now + .05, deadline))
        self.require_clear()
        self.rising = True

    def finish_monitored_rise(self, active):
        if active:
            self.rising = False
            self.require_clear()

    def end_bed_rise(self, active):
        if not active or not self.active:
            return
        self.rising = False
        self.active = False
        self.ready = False
        try:
            self.webhooks.call_remote_method("print_watch.bed_rise_end")
        except Exception:
            logging.exception("bed_inspection: failed ending bed rise")

    def _handle_ready(self, request):
        if self.active:
            self.ready = True
        request.send({"accepted": self.active})

    def _handle_debris(self, request):
        if not self.active:
            request.send({"accepted": False})
            return
        confidence = request.get_float("confidence")
        if not math.isfinite(confidence) or not 0. <= confidence <= 1.:
            raise request.error("Invalid debris confidence")
        stop_requested = self.rising
        self._block("Bed debris detected; clear the bed and retry homing")
        request.send({"accepted": True, "stop_requested": stop_requested})

    def _block(self, reason):
        if self.blocked:
            return
        self.blocked = True
        self.reason = reason
        self.rising = False
        self.gcode.respond_info(reason)
        homing = self.printer.lookup_object("homing")
        if homing.active_hmove is not None:
            homing.request_homing_abort(
                reason, detail={"source": "bed_inspection"},
                keep_z_enabled=True)

    def _handle_status(self, request):
        request.send(self.get_status(self.reactor.monotonic()))

    def get_status(self, _eventtime):
        return {
            "enabled": self.enabled,
            "active": self.active,
            "ready": self.ready,
            "rising": self.rising,
            "blocked": self.blocked,
            "reason": self.reason,
        }

    def cmd_SET_BED_INSPECTION(self, gcmd):
        enabled = bool(gcmd.get_int("ENABLE", minval=0, maxval=1))
        if self.active:
            raise gcmd.error("Cannot change bed inspection during a scan")
        self.enabled = enabled
        gcmd.respond_info("Bed inspection %s" % (
            "enabled" if enabled else "disabled"))

    def cmd_RETRY_BED_INSPECTION(self, gcmd):
        if self.active:
            raise gcmd.error("Wait for bed inspection to end")
        if not self.blocked:
            raise gcmd.error("Bed inspection has no blocked homing to retry")
        self.blocked = False
        self.reason = None
        # G28 re-establishes the bottom switch before any upward bed rise.
        self.gcode.run_script_from_command("G28")


def load_config(config):
    return BedInspection(config)

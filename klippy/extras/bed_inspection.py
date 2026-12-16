# Optional camera inspection during the bottom-referenced bed rise.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging


class BedInspection:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.webhooks = self.printer.lookup_object("webhooks")
        self.active = False
        self.rising = False
        self.blocked = False
        self.reason = None
        self.gcode.register_command(
            "RETRY_BED_INSPECTION", self.cmd_RETRY_BED_INSPECTION)
        for name, callback in (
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
        if self.active:
            raise self.printer.command_error("Bed inspection already active")
        # The camera needs chamber illumination before the service starts
        # watching. Leave it on so the user can control it afterward.
        self.gcode.run_script_from_command("SET_PIN PIN=chamber_led VALUE=1")
        self.active = True
        self.rising = False
        try:
            self.webhooks.call_remote_method("print_watch.bed_rise_start")
        except Exception:
            # The inference service is optional. Homing continues when absent.
            logging.debug("bed_inspection: no bed-rise listener")
        return True

    def begin_monitored_rise(self, active):
        if active:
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
        try:
            self.webhooks.call_remote_method("print_watch.bed_rise_end")
        except Exception:
            logging.debug("bed_inspection: no bed-rise listener")

    def _handle_debris(self, request):
        if not self.active:
            request.send({"accepted": False})
            return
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
        self._show_debris_prompt()

    def _show_debris_prompt(self):
        # Standard Klipper action commands are forwarded by Moonraker and
        # displayed as a prompt by Fluidd and Mainsail.
        for action in (
            "prompt_begin Bed debris detected",
            "prompt_text Remove the object from the bed before"
            " retrying homing.",
            "prompt_button Retry homing|RETRY_BED_INSPECTION|primary",
            "prompt_show",
        ):
            self.gcode.respond_raw("// action:" + action)

    def _handle_status(self, request):
        request.send(self.get_status(self.reactor.monotonic()))

    def get_status(self, _eventtime):
        return {
            "active": self.active,
            "rising": self.rising,
            "blocked": self.blocked,
            "reason": self.reason,
        }

    def cmd_RETRY_BED_INSPECTION(self, gcmd):
        if self.active:
            raise gcmd.error("Wait for bed inspection to end")
        if not self.blocked:
            raise gcmd.error("Bed inspection has no blocked homing to retry")
        self.blocked = False
        self.reason = None
        self.gcode.respond_raw("// action:prompt_end")
        # G28 re-establishes the bottom switch before any upward bed rise.
        self.gcode.run_script_from_command("G28")


def load_config(config):
    return BedInspection(config)

# Camera monitoring for the bottom-referenced bed rise and active prints.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import math

from .print_watch_motion import PrintWatchMotion

NO_EXTRUSION_PARK_LIFT = 50.
MIN_SERVICE_CLEARANCE = 10.
POSITION_EPSILON = .01


class PrintWatch:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.webhooks = self.printer.lookup_object("webhooks")
        self.active = False
        self.rising = False
        self.manual_retry = False
        self.blocked = False
        self.reason = None
        self.print_active = False
        self.pause_requested = False
        self.pause_delivered = False
        self.failed_prompt_active = False
        self.no_extrusion_prompt_active = False
        self.no_extrusion_park_z = None
        self.no_extrusion_parking = False
        self.motion = PrintWatchMotion(self.printer)
        self.printer.add_object("print_watch_motion", self.motion)
        self.gcode.register_command(
            "RETRY_BED_INSPECTION", self.cmd_RETRY_BED_INSPECTION)
        self.gcode.register_command(
            "CANCEL_BED_INSPECTION", self.cmd_CANCEL_BED_INSPECTION)
        self.gcode.register_command(
            "PRINT_WATCH_START", self.cmd_PRINT_WATCH_START)
        self.gcode.register_command(
            "PRINT_WATCH_END", self.cmd_PRINT_WATCH_END)
        self.gcode.register_command(
            "PRINT_WATCH_SERVICE_MOVE", self.cmd_PRINT_WATCH_SERVICE_MOVE)
        self.gcode.register_command(
            "PRINT_WATCH_SERVICE_EXTRUDE", self.cmd_PRINT_WATCH_SERVICE_EXTRUDE)
        for name, callback in (
            ("debris", self._handle_debris),
            ("failed", self._handle_failed),
            ("no_extrusion", self._handle_no_extrusion),
            ("status", self._handle_status),
        ):
            self.webhooks.register_endpoint("print_watch/" + name, callback)
        for event in ("complete_printing", "cancelled_printing",
                      "error_printing", "reset"):
            self.printer.register_event_handler(
                "print_stats:" + event, self.end_print)
        self.printer.register_event_handler(
            "pause_resume:resumed", self._handle_resumed)
        self.printer.register_event_handler(
            "pause_resume:cancelled", self._handle_cancelled)

    def _notify(self, method):
        try:
            self.webhooks.call_remote_method("print_watch." + method)
        except Exception:
            # Monitoring is optional; its service must not block printer work.
            logging.debug("print_watch: no listener for %s", method)

    def cmd_PRINT_WATCH_START(self, gcmd):
        if self.print_active:
            return
        stats = self.printer.lookup_object("print_stats", None)
        if stats is None or stats.state != "printing":
            return
        self.motion.start()
        self.print_active = True
        self.pause_requested = False
        self.pause_delivered = False
        self._notify("print_start")

    def cmd_PRINT_WATCH_END(self, gcmd):
        self.end_print()

    def end_print(self, *_args):
        self.motion.stop()
        self._close_failed_prompt()
        if not self.print_active:
            return
        self.print_active = False
        self.pause_requested = False
        self.pause_delivered = False
        self._notify("print_end")

    def _handle_failed(self, request):
        self._request_pause(request, False)

    def _handle_no_extrusion(self, request):
        if not self._current_flow_event(
                request.get_int("print_session", None),
                request.get_int("tracking_epoch", None),
                request.get_int("telemetry_generation", None)):
            request.send({"accepted": False})
            return
        self._request_pause(request, True)

    def _current_flow_event(self, session, epoch, generation):
        box = self.printer.lookup_object("box", None)
        owner = box.tracking_owner if box is not None else None
        return (session == self.motion.session
                and self.motion.deposition_started
                and generation == self.motion.generation
                and owner is not None and epoch == owner.epoch
                and owner.slot == box.snapshot.loaded_slot
                and box.snapshot.filament_detected is True
                and box.snapshot.tracking and not box.operation_depth
                and not box.runout_active)

    def _request_pause(self, request, no_extrusion):
        stats = self.printer.lookup_object("print_stats", None)
        pause = self.printer.lookup_object("pause_resume", None)
        if (self.pause_requested and self.pause_delivered
                and pause is not None
                and not pause.pause_command_sent and not pause.is_paused):
            # The operator resumed; allow a later, separate failure report.
            self.pause_requested = False
        if (not self.print_active or self.pause_requested
                or stats is None or stats.state != "printing"
                or pause is None or pause.is_paused
                or pause.pause_command_sent or pause.cancel_request_pending):
            request.send({"accepted": False})
            return
        try:
            self.pause_requested = True
            self.pause_delivered = False
            session = self.motion.session
            epoch = request.get_int("tracking_epoch") if no_extrusion else None
            generation = (request.get_int("telemetry_generation")
                          if no_extrusion else None)
            self.reactor.register_async_callback(
                lambda eventtime: self._execute_pause(
                    eventtime, session, no_extrusion, epoch, generation))
        except Exception:
            self.pause_requested = False
            logging.exception("print_watch: unable to request print pause")
            request.send({"accepted": False})
            return
        detail = "suspected no extrusion" if no_extrusion else "a failed print"
        self.gcode.respond_info("Print watch detected %s; pausing" % detail)
        request.send({"accepted": True})

    def _execute_pause(self, _eventtime, session, no_extrusion,
                       epoch, generation):
        try:
            with self.gcode.get_mutex():
                pause = self.printer.lookup_object("pause_resume")
                stats = self.printer.lookup_object("print_stats")
                if session != self.motion.session:
                    return
                if (not self.print_active or pause.is_paused
                        or pause.pause_command_sent
                        or pause.cancel_request_pending
                        or stats.state != "printing"
                        or (no_extrusion and
                            not self._current_flow_event(session, epoch,
                                                         generation))):
                    self.pause_requested = False
                    return
                if no_extrusion:
                    self._pause_for_no_extrusion()
                else:
                    self.gcode.run_script_from_command("PAUSE")
                if not pause.cancel_request_pending:
                    self.pause_delivered = True
                    self._show_failed_prompt(no_extrusion)
        except Exception:
            logging.exception("print_watch: PAUSE failed")
            pause = self.printer.lookup_object("pause_resume")
            # PAUSE_BASE may already have captured the job before parking
            # failed. Keep its inspection prompt available in that case.
            self.pause_delivered = pause.is_paused
            self.pause_requested = pause.is_paused
            if pause.is_paused and not pause.cancel_request_pending:
                self._show_failed_prompt(no_extrusion)

    def _pause_for_no_extrusion(self):
        toolhead = self.printer.lookup_object("toolhead")
        gcode_move = self.printer.lookup_object("gcode_move")
        before = toolhead.get_status(self.reactor.monotonic())
        start_z = before["position"][2]
        start_gcode_z = gcode_move.get_status()["gcode_position"][2]
        lift = min(NO_EXTRUSION_PARK_LIFT, before["axis_maximum"][2] - start_z)
        self.no_extrusion_park_z = None
        self.no_extrusion_parking = True
        try:
            self.gcode.run_script_from_command(
                "PAUSE PARK_LIFT=%g" % NO_EXTRUSION_PARK_LIFT)
            toolhead.wait_moves()
            after = toolhead.get_status(self.reactor.monotonic())
            actual_lift = after["position"][2] - start_z
            end_gcode_z = gcode_move.get_status()["gcode_position"][2]
            if (before["homed_axes"] == after["homed_axes"] == "xyz"
                    and actual_lift >= MIN_SERVICE_CLEARANCE - POSITION_EPSILON
                    and abs(end_gcode_z - start_gcode_z - lift)
                    <= POSITION_EPSILON):
                self.no_extrusion_park_z = after["position"][2]
        finally:
            self.no_extrusion_parking = False

    def _has_service_clearance(self, toolhead_status):
        return (
            self.no_extrusion_park_z is not None
            and toolhead_status["homed_axes"] == "xyz"
            and (toolhead_status["position"][2] + POSITION_EPSILON
                 >= self.no_extrusion_park_z)
        )

    def _paused_service_ready(self, eventtime):
        pause = self.printer.lookup_object("pause_resume", None)
        if (not pause or not pause.is_paused or pause.cancel_request_pending
                or self.blocked or self.failed_prompt_active
                or self.no_extrusion_prompt_active
                or self.no_extrusion_parking):
            return False
        box = self.printer.lookup_object("box", None)
        if (not box or not box.drivers_ready
                or box.operation_depth
                or self.printer.lookup_object("print_stats").state != "paused"):
            return False
        engine = box.change_engine
        if engine.running_operation() is not None:
            return False
        if engine.resume_recovery or engine.pending:
            # Only a parked change waiting for the operator may be jogged.
            # A failed change, preflight or active service still owns motion.
            prompt = engine.filament_prompt_open
            if not (not box.drivers and engine.pending
                    and engine.resume_recovery
                    and engine.pending.last_step == "attendance"
                    and engine.pending.target == box.external_slot
                    and engine.resume_recovery.automatic
                    and prompt and not prompt["start"]
                    and prompt["kind"] in ("insert", "change")
                    and engine.operation
                    and engine.operation.state == "waiting"):
                return False
        move = self.printer.lookup_object("gcode_move")
        saved = move.saved_states.get("PAUSE_STATE")
        toolhead = self.printer.lookup_object("toolhead")
        end, now, empty = toolhead.check_busy(eventtime)
        return bool(saved and empty and end <= now
                    and toolhead.get_status(eventtime)["homed_axes"] == "xyz"
                    and move.last_position[2] - saved["last_position"][2]
                    >= MIN_SERVICE_CLEARANCE - POSITION_EPSILON)

    def _external_pause_ready(self, eventtime):
        # Retain the old external-only status for older touchscreen packages.
        box = self.printer.lookup_object("box", None)
        return bool(self._paused_service_ready(eventtime)
                    and box and not box.drivers)

    def _service_toolhead(self, gcmd, xy=False):
        pause = self.printer.lookup_object("pause_resume")
        toolhead = self.printer.lookup_object("toolhead")
        state = toolhead.get_status(self.reactor.monotonic())
        if xy and self._paused_service_ready(self.reactor.monotonic()):
            return toolhead, state
        if (not self.no_extrusion_prompt_active or not pause.is_paused
                or pause.cancel_request_pending
                or not self._has_service_clearance(state) or self.blocked):
            raise gcmd.error("Paused service motion is unavailable")
        box = self.printer.lookup_object("box", None)
        if box is not None and box.operation_depth:
            raise gcmd.error("Wait for the filament change to finish")
        return toolhead, state

    def cmd_PRINT_WATCH_SERVICE_MOVE(self, gcmd):
        toolhead, state = self._service_toolhead(gcmd, xy=True)
        axis = gcmd.get("AXIS", "").upper()
        if axis not in ("X", "Y"):
            raise gcmd.error(
                "Only X and Y can move during paused service")
        value = gcmd.get_float("POSITION")
        speed = gcmd.get_float("SPEED", above=0., maxval=50.)
        if not math.isfinite(value) or not math.isfinite(speed):
            raise gcmd.error("Invalid service move")
        index = "XY".index(axis)
        gcode_move = self.printer.lookup_object("gcode_move")
        gcode_pos = gcode_move.get_status()["gcode_position"]
        target = state["position"][index] + value - gcode_pos[index]
        if not (state["axis_minimum"][index] <= target
                <= state["axis_maximum"][index]):
            raise gcmd.error("Position is outside configured travel")
        point = [None, None]
        point[index] = target
        # Use the XY safety corridor without applying mesh Z compensation.
        zone = self.printer.lookup_object("extended_zone_transform")
        zone.manual_move(point, speed)
        toolhead.wait_moves()

    def cmd_PRINT_WATCH_SERVICE_EXTRUDE(self, gcmd):
        toolhead, state = self._service_toolhead(gcmd, xy=True)
        length = gcmd.get_float("LENGTH", minval=-100., maxval=100.)
        speed = gcmd.get_float("SPEED", above=0., maxval=5.)
        if not length or not math.isfinite(length) or not math.isfinite(speed):
            raise gcmd.error("Invalid service extrusion")
        toolhead.manual_move([None, None, None, state["position"][3] + length],
                             speed)
        toolhead.wait_moves()
        box = self.printer.lookup_object("box", None)
        if box is not None:
            box.change_engine.pause_service_needs_clean = True

    def _show_failed_prompt(self, no_extrusion=False):
        if self.failed_prompt_active or self.no_extrusion_prompt_active:
            return
        self.no_extrusion_prompt_active = no_extrusion
        self.failed_prompt_active = not no_extrusion
        title = ("Filament may not be extruding" if no_extrusion
                 else "Print needs attention")
        detail = ("Oh-oh… It looks like filament isn't extruding as expected. "
                  "Check whether the nozzle or extruder is blocked."
                  if no_extrusion else
                  "Something appears to have gone wrong with the print. "
                  "Check it before continuing.")
        for action in (
            "prompt_begin " + title,
            "prompt_text " + detail,
            "prompt_button Continue print|RESUME|primary",
            "prompt_button Cancel print|CANCEL_PRINT|error",
            "prompt_show",
        ):
            self.gcode.respond_raw("// action:" + action)

    def _close_failed_prompt(self, *_args):
        if not (self.failed_prompt_active or self.no_extrusion_prompt_active):
            return
        self.failed_prompt_active = self.no_extrusion_prompt_active = False
        self.no_extrusion_park_z = None
        self.gcode.respond_raw("// action:prompt_end")

    def _handle_cancelled(self):
        self._close_failed_prompt()
        if self.blocked:
            self.printer.lookup_object("homing").discard_debris_park()
            # Dismiss the previous job's controls, not the homing interlock.
            self.gcode.respond_raw("// action:prompt_end")

    def _handle_resumed(self):
        self._close_failed_prompt()
        self.pause_requested = False
        self.pause_delivered = False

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
        self._notify("bed_rise_start")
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
        self._notify("bed_rise_end")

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
        sd = self.printer.lookup_object("virtual_sdcard", None)
        startup = sd is not None and sd.is_dispatching_print_start()
        actions = ["prompt_begin Bed debris detected"]
        if startup:
            actions.extend([
                "prompt_text Clear the bed. Retrying homing will restart "
                "setup and continue this print.",
                "prompt_button Retry and continue|RETRY_BED_INSPECTION|primary",
                "prompt_button Cancel print|CANCEL_PRINT|error",
            ])
        else:
            actions.extend([
                "prompt_text Remove the object from the bed before "
                "retrying homing.",
                "prompt_button Retry homing|RETRY_BED_INSPECTION|primary",
                "prompt_button Cancel homing|CANCEL_BED_INSPECTION|error",
            ])
        for action in actions + ["prompt_show"]:
            self.gcode.respond_raw("// action:" + action)

    def _handle_status(self, request):
        request.send(self.get_status(self.reactor.monotonic()))

    def get_status(self, eventtime):
        sd = self.printer.lookup_object("virtual_sdcard", None)
        service_ready = False
        if (self.no_extrusion_prompt_active
                and self.no_extrusion_park_z is not None):
            toolhead = self.printer.lookup_object("toolhead")
            service_ready = self._has_service_clearance(
                toolhead.get_status(eventtime))
        return {
            "startup_retry_pending": bool(
                self.blocked and sd is not None
                and sd.bed_inspection_retry_pending),
            "active": self.active,
            "rising": self.rising,
            "blocked": self.blocked,
            "reason": self.reason,
            "print_active": self.print_active,
            "pause_requested": self.pause_requested,
            "failed_prompt_active": self.failed_prompt_active,
            "no_extrusion_prompt_active": self.no_extrusion_prompt_active,
            "external_pause_ready": self._external_pause_ready(eventtime),
            "paused_service_ready": self._paused_service_ready(eventtime),
            "no_extrusion_service_ready": service_ready,
            "no_extrusion_parking": self.no_extrusion_parking,
        }

    def cmd_CANCEL_BED_INSPECTION(self, gcmd):
        if self.active:
            raise gcmd.error("Wait for bed inspection to end")
        sd = self.printer.lookup_object("virtual_sdcard", None)
        if sd is not None and sd.bed_inspection_retry_pending:
            raise gcmd.error(
                "Cancel the print before cancelling bed inspection")
        if not self.blocked:
            return
        self.printer.lookup_object("homing").discard_debris_park()
        self.blocked = False
        self.reason = None
        self.gcode.respond_raw("// action:prompt_end")

    def cmd_RETRY_BED_INSPECTION(self, gcmd):
        if self.active:
            raise gcmd.error("Wait for bed inspection to end")
        if not self.blocked:
            raise gcmd.error("Bed inspection has no blocked homing to retry")
        sd = self.printer.lookup_object("virtual_sdcard", None)
        if sd is not None and sd.bed_inspection_retry_pending:
            sd.retry_bed_inspection()
            self.blocked = False
            self.reason = None
            self.gcode.respond_raw("// action:prompt_end")
            return
        self.blocked = False
        self.reason = None
        self.gcode.respond_raw("// action:prompt_end")
        # G28 re-establishes the bottom switch before any upward bed rise.
        self.manual_retry = True
        try:
            self.gcode.run_script_from_command("G28")
        finally:
            self.manual_retry = False

    def is_retrying(self):
        sd = self.printer.lookup_object("virtual_sdcard", None)
        return self.manual_retry or bool(sd is not None
                                         and sd.retrying_bed_inspection
                                         and sd.is_dispatching_print_start())


def load_config(config):
    return PrintWatch(config)

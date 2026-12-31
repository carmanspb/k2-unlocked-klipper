# Pause/Resume functionality with position capture/restore
#
# Copyright (C) 2019  Eric Callahan <arksine.code@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import logging
import math


MIN_SERVICE_CLEARANCE = 10.


class PauseResume:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.recover_velocity = config.getfloat('recover_velocity', 50.)
        self.v_sd = None
        self.is_paused = False
        self.sd_paused = False
        self.pause_command_sent = False
        self.cancel_request_pending = False
        self._service_reference = None
        for event in ("homing:home_rails_begin", "homing:homing_move_begin",
                      "toolhead:set_position", "stepper_enable:motor_off",
                      "pause_resume:cancel_requested", "klippy:shutdown"):
            self.printer.register_event_handler(event,
                                                self._clear_service_reference)
        self.printer.register_event_handler("klippy:ready", self._track_motors)
        self.printer.register_event_handler("klippy:connect",
                                            self.handle_connect)
        self.gcode.register_command("PAUSE", self.cmd_PAUSE,
                                    desc=self.cmd_PAUSE_help)
        self.gcode.register_command("RESUME", self.cmd_RESUME,
                                    desc=self.cmd_RESUME_help)
        self.gcode.register_command("CLEAR_PAUSE", self.cmd_CLEAR_PAUSE,
                                    desc=self.cmd_CLEAR_PAUSE_help)
        self.gcode.register_command("CANCEL_PRINT", self.cmd_CANCEL_PRINT,
                                    desc=self.cmd_CANCEL_PRINT_help)
        self.gcode.register_command("ENSURE_PAUSE_SERVICE_CLEARANCE",
                                    self.cmd_ENSURE_PAUSE_SERVICE_CLEARANCE,
                                    desc=self.cmd_ENSURE_PAUSE_SERVICE_CLEARANCE_help)
        webhooks = self.printer.lookup_object('webhooks')
        webhooks.register_endpoint("pause_resume/cancel",
                                   self._handle_cancel_request)
        webhooks.register_endpoint("pause_resume/pause",
                                   self._handle_pause_request)
        webhooks.register_endpoint("pause_resume/resume",
                                   self._handle_resume_request)
    def handle_connect(self):
        self.v_sd = self.printer.lookup_object('virtual_sdcard', None)
    def _clear_service_reference(self, *args):
        self._service_reference = None

    def _track_motors(self):
        enables = self.printer.lookup_object("stepper_enable", None)
        if enables is None:
            return
        for name in enables.get_steppers():
            if name.startswith(("stepper_x", "stepper_y", "stepper_z")):
                enables.lookup_enable(name).register_state_callback(
                    self._service_motor_changed)

    def _service_motor_changed(self, print_time, enabled):
        if not enabled:
            self._clear_service_reference()

    def _capture_service_reference(self):
        self._clear_service_reference()
        move = self.printer.lookup_object("gcode_move", None)
        head = self.printer.lookup_object("toolhead", None)
        if move is None or head is None:
            return
        saved = move.saved_states.get("PAUSE_STATE")
        state = head.get_status(self.printer.get_reactor().monotonic())
        if (saved is not None and isinstance(state, dict)
                and state.get("homed_axes") == "xyz"
                and math.isfinite(state["position"][2])):
            # SAVE_GCODE_STATE records mesh-transformed G-code coordinates.
            # Also retain physical Z for subsequent machine-space service jogs.
            self._service_reference = (saved, state["position"][2])

    def has_service_clearance(self, head, minimum):
        reference = self._service_reference
        if reference is None or head.get("homed_axes") != "xyz":
            return False
        move = self.printer.lookup_object("gcode_move")
        if move.saved_states.get("PAUSE_STATE") is not reference[0]:
            return False
        z = head["position"][2]
        return math.isfinite(z) and z - reference[1] >= minimum

    cmd_ENSURE_PAUSE_SERVICE_CLEARANCE_help = (
        "Complete physical clearance after parking a paused print")
    def cmd_ENSURE_PAUSE_SERVICE_CLEARANCE(self, gcmd):
        # Mesh and thermal transforms can consume part of the G-code lift
        # during parking. Correct only the shortfall in machine space.
        if not self.is_paused or self.cancel_request_pending:
            return
        reference = self._service_reference
        if reference is None:
            return
        head = self.printer.lookup_object("toolhead")
        status = head.get_status(self.printer.get_reactor().monotonic())
        if (status["homed_axes"] != "xyz"
                or self.printer.lookup_object("gcode_move").saved_states.get(
                    "PAUSE_STATE") is not reference[0]):
            return
        z = status["position"][2]
        target = reference[1] + MIN_SERVICE_CLEARANCE
        if (not math.isfinite(z) or not math.isfinite(target)
                or target > status["axis_maximum"][2] or target <= z):
            return
        speed = gcmd.get_float("SPEED", above=0.)
        head.manual_move([None, None, target], speed)
        head.wait_moves()

    def _handle_cancel_request(self, web_request):
        if self.cancel_request_pending:
            return
        self.cancel_request_pending = True
        try:
            # Interrupt waits and stop SD dispatch, but let the usual
            # serialized CANCEL_PRINT command own file/print cleanup.
            self.printer.send_event("pause_resume:cancel_requested")
            while True:
                with self.gcode.get_mutex():
                    if self.v_sd is not None:
                        # Let any in-flight read settle before file cleanup.
                        self.v_sd.do_pause()
                    if (self.v_sd is None
                            or not self.v_sd.file_error_pending):
                        self.gcode.run_script_from_command("CANCEL_PRINT")
                        return
                # Storage error cleanup needs this same mutex. Let the
                # worker publish the error, then execute the user's cancel.
                reactor = self.printer.get_reactor()
                while self.v_sd.file_error_pending:
                    reactor.pause(reactor.monotonic() + .001)
        finally:
            self.cancel_request_pending = False
    def _run_pause_resume_request(self, script):
        if self.cancel_request_pending:
            return
        stats = self.printer.lookup_object("print_stats", None)
        started = stats.print_start_time if stats is not None else None
        with self.gcode.get_mutex():
            if (self.cancel_request_pending
                    or (stats is not None
                        and stats.print_start_time != started)):
                return
            self.gcode.run_script_from_command(script)
    def _handle_pause_request(self, web_request):
        self._run_pause_resume_request("PAUSE")
    def _handle_resume_request(self, web_request):
        self._run_pause_resume_request("RESUME")
    def get_status(self, eventtime):
        return {
            'is_paused': self.is_paused
        }
    def is_sd_active(self):
        return self.v_sd is not None and self.v_sd.is_active()
    def send_pause_command(self):
        # This sends the appropriate pause command from an event.  Note
        # the difference between pause_command_sent and is_paused, the
        # module isn't officially paused until the PAUSE gcode executes.
        if self.pause_command_sent or self.cancel_request_pending:
            return
        # Reserve the pause before do_pause() yields to another callback.
        self.pause_command_sent = True
        try:
            if self.is_sd_active():
                self.sd_paused = True
                self.v_sd.do_pause()
            else:
                self.sd_paused = False
                self.gcode.respond_info("action:paused")
        except Exception:
            self.pause_command_sent = False
            self.sd_paused = False
            raise
    def request_fault_pause(self, script="PAUSE", after_pause=None):
        # Sensor/CFS callbacks can run while a command holds the G-code
        # mutex. Stop SD work immediately, then deliver the pause only
        # if the same print is still active when the mutex becomes free.
        stats = self.printer.lookup_object("print_stats", None)
        if (stats is None or stats.print_start_time is None
                or self.is_paused or self.pause_command_sent):
            return False
        started = stats.print_start_time

        def same_print():
            return (not self.cancel_request_pending
                    and not self.printer.is_shutdown()
                    and stats.print_start_time == started
                    and stats.state in ("printing", "paused"))

        if not same_print():
            return False
        self.send_pause_command()
        if not same_print() or not self.pause_command_sent:
            return False

        def pause_when_ready(eventtime):
            with self.gcode.get_mutex():
                if not same_print() or not self.pause_command_sent:
                    return
                try:
                    if not self.is_paused or script != "PAUSE":
                        self.gcode.run_script_from_command(script)
                    if (after_pause is not None and same_print()
                            and self.is_paused):
                        after_pause()
                except self.gcode.error:
                    # The SD worker is already gated. Do not turn an
                    # ordinary command error in deferred work into an
                    # unhandled reactor exception.
                    logging.exception("Unable to complete deferred pause")

        self.printer.get_reactor().register_async_callback(pause_when_ready)
        return True
    cmd_PAUSE_help = ("Pauses the current print")
    def cmd_PAUSE(self, gcmd):
        if self.is_paused:
            gcmd.respond_info("Print already paused")
            return
        self.send_pause_command()
        self.gcode.run_script_from_command("SAVE_GCODE_STATE NAME=PAUSE_STATE")
        self._capture_service_reference()
        self.is_paused = True
    def send_resume_command(self):
        if self.sd_paused:
            # Printing from virtual sd, run pause command
            self.v_sd.do_resume()
            self.sd_paused = False
        else:
            self.gcode.respond_info("action:resumed")
        self.pause_command_sent = False
    cmd_RESUME_help = ("Resumes the print from a pause")
    def cmd_RESUME(self, gcmd):
        if self.v_sd is not None:
            self.v_sd.require_no_cancel()
            self.v_sd.require_no_bed_inspection_retry()
        if not self.is_paused:
            gcmd.respond_info("Print is not paused, resume aborted")
            return
        velocity = gcmd.get_float('VELOCITY', self.recover_velocity)
        self._clear_service_reference()
        self.gcode.run_script_from_command(
            "RESTORE_GCODE_STATE NAME=PAUSE_STATE MOVE=1 MOVE_SPEED=%.4f"
            % (velocity))
        watch = self.printer.lookup_object("print_watch", None)
        if watch is not None and watch.no_extrusion_prompt_active:
            # The CFS has already returned XY at clearance height. Finish
            # restoring Z before the file can send its first resumed move.
            self.printer.lookup_object("toolhead").wait_moves()
            if self.printer.is_shutdown():
                raise gcmd.error(
                    "The printer stopped before returning to the print")
        if self.v_sd is not None:
            self.v_sd.require_no_cancel()
        self.send_resume_command()
        self.is_paused = False
        self.printer.send_event("pause_resume:resumed")
    cmd_CLEAR_PAUSE_help = (
        "Clears the current paused state without resuming the print")
    def cmd_CLEAR_PAUSE(self, gcmd):
        self.is_paused = self.pause_command_sent = False
        self._clear_service_reference()
    cmd_CANCEL_PRINT_help = ("Cancel the current print")
    def cmd_CANCEL_PRINT(self, gcmd):
        if (self.is_sd_active() or self.sd_paused
                or (self.v_sd is not None
                    and (self.v_sd.bed_inspection_retry_pending
                         or self.v_sd.has_work_to_cancel()))):
            self.v_sd.do_cancel()
        else:
            gcmd.respond_info("action:cancel")
        self.sd_paused = False
        self.cmd_CLEAR_PAUSE(gcmd)
        self.printer.send_event("pause_resume:cancelled")

def load_config(config):
    return PauseResume(config)

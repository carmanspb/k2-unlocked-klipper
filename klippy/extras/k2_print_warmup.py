# Bed-only soak and bed-assisted chamber warmup.
#
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.

import math
from contextlib import ExitStack, contextmanager, nullcontext

from gcode import PrintCancelled
from .k2_homing_sequence import bed_drop_speed
from .heaters import BED_PID_SETTLE_DELTA
from .display_status import Activity, activity, temperature_message

class ChamberAssist:
    def __init__(self, config):
        if config.get_name() != "k2_print_warmup chamber_assist":
            raise config.error("Expected [k2_print_warmup chamber_assist]")
        self.bed_temp = config.getfloat("bed_temperature", above=0.)
        self.timeout = config.getfloat("timeout", above=0.)


class PrintWarmup:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.threshold = config.getfloat("high_temperature", 70., above=0.)
        self.soak = config.getfloat("soak_seconds", None, minval=0.)
        self.hot_soak = config.getfloat("high_soak_seconds", 300., minval=0.)
        self.max_chamber_target = config.getfloat(
            "max_chamber_target", 60., minval=0.)
        self.active_chamber_heat_threshold = config.getfloat(
            "active_chamber_heat_threshold", 40., minval=0.)
        config.getfloat("idle_chamber_exhaust_target", 35., minval=0.)
        config.getfloat("chamber_exhaust_headroom", 2., minval=0.)
        self.gcode = self.printer.lookup_object("gcode")
        self.gcode.register_command(
            "PRINT_WARMUP", self.cmd_PRINT_WARMUP,
            desc="Heat the bed for printing and soak or assist chamber heating")
        self.gcode.register_command(
            "WAIT_FOR_CHAMBER", self.cmd_WAIT_FOR_CHAMBER,
            desc="Wait for the active chamber target with the model timeout")
    def _cancel_requested(self):
        pause = self.printer.lookup_object("pause_resume", None)
        sd = self.printer.lookup_object("virtual_sdcard", None)
        # Only interrupt the actual SD-driven print warmup. A user-defined
        # CANCEL_PRINT macro may itself use these commands for cleanup.
        return (pause is not None and pause.cancel_request_pending
                and sd is not None and sd.is_dispatching_print_warmup())

    def _check_cancel(self):
        if self._cancel_requested():
            raise PrintCancelled("Print warmup cancelled")

    def _wait(self, gcmd, timeout, ready, error):
        now = self.reactor.monotonic()
        deadline = now + timeout
        while True:
            if self.printer.is_shutdown():
                raise gcmd.error("Printer shut down during warmup")
            self._check_cancel()
            if ready(now):
                return
            if now >= deadline:
                raise gcmd.error(error)
            now = self.reactor.pause(min(now + .25, deadline))

    @contextmanager
    def _side_fan_during_heat(self):
        auxiliary = self.printer.lookup_object(
            "fan_generic auxiliary_fan", None)
        try:
            if auxiliary is not None:
                auxiliary.fan.set_speed_from_command(1.)
            yield
        finally:
            if auxiliary is not None:
                auxiliary.fan.set_speed_from_command(0.)

    def cmd_WAIT_FOR_CHAMBER(self, gcmd):
        target = gcmd.get_float("TARGET", minval=0.,
                                maxval=self.max_chamber_target)
        assist = self.printer.lookup_object("k2_print_warmup chamber_assist")
        chamber = self.printer.lookup_object("heaters").lookup_heater(
            "chamber_heater")
        self._check_cancel()

        def ready(now):
            temperature, setpoint = chamber.get_temp(now)
            if setpoint < target:
                raise gcmd.error("Chamber heater target changed while waiting")
            return temperature >= target

        with activity(self.printer, 'heating_chamber'), \
                self._side_fan_during_heat():
            self._wait(gcmd, assist.timeout, ready,
                       "Chamber did not reach its target before "
                       "warmup timed out")

    def cmd_PRINT_WARMUP(self, gcmd):
        bed_target = gcmd.get_float("BED_TEMP", minval=0.)
        chamber_target = gcmd.get_float("CHAMBER_TEMP", 0., minval=0.,
                                        maxval=self.max_chamber_target)
        park_bed = gcmd.get_int("PARK_BED", 0, minval=0, maxval=1)
        self.warmup(gcmd, bed_target, chamber_target, park_bed)

    def initial_bed_temperature(self, gcmd, initial=None):
        bed = self.printer.lookup_object("heaters").lookup_heater("heater_bed")
        if initial is None:
            initial = bed.get_temp(self.reactor.monotonic())[0]
        if not math.isfinite(initial) or not -273.15 < initial <= bed.max_temp:
            raise gcmd.error("Invalid initial bed temperature")
        return initial

    def _bed_soak_duration(self, target, initial, chamber_heated):
        if not target or chamber_heated:
            return 0.
        if target > self.threshold:
            return self.hot_soak
        if self.soak is not None:
            return self.soak
        gap = target - initial
        if gap < 3.:
            return 0.
        if gap <= 15.:
            return 60. + (gap - 3.) * 5.
        return 150.

    def warmup(self, gcmd, bed_target, chamber_target, park_bed, prepare=None,
               *, initial_bed_temp=None):
        if not math.isfinite(bed_target) or not math.isfinite(chamber_target):
            raise gcmd.error("Print warmup requires finite temperatures")
        heaters = self.printer.lookup_object("heaters")
        bed = heaters.lookup_heater("heater_bed")
        if bed_target > bed.max_temp:
            raise gcmd.error("Print bed temperature exceeds the heater limit")
        initial_bed_temp = self.initial_bed_temperature(gcmd, initial_bed_temp)
        chamber_assist = None
        if chamber_target > self.active_chamber_heat_threshold:
            chamber_assist = self.printer.lookup_object(
                "k2_print_warmup chamber_assist", None)
            if chamber_assist is None:
                raise gcmd.error("Active chamber warmup is not configured")
            if chamber_assist.bed_temp > bed.max_temp:
                raise gcmd.error(
                    "Chamber-assist bed temperature exceeds the heater limit")
            if park_bed:
                toolhead = self.printer.lookup_object("toolhead")
                homed = toolhead.get_status(
                    self.reactor.monotonic())["homed_axes"]
                if "z" not in homed:
                    raise gcmd.error("Home Z before parking the bed for warmup")
        try:
            self._check_cancel()
            self.gcode.run_script_from_command("M141 S%.3f" % chamber_target)
            if chamber_assist is not None and self._heat_chamber(
                    gcmd, bed, bed_target, chamber_target, chamber_assist,
                    park_bed, prepare):
                return
            self._settle_bed(gcmd, bed, bed_target, False, prepare,
                             initial_bed_temp=initial_bed_temp)
        except self.printer.command_error:
            heaters.turn_off_all_heaters()
            raise

    def _park_bed_for_chamber(self):
        toolhead = self.printer.lookup_object("toolhead")
        toolhead.wait_moves()
        maximum = toolhead.get_kinematics().rails[2].get_range()[1]
        middle = maximum / 2.
        if toolhead.get_position()[2] < middle:
            toolhead.manual_move(
                [None, None, middle], bed_drop_speed(self.printer))
            toolhead.wait_moves()

    def _heat_chamber(self, gcmd, bed, bed_target, chamber_target, assist,
                      park_bed, prepare):
        chamber = self.printer.lookup_object("heaters").lookup_heater(
            "chamber_heater")
        if chamber.get_temp(self.reactor.monotonic())[0] >= chamber_target:
            return False
        gcmd.respond_info(
            "Warming the chamber to %g C with help from the bed heater."
            % chamber_target)
        with ExitStack() as stack:
            stack.enter_context(self._side_fan_during_heat())
            if park_bed:
                self._park_bed_for_chamber()
            bed.set_temp(max(bed_target, assist.bed_temp))
            deadline = self.reactor.monotonic() + assist.timeout

            def finish():
                now = self.reactor.monotonic()
                waiting = nullcontext()
                if chamber.get_temp(now)[0] < chamber_target:
                    waiting = activity(self.printer, 'chamber_assist')
                with waiting:
                    self._wait(
                        gcmd, deadline - now,
                        lambda now: chamber.get_temp(now)[0] >= chamber_target,
                        "Chamber did not reach its target "
                        "before warmup timed out")
                stack.close()
                self._settle_bed(gcmd, bed, bed_target, True)

            if prepare is None:
                finish()
            else:
                prepare(finish)
        return True

    def _settle_bed(self, gcmd, bed, target, chamber_heated, prepare=None,
                    *, initial_bed_temp=None):
        bed.set_temp(target)
        if not target:
            if prepare is not None:
                def finish():
                    self._wait(gcmd, 0., lambda now: True, "")
                prepare(finish)
            return
        duration = self._bed_soak_duration(target, initial_bed_temp,
                                           chamber_heated)
        gcmd.respond_info("Waiting for the bed to settle at %g C." % target)
        measured, _ = bed.get_temp(self.reactor.monotonic())
        wait_phase = 'stabilizing_bed'
        if measured > target + BED_PID_SETTLE_DELTA:
            wait_phase = 'cooling_bed'
        elif measured < target - BED_PID_SETTLE_DELTA:
            wait_phase = 'heating_bed'
        stable_since = None
        setpoint_changed = False
        deadline = self.reactor.monotonic() + 1800. + duration
        # Track settling during nozzle preparation without publishing a wait
        # that would reappear every time a nested cleaning operation finishes.
        current = Activity(wait_phase)

        def ready(now):
            nonlocal stable_since
            measured, setpoint = bed.get_temp(now)
            if setpoint != target:
                raise gcmd.error("Bed setpoint changed during print warmup")
            if abs(measured - target) > BED_PID_SETTLE_DELTA:
                phase = 'cooling_bed' if measured > target else 'heating_bed'
                current.set(phase, message=temperature_message(phase, target))
                stable_since = None
                return False
            if stable_since is None:
                # Use PID settling to start the soak. Once started, the
                # temperature band allows normal fluctuations.
                if bed.check_busy(now):
                    current.set('stabilizing_bed')
                    return False
                stable_since = now
                if duration:
                    current.set('soaking_bed', duration)
                    gcmd.respond_info(current.status['message'])
            remaining = duration - (now - stable_since)
            # Update the live activity only once per whole remaining second.
            # Starting (or restarting) the soak is the only console message.
            seconds = math.ceil(remaining)
            if 0 < seconds < current.status['duration']:
                current.set('soaking_bed', seconds, remaining=True)
            return remaining <= 0.

        timer = None

        def finish():
            nonlocal current
            if timer is not None:
                self.reactor.update_timer(timer, self.reactor.NEVER)
            if setpoint_changed:
                raise gcmd.error("Bed setpoint changed during print warmup")
            now = self.reactor.monotonic()
            waiting = nullcontext(current)
            if not ready(now):
                waiting = activity(self.printer, current.status['phase'],
                                   current.status['message'])
            with waiting as visible:
                visible.status = current.status
                current = visible
                self._wait(gcmd, deadline - now, ready,
                           "Bed did not settle at print temperature "
                           "before timeout")

        def sample(now):
            nonlocal setpoint_changed
            if self._cancel_requested() or self.printer.is_shutdown():
                return self.reactor.NEVER
            if bed.get_temp(now)[1] != target:
                setpoint_changed = True
                return self.reactor.NEVER
            # Keep sampling even after the soak completes until the nozzle
            # is ready, so a temperature drop still resets the soak.
            ready(now)
            return now + .25

        if prepare is None:
            finish()
            return
        timer = self.reactor.register_timer(sample, self.reactor.NOW)
        try:
            prepare(finish)
        finally:
            self.reactor.unregister_timer(timer)


def load_config(config):
    return PrintWarmup(config)


def load_config_prefix(config):
    return ChamberAssist(config)

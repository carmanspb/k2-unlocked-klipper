# Machine-coordinate homing sequence for K2 Pro and K2 Plus.
#
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.

from contextlib import ExitStack
import logging
import math
import gcode
from .display_status import activity


DEFAULT_CLEARANCE = 5.
DEFAULT_PROBE_MAX_TEMPERATURE = 150.


def require_z_homing_allowed(printer, gcmd):
    pause = printer.lookup_object("pause_resume", None)
    if pause is not None and pause.is_paused:
        raise gcmd.error("Cannot home Z while a print is paused")


class K2Homing:
    def __init__(self, config):
        self.printer = config.get_printer()
        for section in ("homing_override", "safe_z_home"):
            if config.has_section(section):
                raise config.error(
                    "[k2_homing_sequence] replaces [%s]" % section)
        if config.getsection("printer").get("kinematics") != "corexy":
            raise config.error(
                "[k2_homing_sequence] requires CoreXY kinematics")
        self.clearance = config.getfloat(
            "clearance", DEFAULT_CLEARANCE, above=0.)
        self.rise_center_z = config.getfloat(
            "rise_center_z", 30., above=0.)
        self.xy_backoff = config.getfloat("xy_backoff", 10., above=0.)
        self.xy_service_speed = config.getfloat(
            "xy_service_speed", 60., above=0.)
        self.z_service_speed = config.getfloat("z_service_speed", 5., above=0.)
        self.xy_backoff_accel = config.getfloat(
            "xy_backoff_accel", 500., above=0.)
        self.probe_max_temperature = config.getfloat(
            "probe_max_temperature", DEFAULT_PROBE_MAX_TEMPERATURE, above=0.)
        self.reactor = self.printer.get_reactor()
        self.homing = self.printer.load_object(config, "homing")
        self.printer.load_object(config, "print_watch")
        self.gcode = self.printer.lookup_object("gcode")
        self.gcode.register_command("G28", None)
        self.gcode.register_command("G28", self.cmd_G28)
        self.gcode.register_command("HOME_FOR_PRINT", self.cmd_HOME_FOR_PRINT,
                                    desc=self.cmd_HOME_FOR_PRINT_help)

    def cmd_G28(self, gcmd):
        self._home(gcmd)

    cmd_HOME_FOR_PRINT_help = "Home missing axes while cooling for Z contact"

    def cmd_HOME_FOR_PRINT(self, gcmd):
        require_z_homing_allowed(self.printer, gcmd)
        self.gcode.run_script_from_command("M104 S0")
        self._home(gcmd, cool_nozzle=True)
        # Already-homed printers still need to cool before PREPARE_PRINT_Z.
        self._wait_for_probe_temperature()

    def _wait_for_probe_temperature(self):
        self.gcode.run_script_from_command(
            "TEMPERATURE_WAIT SENSOR=extruder MAXIMUM=%g "
            "ACTIVITY=cooling_nozzle_to_probe" % self.probe_max_temperature)

    def _home(self, gcmd, cool_nozzle=False):
        toolhead = self.printer.lookup_object("toolhead")
        probe = self.printer.lookup_object("prtouch")
        zone = self.printer.lookup_object("extended_zone_transform")
        inspection = self.printer.lookup_object("print_watch", None)
        if inspection is not None:
            try:
                inspection.require_clear()
            except self.printer.command_error as error:
                inspection._show_debris_prompt()
                raise self._bed_inspection_error(error) from error
        standby = not cool_nozzle and self._standby()
        homed = toolhead.get_status(self.reactor.monotonic())["homed_axes"]
        axes = [axis for axis in "yxz"
                if gcmd.get(axis.upper(), None) is not None]
        if not axes:
            axes = [axis for axis in "yxz" if axis not in homed]
        if "z" in axes:
            require_z_homing_allowed(self.printer, gcmd)
            if not cool_nozzle:
                cool_nozzle = self._start_probe_cooldown(gcmd)
            # Establish missing XY references before moving to the probe point.
            axes = [axis for axis in "yxz"
                    if axis in axes or axis not in homed]
        # X homing needs a fresh Y reference even for an explicit G28 X.
        if "x" in axes and "y" not in axes:
            axes.insert(0, "y")
        if not axes:
            return

        self._run_managed(toolhead, probe, zone, homed, axes, inspection,
                          cool_nozzle, standby)

    def _standby(self):
        pause = self.printer.lookup_object("pause_resume", None)
        stats = self.printer.lookup_object("print_stats", None)
        sd = self.printer.lookup_object("virtual_sdcard", None)
        return not ((pause is not None and pause.is_paused)
                    or (stats is not None
                        and stats.state in ("printing", "paused"))
                    or (sd is not None and sd.is_active()))

    def ensure_service_clearance(self):
        # HOME_IF_NEEDED is a no-op when XY is already referenced.
        if not self._standby() or self.homing.has_active_homing_session():
            return False
        toolhead = self.printer.lookup_object("toolhead")
        homed = toolhead.get_status(self.reactor.monotonic())["homed_axes"]
        zone = self.printer.lookup_object("extended_zone_transform")
        if "z" in homed:
            if "x" not in homed or "y" not in homed:
                # The upcoming XY home already lifts to travel_clearance.
                return True
            target = max(10., self.clearance)
            if toolhead.get_position()[2] < target:
                self._move(toolhead, zone, [None, None, target],
                           self.z_service_speed)
        elif "x" in homed and "y" in homed:
            align = self.printer.lookup_object("z_align", None)
            if align is None:
                return False
            if not align.bottom_prepared():
                self._run_managed(toolhead, None, zone, homed, [], None,
                                  False, True)
        return True

    def _run_managed(self, toolhead, probe, zone, homed, axes, inspection,
                     cool_nozzle, standby):
        managed = self.printer.lookup_object("motor_control", None)
        if managed is not None:
            managed.wait_for_homing_ready()
        owned = (managed is not None
                 and not self.homing.has_active_homing_session())
        try:
            if owned:
                self.homing._start_managed_homing_session("".join(axes) or "z")
            self._run_sequence(toolhead, probe, zone, homed, axes,
                               inspection, cool_nozzle, standby)
            if owned:
                self.homing._finish_managed_homing_session()
        except Exception as error:
            if owned and self.homing._session_active:
                self.homing.request_homing_abort(
                    str(error), keep_z_enabled=bool(
                        inspection is not None and inspection.blocked))
            if inspection is not None and inspection.blocked:
                raise self._bed_inspection_error(error) from error
            raise
        finally:
            if owned and self.homing._session_active:
                try:
                    self.homing._restore_homing_stall_mode()
                finally:
                    self.homing.end_homing_session()

    def _start_probe_cooldown(self, gcmd):
        heater = self.printer.lookup_object("heaters").lookup_heater(
            "extruder")
        temperatures = heater.get_temp(self.reactor.monotonic())
        if not all(math.isfinite(value) for value in temperatures):
            raise gcmd.error("Invalid nozzle temperature for Z homing")
        if max(temperatures) <= self.probe_max_temperature:
            return False
        self.gcode.run_script_from_command("M104 S0")
        return True

    def _require_probe_temperature(self):
        heater = self.printer.lookup_object("heaters").lookup_heater(
            "extruder")
        temperatures = heater.get_temp(self.reactor.monotonic())
        if not all(math.isfinite(value)
                   and value <= self.probe_max_temperature
                   for value in temperatures):
            raise self.printer.command_error(
                "Cool the nozzle before Z contact (maximum %g C)"
                % self.probe_max_temperature)

    def _bed_inspection_error(self, error):
        sd = self.printer.lookup_object("virtual_sdcard", None)
        if sd is not None and sd.is_dispatching_print_start():
            return gcode.BedInspectionRetry(str(error))
        return gcode.SilentCommandError(str(error))

    @property
    def travel_clearance(self):
        align = self.printer.lookup_object("z_align", None)
        if align is None:
            return self.clearance
        return max(self.clearance, align.blow_bed_start_z)

    def _run_sequence(self, toolhead, probe, zone, homed, axes,
                      inspection, cool_nozzle, standby):
        clearance = self.clearance
        z_unknown = "z" in axes and "z" not in homed
        configured_align = self.printer.lookup_object("z_align", None)
        z_align = (configured_align
                   if "z" not in homed and (z_unknown or standby) else None)
        inspect_known_z = (
            "z" in axes and "z" in homed and configured_align is not None
            and toolhead.get_position()[2]
            > max(clearance, self.rise_center_z))
        if not axes:
            if z_align is None:
                raise self.printer.command_error("Cannot verify bed clearance")
            z_align.start_prepare()
            z_align.wait_prepare_complete()
            return
        self.gcode.respond_info(
            "Homing %s so the printer knows its starting position."
            % ", ".join(axis.upper() for axis in axes))
        if z_align is not None:
            z_align.start_prepare()
            # The MCU reports completion, not intermediate travel distance.
            if standby:
                z_align.wait_prepare_complete()
        center = "z" not in axes and "x" in axes and "y" in axes
        travel_z = self.travel_clearance
        if "z" in homed and toolhead.get_position()[2] < travel_z:
            self._move(toolhead, zone, [None, None, travel_z],
                       self.z_service_speed)

        # Back away from each switch at reduced acceleration.
        _, previous_accel = toolhead.get_max_velocity()
        try:
            toolhead.set_max_velocities(
                None, min(previous_accel, self.xy_backoff_accel), None, None)
            for axis in axes:
                if axis == "z":
                    continue
                self._home_axis(axis)
                index = "xy".index(axis)
                rail = toolhead.get_kinematics().rails[index]
                direction = -1. if rail.get_homing_info().positive_dir else 1.
                target = [None, None, None]
                target[index] = (toolhead.get_position()[index]
                                 + direction * self.xy_backoff)
                self._move(toolhead, zone, target, self.xy_service_speed)
            if center:
                self._move(toolhead, zone, [*probe.home_xy, None],
                           self.xy_service_speed)
        finally:
            toolhead.set_max_velocities(None, previous_accel, None, None)

        if "z" in axes:
            if z_align is not None:
                if not standby:
                    z_align.wait_prepare_complete()
                # Clean in the rear service area while the bed is down.
                # Keep the camera view clear until the center move.
                self.gcode.run_script_from_command(
                    "NOZZLE_CLEAN RETURN=0")

                def center_head():
                    # Stop accepting camera reports before the head enters
                    # the frame. A blocked scan must still prevent travel.
                    watch.close()
                    if inspection is not None:
                        inspection.require_clear()
                    self._move(toolhead, zone, [*probe.home_xy, None],
                               self.xy_service_speed)

                # Also close the scan if the rise aborts before travel.
                with ExitStack() as watch:
                    if inspection is not None:
                        scan = inspection.start_bed_rise()
                        watch.callback(inspection.end_bed_rise, scan)
                        inspection.begin_monitored_rise(scan)
                        watch.callback(inspection.finish_monitored_rise, scan)
                        if scan:
                            watch.enter_context(
                                activity(self.printer, 'checking_bed'))
                    z_align.perform_blocking_rise(
                        travel_at=(max(clearance, self.rise_center_z),
                                   center_head))
                if inspection is not None:
                    inspection.require_clear()
            elif inspect_known_z:
                self._inspect_known_z_rise(toolhead, probe, zone,
                                           configured_align, inspection)
            else:
                if z_unknown:
                    # Older profiles without bottom preparation need an
                    # initial contact before service-zone travel.
                    self._move(toolhead, zone, [*probe.home_xy, None],
                               self.xy_service_speed)
                    if cool_nozzle:
                        self._wait_for_probe_temperature()
                    self._home_axis("z")
                    self._move(toolhead, zone, [None, None, clearance],
                               self.z_service_speed)
                else:
                    self._move(toolhead, zone, [*probe.home_xy, None],
                               self.xy_service_speed)
                self.gcode.run_script_from_command("NOZZLE_CLEAN RETURN=1")
            # Bottom preparation, XY homing and the safe rise can overlap
            # cooldown; only nozzle contact needs to wait for temperature.
            if cool_nozzle:
                self._wait_for_probe_temperature()
            if not z_unknown:
                probe.stage_contact_approach(toolhead)
            self._home_axis("z")
            self._move(toolhead, zone, [None, None, clearance],
                       self.z_service_speed)

    def _inspect_known_z_rise(self, toolhead, probe, zone, align, inspection):
        self.gcode.run_script_from_command("NOZZLE_CLEAN RETURN=0")
        with ExitStack() as watch:
            if inspection is not None:
                scan = inspection.start_bed_rise()
                watch.callback(inspection.end_bed_rise, scan)
                inspection.begin_monitored_rise(scan)
                watch.callback(inspection.finish_monitored_rise, scan)
                if scan:
                    watch.enter_context(activity(self.printer, 'checking_bed'))
            # The endstop-monitor setup may yield to a debris report. Recheck
            # the interlock after setup, immediately before scheduling the rise.
            align.perform_known_z_rise(
                max(self.clearance, self.rise_center_z),
                before_move=(inspection.require_clear
                             if inspection is not None else None))
        if inspection is not None:
            inspection.require_clear()
        self._move(toolhead, zone, [*probe.home_xy, None],
                   self.xy_service_speed)

    def _home_axis(self, axis):
        self.homing._check_homing_cancelled()
        axis = axis.upper()
        if axis == "Z":
            self._require_probe_temperature()
        if axis in ("X", "Y"):
            toolhead = self.printer.lookup_object("toolhead")
            try:
                rail = toolhead.get_kinematics().rails["XY".index(axis)]
                info = rail.get_homing_info()
                steppers = {s.get_name(): s for s in
                            toolhead.get_kinematics().get_steppers()
                            if s.get_name() in ("stepper_x", "stepper_y")}
                cached = {name: s.get_last_dir_level()
                          for name, s in steppers.items()}
                # CoreXY A = X+Y; B = X-Y. These are requested physical
                # levels, not readback from the shared GPIO pins.
                positive = info.positive_dir
                requested = {
                    name: (positive if axis == "X" else
                           (positive if name == "stepper_x" else
                            not positive)) ^ s.get_dir_inverted()[0]
                    for name, s in steppers.items()}
                motor = self.printer.lookup_object("motor_control", None)
                status = (motor.get_status(self.reactor.monotonic())
                          if motor is not None else {})
                logging.info(
                    "k2_homing_sequence: %s home start position=%s "
                    "homed_axes=%s endstop=%.3f positive_dir=%s "
                    "motor_ready=%s motor_homing=%s cached_dir_levels=%s "
                    "requested_dir_levels=%s",
                    axis, toolhead.get_position(),
                    toolhead.get_status(self.reactor.monotonic())["homed_axes"],
                    info.position_endstop, positive,
                    status.get("motor_ready"), status.get("is_homing"),
                    cached, requested)
            except Exception:
                logging.exception("k2_homing_sequence: %s diagnostics failed",
                                  axis)
        try:
            self.homing.cmd_G28(self.gcode.create_gcode_command(
                "G28", "G28 " + axis, {axis: ""}))
        except Exception:
            if axis in ("X", "Y"):
                logging.exception(
                    "k2_homing_sequence: %s home failed position=%s", axis,
                    toolhead.get_position())
            raise
        if axis in ("X", "Y"):
            logging.info("k2_homing_sequence: %s home complete position=%s",
                         axis, toolhead.get_position())

    def _move(self, toolhead, zone, target, speed):
        # Route around the rear service zone without applying bed compensation.
        self.homing._check_homing_cancelled()
        zone.manual_move(target, speed)
        toolhead.wait_moves()
        self.homing._check_homing_cancelled()


def load_config(config):
    return K2Homing(config)

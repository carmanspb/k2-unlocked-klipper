# Machine-coordinate homing sequence for K2 Pro and K2 Plus.
#
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.

from contextlib import ExitStack, contextmanager
import logging
import math
import gcode
import stepper
from .display_status import activity


DEFAULT_CLEARANCE = 5.
DEFAULT_PROBE_MAX_TEMPERATURE = 150.


def bed_drop_speed(printer):
    align = printer.lookup_object("z_align", None)
    if align is not None:
        # Known-Z travel uses the planner. quick_speed is for MCU homing.
        return printer.lookup_object("toolhead").get_kinematics().max_z_velocity
    sequence = printer.lookup_object("k2_homing_sequence", None)
    if sequence is not None:
        return sequence.z_service_speed
    toolhead = printer.lookup_object("toolhead")
    return toolhead.get_kinematics().rails[2].get_homing_info().speed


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
        self.single_z = not config.has_section("stepper_z1")
        self._contact_verified = False
        self.clearance = config.getfloat(
            "clearance", DEFAULT_CLEARANCE, above=0.)
        self.service_clearance = max(self.clearance, config.getfloat(
            "service_clearance", 10., above=0.))
        self.rise_center_z = config.getfloat(
            "rise_center_z", 30., above=0.)
        self.xy_backoff = config.getfloat("xy_backoff", 10., above=0.)
        xy_speed = min((config.getsection(axis).getfloat(
            "homing_speed", stepper.DEFAULT_HOMING_SPEED, above=0.)
            for axis in ("stepper_x", "stepper_y") if config.has_section(axis)),
            default=60.)
        self.xy_service_speed = config.getfloat(
            "xy_service_speed", xy_speed, above=0.)
        self.xy_backoff_speed = config.getfloat(
            "xy_backoff_speed", self.xy_service_speed, above=0.)
        z_speed = config.getsection("stepper_z").getfloat(
            "homing_speed", stepper.DEFAULT_HOMING_SPEED, above=0.)
        self.z_service_speed = config.getfloat(
            "z_service_speed", z_speed, above=0.)
        self.xy_backoff_accel = config.getfloat(
            "xy_backoff_accel", 500., above=0.)
        self.probe_max_temperature = config.getfloat(
            "probe_max_temperature", DEFAULT_PROBE_MAX_TEMPERATURE, above=0.)
        self.reactor = self.printer.get_reactor()
        self.homing = self.printer.load_object(config, "homing")
        self.printer.load_object(config, "print_watch")
        self.printer.register_event_handler("klippy:ready", self._track_xy)
        self.gcode = self.printer.lookup_object("gcode")
        self.gcode.register_command("G28", None)
        self.gcode.register_command("G28", self.cmd_G28)
        self.gcode.register_command("HOME_FOR_PRINT", self.cmd_HOME_FOR_PRINT,
                                    desc=self.cmd_HOME_FOR_PRINT_help)

    def _track_xy(self):
        enables = self.printer.lookup_object("stepper_enable")
        enables.lookup_enable("stepper_z").register_state_callback(
            self._z_enable_changed)
        for name in ("stepper_x", "stepper_y"):
            enables.lookup_enable(name).register_state_callback(
                self._xy_enable_changed)

    def _z_enable_changed(self, print_time, enabled):
        if not enabled:
            self._contact_verified = False

    def contact_completed(self):
        self._contact_verified = True

    def has_trusted_z(self):
        toolhead = self.printer.lookup_object("toolhead")
        status = toolhead.get_status(self.reactor.monotonic())
        if "z" not in status["homed_axes"]:
            self._contact_verified = False
            return False
        tilt = self.printer.lookup_object("z_tilt", None)
        if tilt is not None:
            return tilt.z_status.applied
        return self.single_z and self._contact_verified

    def _xy_enable_changed(self, print_time, enabled):
        if not enabled:
            self.homing.discard_debris_park()

    def _retry_wipe_valid(self, toolhead, park):
        pos = toolhead.get_position()
        if tuple(pos[:2]) != park[:2] or pos[3] != park[3]:
            return False
        heater = self.printer.lookup_object("heaters").lookup_heater("extruder")
        temp, target = heater.get_temp(self.reactor.monotonic())
        return target == 0. and 0. < temp <= self.probe_max_temperature

    def cmd_G28(self, gcmd):
        self._home(gcmd)

    cmd_HOME_FOR_PRINT_help = "Home missing axes while cooling for Z contact"

    def cmd_HOME_FOR_PRINT(self, gcmd):
        require_z_homing_allowed(self.printer, gcmd)
        self.gcode.run_script_from_command("M104 S0")
        self._home(gcmd, print_start=True)
        # Already-homed printers still need to cool before PREPARE_PRINT_Z.
        self._wait_for_probe_temperature()

    def _wait_for_probe_temperature(self):
        self.gcode.run_script_from_command(
            "TEMPERATURE_WAIT SENSOR=extruder MAXIMUM=%g "
            "ACTIVITY=cooling_nozzle_to_probe" % self.probe_max_temperature)

    def _home(self, gcmd, print_start=False):
        cool_nozzle = print_start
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
                          cool_nozzle, standby, print_start=print_start)

    def _standby(self):
        pause = self.printer.lookup_object("pause_resume", None)
        stats = self.printer.lookup_object("print_stats", None)
        sd = self.printer.lookup_object("virtual_sdcard", None)
        return not ((pause is not None and pause.is_paused)
                    or (stats is not None
                        and stats.state in ("printing", "paused"))
                    or (sd is not None and sd.is_active()))

    def ensure_service_clearance(self, require_verified=False):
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
            target = (self.clearance if self.has_trusted_z()
                      else self.service_clearance)
            if toolhead.get_position()[2] < target:
                self._move(toolhead, zone, [None, None, target],
                           self.z_service_speed)
        elif "x" in homed and "y" in homed:
            align = self.printer.lookup_object("z_align", None)
            if align is None:
                return False
            prepared = (align.verified_service_clearance(self.service_clearance)
                        if require_verified else align.bottom_prepared())
            if not prepared:
                self._run_managed(toolhead, None, zone, homed, [], None,
                                  False, True)
        return True

    def _run_managed(self, toolhead, probe, zone, homed, axes, inspection,
                     cool_nozzle, standby, print_start=False):
        managed = self.printer.lookup_object("motor_control", None)
        if managed is not None:
            managed.wait_for_homing_ready()
        owned = (managed is not None
                 and not self.homing.has_active_homing_session())
        retry = (inspection is not None and inspection.is_retrying() is True
                 and axes == ["z"] and "z" not in homed)
        try:
            if owned:
                self.homing._start_managed_homing_session("".join(axes) or "z")
            park = self.homing.debris_park if retry else None
            self.homing.debris_park = None
            if retry and (park is None
                          or tuple(toolhead.get_position()[:2]) != park[:2]):
                # A motor release or protection recovery invalidates XY.
                axes = list("yxz")
                park = None
            self._run_sequence(toolhead, probe, zone, homed, axes,
                               inspection, cool_nozzle, standby, park)
            if owned:
                self.homing._finish_managed_homing_session()
        except Exception as error:
            if owned and self.homing._session_active:
                blocked = bool(inspection is not None and inspection.blocked)
                if (print_start and not blocked
                        and isinstance(error, gcode.PrintCancelled)):
                    self.homing.request_homing_abort(
                        str(error), cancelled_print=True)
                else:
                    self.homing.request_homing_abort(
                        str(error), keep_z_enabled=blocked)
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
        if align is None or self.has_trusted_z():
            return self.clearance
        return self.center_height

    @property
    def center_height(self):
        return max(self.clearance, self.rise_center_z)

    def _run_sequence(self, toolhead, probe, zone, homed, axes,
                      inspection, cool_nozzle, standby, park=None):
        clearance = self.clearance
        z_unknown = "z" in axes and "z" not in homed
        if "z" not in homed:
            self._contact_verified = False
        configured_align = self.printer.lookup_object("z_align", None)
        # Inspect a known-Z rise only when the bed already has the gap.
        # A later clearance or blow-off drop must not trigger a scan.
        inspect_known_z = (
            inspection is not None and configured_align is not None
            and "z" in axes and "z" in homed
            and toolhead.get_position()[2] > self.center_height)
        z_align = (configured_align
                   if "z" not in homed and (z_unknown or standby) else None)
        if not axes:
            if z_align is None:
                raise self.printer.command_error("Cannot verify bed clearance")
            z_align.prepare_xy_clearance(self.center_height, reuse=True)
            return
        self.gcode.respond_info(
            "Homing %s so the printer knows its starting position."
            % ", ".join(axis.upper() for axis in axes))
        if z_align is not None and not z_unknown:
            z_align.prepare_xy_clearance(self.center_height, reuse=True)
        elif z_align is not None:
            z_align.start_prepare()
            # Full Z homing needs the bottom reference.
            if standby:
                z_align.wait_prepare_complete()
        center = "z" not in axes and "x" in axes and "y" in axes
        travel_z = self.travel_clearance
        if ("z" in axes and configured_align is not None
                and configured_align.blow_bed):
            travel_z = max(travel_z, configured_align.blow_bed_start_z)
        if "z" in homed and toolhead.get_position()[2] < travel_z:
            speed = bed_drop_speed(self.printer)
            self._move(toolhead, zone, [None, None, travel_z], speed)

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
                self._move(toolhead, zone, target, self.xy_backoff_speed)
            if center:
                self._move(toolhead, zone, [*probe.home_xy, None],
                           self.xy_service_speed)
        finally:
            toolhead.set_max_velocities(None, previous_accel, None, None)

        if "z" in axes:
            if configured_align is not None:
                if z_unknown and not standby:
                    configured_align.wait_prepare_complete()
                if park is None or not self._retry_wipe_valid(toolhead, park):
                    self.gcode.run_script_from_command("NOZZLE_CLEAN RETURN=0")

                def center_head():
                    self._move(toolhead, zone, [*probe.home_xy, None],
                               self.xy_service_speed)

                if z_unknown:
                    with self._watch_rise(inspection) as finish:
                        def center_after_scan():
                            finish()
                            center_head()
                        configured_align.perform_blocking_rise(
                            travel_at=(self.center_height, center_after_scan))
                elif (inspect_known_z
                      and toolhead.get_position()[2] > self.center_height):
                    with self._watch_rise(inspection) as finish:
                        def center_after_scan():
                            finish()
                            center_head()
                        configured_align.perform_known_z_rise(
                            self.center_height,
                            before_move=inspection.require_clear,
                            center_head=center_after_scan)
                else:
                    if toolhead.get_position()[2] > self.center_height:
                        configured_align.perform_known_z_rise(
                            self.center_height, center_head=center_head)
                    else:
                        center_head()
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
            self._contact_verified = False
            self._home_axis("z")
            self.contact_completed()
            self._move(toolhead, zone, [None, None, clearance],
                       self.z_service_speed)

    @contextmanager
    def _watch_rise(self, inspection):
        with ExitStack() as watch:
            if inspection is not None:
                scan = inspection.start_bed_rise()
                watch.callback(inspection.end_bed_rise, scan)
                inspection.begin_monitored_rise(scan)
                watch.callback(inspection.finish_monitored_rise, scan)
                if scan:
                    watch.enter_context(activity(self.printer, 'checking_bed'))

            def finish():
                watch.close()
                if inspection is not None:
                    inspection.require_clear()
            yield finish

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

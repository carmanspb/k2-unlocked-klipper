# Machine-coordinate homing sequence for K2 Pro and K2 Plus.
#
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.

import logging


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
        self.clearance = config.getfloat("clearance", 5., above=0.)
        self.xy_backoff = config.getfloat("xy_backoff", 10., above=0.)
        self.xy_service_speed = config.getfloat(
            "xy_service_speed", 60., above=0.)
        self.z_service_speed = config.getfloat("z_service_speed", 5., above=0.)
        self.xy_backoff_accel = config.getfloat(
            "xy_backoff_accel", 500., above=0.)
        self.probe_max_temperature = config.getfloat(
            "probe_max_temperature", 150., above=0.)
        self.reactor = self.printer.get_reactor()
        self.homing = self.printer.load_object(config, "homing")
        self.gcode = self.printer.lookup_object("gcode")
        self.gcode.register_command("G28", None)
        self.gcode.register_command("G28", self.cmd_G28)

    def cmd_G28(self, gcmd):
        toolhead = self.printer.lookup_object("toolhead")
        probe = self.printer.lookup_object("prtouch")
        zone = self.printer.lookup_object("extended_zone_transform")
        homed = toolhead.get_status(self.reactor.monotonic())["homed_axes"]
        axes = [axis for axis in "yxz"
                if gcmd.get(axis.upper(), None) is not None]
        if not axes:
            axes = [axis for axis in "yxz" if axis not in homed]
        # X homing needs a fresh Y reference even for an explicit G28 X.
        if "x" in axes and "y" not in axes:
            axes.insert(0, "y")
        if not axes:
            return
        if "z" in axes and any(axis not in homed and axis not in axes
                               for axis in "xy"):
            raise gcmd.error("Home X and Y before Z, or use G28")

        managed = self.printer.lookup_object("motor_control", None)
        if managed is not None:
            managed.wait_for_homing_ready()
        owned = (managed is not None
                 and not self.homing.has_active_homing_session())
        try:
            if owned:
                self.homing._start_managed_homing_session("".join(axes))
            self._run_sequence(toolhead, probe, zone, homed, axes)
            if owned:
                self.homing._finish_managed_homing_session()
        except Exception as error:
            if owned and self.homing._session_active:
                self.homing.request_homing_abort(str(error))
            raise
        finally:
            if owned and self.homing._session_active:
                try:
                    self.homing._restore_homing_stall_mode()
                finally:
                    self.homing.end_homing_session()

    def _run_sequence(self, toolhead, probe, zone, homed, axes):
        clearance = self.clearance
        center = "z" in axes or ("x" in axes and "y" in axes)
        if "z" in homed and toolhead.get_position()[2] < clearance:
            self._move(toolhead, zone, [None, None, clearance],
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
            # Establish a monitored temporary Z position before service-zone
            # travel when the nozzle-to-bed reference is still unknown.
            bottom_referenced = False
            if "z" not in homed:
                z_align = self.printer.lookup_object("z_align", None)
                if z_align is not None:
                    z_align.start_prepare()
                    z_align.wait_prepare_complete()
                    z_align.perform_blocking_rise()
                    bottom_referenced = True
                else:
                    # Single-Z models need an initial contact home to obtain
                    # a safe Z position for travel to the wiper.
                    self._home_axis("z")
                    self._move(toolhead, zone, [None, None, clearance],
                               self.z_service_speed)
            self.gcode.run_script_from_command("NOZZLE_CLEAN RETURN=1")
            if bottom_referenced:
                # Blow once at the coarse Z position, before PRTouch arms.
                probe.blow_contact_debris(toolhead)
            if "z" in homed:
                probe.stage_contact_approach(toolhead)
            self._home_axis("z")
            self._move(toolhead, zone, [None, None, clearance],
                       self.z_service_speed)

    def _home_axis(self, axis):
        self.homing._check_homing_cancelled()
        axis = axis.upper()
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

# K2 Plus automatic belt tensioners on the shared motor bus.
# Protocol and factory calibration layout reference:
# Jacob10383/kalico commit ae3c05e7449bfa6343ae26e9a7fe59dafed14350
# Path: klippy/extras/belt_mdl.py
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.

import math
from statistics import median

from .serial_485 import build_485_body, check_485_frame_crc


READ_VERSION = 0x00
READ_FLASH = 0x02
WRITE_FLASH = 0x04
READ_ADC = 0x06
MOVE = 0x08
UNSET = b"\xff" * 4
# Creality's stored tensioner position uses 0.01 mm per unit.
UNITS_PER_MM = 100
MAX_STEP = 12
FAR_ERROR_N = 20.
SLOPE_GAIN = .75
MIN_SLOPE_CHANGE_N = 1.
MIN_SLOPE_TRAVEL_UNITS = 5
MAX_WRONG_WAY_RESPONSE_N = 5.
NEAR_TARGET_ERROR_N = 6.
NEAR_TARGET_MAX_STEP = 5
INITIAL_SETTLE_REBOUND_N = 1.
MAX_SETTLE_REBOUND_N = 2.
MAX_ADJUSTMENTS = 200
MAX_MOVES_BEFORE_SETTLE = 2
MAX_TRAVEL_BEFORE_SETTLE_MM = .5
# The belt MCU's 10 kHz, 16-bit timer needs at least 0.0131072 s per unit.
MOVE_SECONDS_PER_UNIT = 0.0135
MOTOR_RELAX_TIME = .3
SETTLE_PASSES = 2
# Stock K2 Plus F008 parks here before its two-motor belt settling sweep.
SETTLE_PARK_X = 225.
SETTLE_PARK_Y = 345.
SETTLE_SWEEP_MM = 200.
MANUAL_GUIDE = (
    "Follow Creality's K2 Series Manual Tensioning guide for the K2 Plus, "
    "then recheck belt tension.")
CALIBRATION_GUIDE = (
    "Switch back to Creality firmware and follow the K2 Plus Belt Auto "
    "Tensioning Module Calibration Process using Creality calibration "
    "firmware.")


class K2BeltTension:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        bus = config.get("serial_bus", "serial485")
        self.bus = self.printer.load_object(config, "serial_485 " + bus)
        self.addresses = {
            "X": config.getint("x_address", 0x21, minval=1, maxval=255),
            "Y": config.getint("y_address", 0x22, minval=1, maxval=255),
        }
        if self.addresses["X"] == self.addresses["Y"]:
            raise config.error("Belt tensioners must have distinct addresses")
        self.park_x, self.park_y = config.getfloatlist(
            "settle_park", (SETTLE_PARK_X, SETTLE_PARK_Y), count=2)
        if not all(math.isfinite(v) for v in (self.park_x, self.park_y)):
            raise config.error("settle_park must contain finite coordinates")
        self.target = config.getfloat("target_tension", 140., above=0.)
        self.tolerance = config.getfloat("tension_tolerance", .02,
                                         above=0., below=1.)
        self.low = config.getfloat("calibration_low_tension", 140., above=0.)
        self.high = config.getfloat("calibration_high_tension", 160.,
                                    above=self.low)
        self.adjustment_min = config.getfloat(
            "adjustment_min_tension", 110., above=0.)
        self.adjustment_max = config.getfloat(
            "adjustment_max_tension", 180.,
            above=self.adjustment_min)
        if not self.adjustment_min <= self.target <= self.adjustment_max:
            raise config.error(
                "target_tension must be inside the automatic adjustment range")
        self.adjustment_enabled = config.getboolean("enable_adjustment", False)
        legacy_travel = config.getfloat(
            "max_travel_mm", None, minval=1. / UNITS_PER_MM,
            maxval=(0xffffffff - 1) / UNITS_PER_MM)
        travel_mm = config.getfloat(
            "tensioner_max_travel_mm", legacy_travel,
            minval=1. / UNITS_PER_MM,
            maxval=(0xffffffff - 1) / UNITS_PER_MM)
        if travel_mm is None and self.adjustment_enabled:
            raise config.error(
                "Set tensioner_max_travel_mm to enable belt adjustment")
        if travel_mm is not None and not math.isfinite(travel_mm):
            raise config.error("tensioner_max_travel_mm must be finite")
        self.slider_max = (math.floor(travel_mm * UNITS_PER_MM)
                           if travel_mm is not None else None)
        self.print_stats = self.printer.load_object(config, "print_stats")
        self.results = {}
        self.uncertain_axes = set()
        self.gcode = self.printer.lookup_object("gcode")
        self.gcode.register_command("BELT_TENSION_STATUS", self.cmd_status,
                               desc="Read K2 Plus belt tensioners")
        self.gcode.register_command("BELT_TENSION", self.cmd_adjust,
                               desc="Adjust K2 Plus belts")

    def get_status(self, eventtime):
        belts = {axis: dict(reading) for axis, reading in self.results.items()}
        for axis in self.uncertain_axes.intersection(belts):
            belts[axis]["position"] = None
        return {"adjustment_enabled": self.adjustment_enabled, "belts": belts}

    def _request(self, axis, function, payload, size):
        address = self.addresses[axis]
        request = build_485_body(address, function, payload)
        try:
            raw = self.bus.cmd_send_data_with_response(
                request, timeout=1., attempts=1)
        except (OSError, RuntimeError) as exc:
            raise self.printer.command_error(
                "Belt %s motor bus request failed: %s" % (axis, exc)) from exc
        if not raw or not check_485_frame_crc(raw)[0]:
            raise self.printer.command_error(
                "Belt %s: missing response or invalid checksum" % axis)
        if (raw[1] != address or raw[3] != 0 or raw[4] != function
                or len(raw[5:-1]) != size):
            raise self.printer.command_error(
                "Belt %s: unexpected motor-bus reply" % axis)
        return bytes(raw[5:-1])

    def _read(self, axis):
        version = self._request(axis, READ_VERSION, b"", 4)
        flash = self._request(axis, READ_FLASH, b"\x03", 13)
        if flash[0] != 3:
            raise self.printer.command_error(
                "Belt %s: invalid flash record" % axis)
        position, low, high = flash[1:5], flash[5:9], flash[9:13]
        low_adc = int.from_bytes(low, "big", signed=True)
        high_adc = int.from_bytes(high, "big", signed=True)
        calibrated = (low != UNSET and high != UNSET and low_adc != high_adc
                      and low_adc != 0 and high_adc != 0)
        return dict(version=version.hex(), position=(
            None if position == UNSET or axis in self.uncertain_axes
            else int.from_bytes(position, "big")),
            calibrated=calibrated, calibration=(low_adc, high_adc),
            flash_calibration=flash[5:])

    def _measure(self, axis, info):
        values = []
        for count in range(3):
            if count:
                self.reactor.pause(self.reactor.monotonic() + .12)
            try:
                raw = self._request(axis, READ_ADC, b"", 4)
            except self.printer.command_error as exc:
                raise self.printer.command_error(
                    "Klipper could not read the %s belt tension sensor. "
                    "Check the tensioner cable and connector before retrying. "
                    "If the error persists, contact Creality support. (%s)"
                    % (axis, exc)) from exc
            values.append(int.from_bytes(raw, "big", signed=True))
        adc = int(median(values))
        lo, hi = info["calibration"]
        tension = (self.low + (adc - lo) * (self.high - self.low) / (hi - lo)
                   if info["calibrated"] else None)
        self.results[axis] = dict(adc=adc, tension=tension,
                                  **{key: info[key] for key in
                                     ("version", "position", "calibrated")})
        return tension

    def _axes(self, gcmd):
        selection = gcmd.get("AXES", gcmd.get("AXIS", "XY")).upper()
        if selection not in ("X", "Y", "XY"):
            raise gcmd.error("Choose AXES=X, AXES=Y or AXES=XY")
        return selection

    def cmd_status(self, gcmd):
        for axis in self._axes(gcmd):
            info = self._read(axis)
            tension = self._measure(axis, info)
            gcmd.respond_info(self._format_reading(axis, info, tension))

    def _format_reading(self, axis, info, tension):
        label = ("%.1f N" % tension if tension is not None
                 else "uncalibrated")
        position = info.get("position")
        travel = ("%.3f/%.3f mm" %
                  (position / UNITS_PER_MM, self.slider_max / UNITS_PER_MM)
                  if position is not None and self.slider_max is not None
                  else "unknown")
        low_adc, high_adc = info.get("calibration", (None, None))
        return ("Belt %s: %s, tensioner slider=%s (%s), "
                "firmware=%s, adc=%s, calibration_adc=%s/%s" %
                (axis, label, position, travel,
                 info.get("version", "unknown"),
                 self.results.get(axis, {}).get("adc", "unknown"),
                 low_adc, high_adc))

    def cmd_adjust(self, gcmd):
        if not self.adjustment_enabled:
            raise gcmd.error(
                "Automatic belt adjustment needs printer qualification")
        target = gcmd.get_float("TARGET", self.target, minval=self.low,
                                maxval=self.high)
        if not math.isfinite(target):
            raise gcmd.error("Belt tension target must be finite")
        now = self.reactor.monotonic()
        if self.print_stats.get_status(now)["state"] in ("printing", "paused"):
            raise gcmd.error("Belt adjustment requires an idle printer")
        toolhead = self.printer.lookup_object("toolhead")
        axes = self._axes(gcmd)
        self._prepare_bed_and_head(gcmd, toolhead)
        readings = {axis: self._read(axis) for axis in axes}
        self._settle_head_cycle(toolhead)
        self._validate_readings(gcmd, readings)
        self._run_adjustment(gcmd, toolhead, readings, target)

    def _prepare_bed_and_head(self, gcmd, toolhead):
        toolhead.wait_moves()
        status = toolhead.get_status(self.reactor.monotonic())
        sequence = self.printer.lookup_object("k2_homing_sequence", None)
        if "z" in status["homed_axes"]:
            z_align = self.printer.lookup_object("z_align")
            z_status = z_align.get_status(self.reactor.monotonic())
            bottom_z = z_status["bottom_z"]
            if bottom_z is None:
                bottom_z = z_align.zmax
            # Park at the switch rather than using the extra travel past it.
            target_z = min(bottom_z, z_status["z_limit"])
            if target_z > toolhead.get_position()[2]:
                if sequence is not None:
                    # Never accelerate into the bottom switch region.
                    approach = (min(bottom_z, z_align.zmax)
                                - sequence.center_height)
                    if toolhead.get_position()[2] < approach < target_z:
                        speed = toolhead.get_kinematics().max_z_velocity
                        toolhead.manual_move([None, None, approach], speed)
                    speed = sequence.z_service_speed
                else:
                    rail = toolhead.get_kinematics().rails[2]
                    speed = rail.get_homing_info().speed
                toolhead.manual_move([None, None, target_z], speed)
                toolhead.wait_moves()
        try:
            self.gcode.run_script_from_command("G28 X Y")
            toolhead.wait_moves()
            status = toolhead.get_status(self.reactor.monotonic())
            if "xy" not in status["homed_axes"]:
                raise gcmd.error("X and Y must home before belt tensioning")
            minimum, maximum = status["axis_minimum"], status["axis_maximum"]
            if (self.park_x - SETTLE_SWEEP_MM / 2. < minimum[0]
                    or self.park_x + SETTLE_SWEEP_MM / 2. > maximum[0]
                    or self.park_y - SETTLE_SWEEP_MM > maximum[1]
                    or self.park_y - SETTLE_SWEEP_MM < minimum[1]
                    or self.park_y > maximum[1]):
                raise gcmd.error("XY travel does not include the belt "
                                 "settling positions")
            if sequence is not None:
                speed = sequence.xy_service_speed
            else:
                rails = toolhead.get_kinematics().rails[:2]
                speed = min(r.get_homing_info().speed for r in rails)
            toolhead.manual_move([self.park_x, self.park_y], speed)
            toolhead.wait_moves()
        finally:
            # Relax the belts without discarding a known bed position.
            self.printer.lookup_object("stepper_enable").set_motors_enable(
                ["stepper_x", "stepper_y"], False)
            toolhead.get_kinematics().clear_homing_state("xy")
        self.reactor.pause(self.reactor.monotonic() + MOTOR_RELAX_TIME)

    def _validate_readings(self, gcmd, readings):
        for axis, info in readings.items():
            tension = self._measure(axis, info)
            if tension is None:
                raise gcmd.error(
                    "%s belt tension module calibration is missing or invalid. "
                    "Automatic adjustment stopped. %s"
                    % (axis, CALIBRATION_GUIDE))
            if info["position"] is None:
                raise gcmd.error(
                    "%s tensioner slider position is unknown. Contact Creality "
                    "support to restore the slider reference before retrying."
                    % axis)
            self._check_tension_range(gcmd, axis, tension)
            if not 0 <= info["position"] <= self.slider_max:
                raise gcmd.error(
                    "Belt %s slider is outside the 0-%.3f mm adjustment window"
                    % (axis, self.slider_max / UNITS_PER_MM))

    def _run_adjustment(self, gcmd, toolhead, readings, target):
        if len(readings) > 1:
            self._adjust_both(gcmd, toolhead, readings, target)
            return
        for axis, info in readings.items():
            tension = self._adjust_and_settle(gcmd, toolhead, axis, info,
                                              target)
            error = target - tension
            if abs(error) <= target * self.tolerance:
                gcmd.respond_info(self._format_reading(axis, info, tension))
                continue
            raise gcmd.error(self._limit_message(axis, info, tension, target))

    def _limit_message(self, axis, info, tension, target):
        error = target - tension
        action, side = ("tighten", "below") if error > 0 else (
            "loosen", "above")
        return ("Belt %s at the %.3f mm limit: %.1f N, %.1f N %s the "
                "%.1f N target. Manually %s the %s belt with its rear "
                "adjustment screw, then rerun:\n"
                "BELT_TENSION AXES=%s TARGET=%s\n%s"
                % (axis, info["position"] / UNITS_PER_MM, tension, abs(error),
                   side, target, action, axis, axis, target, MANUAL_GUIDE))

    def _adjust_both(self, gcmd, toolhead, readings, target):
        state = {
            axis: dict(tension=self._measure(axis, info), moves=0,
                       slope=None, rebound=INITIAL_SETTLE_REBOUND_N,
                       nonresponse=0, nonresponse_travel=0)
            for axis, info in readings.items()}
        # Establish a second paired baseline after the same parked sweep used
        # throughout adjustment. A difference here is informative, not a gate.
        self._settle_head_cycle(toolhead)
        for axis, info in readings.items():
            first = state[axis]["tension"]
            state[axis]["tension"] = self._measure(axis, info)
            self._check_tension_range(gcmd, axis, state[axis]["tension"])
            gcmd.respond_info(
                "Belt %s parked baseline: %.1f N, then %.1f N" %
                (axis, first, state[axis]["tension"]))
        settled_in_band = 0
        no_progress = 0
        while True:
            outside = [axis for axis in readings
                       if abs(target - state[axis]["tension"])
                       > target * self.tolerance]
            adjustable = [axis for axis in outside
                          if state[axis]["moves"] < MAX_ADJUSTMENTS
                          and ((state[axis]["tension"] < target
                                and readings[axis]["position"]
                                < self.slider_max)
                               or (state[axis]["tension"] > target
                                   and readings[axis]["position"] > 0))]
            if adjustable:
                # Only one tensioner changes before the next paired reading.
                axis = max(adjustable, key=lambda name:
                           abs(target - state[name]["tension"]))
                info = readings[axis]
                item = state[axis]
                before_tension = item["tension"]
                before_position = info["position"]
                immediate_tension, moves = self._adjust_axis(
                    gcmd, axis, info, target, start_count=item["moves"],
                    max_moves=min(MAX_MOVES_BEFORE_SETTLE,
                                  MAX_ADJUSTMENTS - item["moves"]),
                    initial_tension=before_tension, slope=item["slope"],
                    settle_rebound=item["rebound"])
                item["moves"] += moves
            else:
                axis = None
                moves = 0
                immediate_tension = None
            self._settle_head_cycle(toolhead)
            for name, info in readings.items():
                tension = self._measure(name, info)
                self._check_tension_range(gcmd, name, tension)
                state[name]["tension"] = tension
                gcmd.respond_info("Belt %s after head settle: %.1f N, "
                                  "slider=%d (%.2f mm)" %
                                  (name, tension, info["position"],
                                   info["position"] / UNITS_PER_MM))
            if axis is not None and moves:
                item = state[axis]
                delta_position = readings[axis]["position"] - before_position
                delta_tension = item["tension"] - before_tension
                signed_response = (delta_tension if delta_position > 0
                                   else -delta_tension)
                if signed_response < -MAX_WRONG_WAY_RESPONSE_N:
                    raise gcmd.error(
                        "Belt %s tension moved farther from the target "
                        "after settling. %s" % (axis, MANUAL_GUIDE))
                if (abs(delta_position) >= MIN_SLOPE_TRAVEL_UNITS
                        and signed_response >= MIN_SLOPE_CHANGE_N):
                    measured_slope = signed_response / abs(delta_position)
                    item["slope"] = (
                        measured_slope if item["slope"] is None else
                        .5 * (item["slope"] + measured_slope))
                if signed_response < MIN_SLOPE_CHANGE_N:
                    item["nonresponse"] += 1
                    item["nonresponse_travel"] += abs(delta_position)
                else:
                    item["nonresponse"] = 0
                    item["nonresponse_travel"] = 0
                if (item["nonresponse"] >= 2
                        and item["nonresponse_travel"]
                        >= MIN_SLOPE_TRAVEL_UNITS):
                    raise gcmd.error(
                        "Belt %s did not respond consistently to two "
                        "isolated adjustment batches. %s" %
                        (axis, MANUAL_GUIDE))
                if abs(target - item["tension"]) <= NEAR_TARGET_ERROR_N:
                    observed_rebound = max(
                        0., min(MAX_SETTLE_REBOUND_N,
                                item["tension"] - immediate_tension))
                    item["rebound"] = .5 * (item["rebound"]
                                           + observed_rebound)
            in_band = all(abs(target - state[name]["tension"])
                          <= target * self.tolerance for name in readings)
            settled_in_band = settled_in_band + 1 if in_band else 0
            if settled_in_band >= SETTLE_PASSES:
                # Confirm once more without moving either tensioner.
                self._settle_head_cycle(toolhead)
                gcmd.respond_info("Final belt verification sweep and reading")
                final_in_band = True
                for name, info in readings.items():
                    tension = self._measure(name, info)
                    self._check_tension_range(gcmd, name, tension)
                    state[name]["tension"] = tension
                    final_in_band &= (abs(target - tension)
                                      <= target * self.tolerance)
                    gcmd.respond_info(
                        "Belt %s final verification: %.1f N, "
                        "slider=%d (%.2f mm)" %
                        (name, tension, info["position"],
                         info["position"] / UNITS_PER_MM))
                if final_in_band:
                    for name, info in readings.items():
                        gcmd.respond_info(self._format_reading(
                            name, info, state[name]["tension"]))
                    return
                settled_in_band = 0
            for name in readings:
                if (state[name]["moves"] >= MAX_ADJUSTMENTS
                        and abs(target - state[name]["tension"])
                        > target * self.tolerance):
                    raise gcmd.error(
                        "Belt %s did not converge after %d adjustments. %s"
                        % (name, MAX_ADJUSTMENTS, MANUAL_GUIDE))
            if moves:
                no_progress = 0
            elif not in_band:
                no_progress += 1
                if no_progress >= SETTLE_PASSES:
                    errors = [self._limit_message(
                        name, info, state[name]["tension"], target)
                        for name, info in readings.items()
                        if abs(target - state[name]["tension"])
                        > target * self.tolerance]
                    raise gcmd.error("\n".join(errors))

    def _adjust_and_settle(self, gcmd, toolhead, axis, info, target):
        total_moves = 0
        settled_in_band = 0
        nonresponse = 0
        nonresponse_travel = 0
        slope = None
        settle_rebound = INITIAL_SETTLE_REBOUND_N
        tension = self._measure(axis, info)
        while True:
            before_tension = tension
            before_position = info["position"]
            immediate_tension, moves = self._adjust_axis(
                gcmd, axis, info, target, start_count=total_moves,
                max_moves=min(MAX_MOVES_BEFORE_SETTLE,
                              MAX_ADJUSTMENTS - total_moves),
                initial_tension=tension, slope=slope,
                settle_rebound=settle_rebound)
            total_moves += moves
            self._settle_head_cycle(toolhead)
            self.reactor.pause(self.reactor.monotonic() + MOTOR_RELAX_TIME)
            tension = self._measure(axis, info)
            self._check_tension_range(gcmd, axis, tension)
            delta_position = info["position"] - before_position
            delta_tension = tension - before_tension
            if (delta_position * delta_tension < 0.
                    and abs(delta_tension) > MAX_WRONG_WAY_RESPONSE_N):
                raise gcmd.error(
                    "Belt %s tension moved farther from the target after "
                    "settling. %s" % (axis, MANUAL_GUIDE))
            if (abs(delta_position) >= MIN_SLOPE_TRAVEL_UNITS
                    and delta_position * delta_tension > 0.
                    and abs(delta_tension) >= MIN_SLOPE_CHANGE_N):
                measured_slope = delta_tension / delta_position
                slope = (measured_slope if slope is None else
                         .5 * (slope + measured_slope))
            if (moves and delta_position * delta_tension
                    < abs(delta_position) * MIN_SLOPE_CHANGE_N):
                nonresponse += 1
                nonresponse_travel += abs(delta_position)
            elif moves:
                nonresponse = 0
                nonresponse_travel = 0
            if (nonresponse >= 2
                    and nonresponse_travel >= MIN_SLOPE_TRAVEL_UNITS):
                raise gcmd.error(
                    "Belt %s did not respond consistently to two "
                    "isolated adjustment batches. %s" %
                    (axis, MANUAL_GUIDE))
            if moves and abs(target - tension) <= NEAR_TARGET_ERROR_N:
                observed_rebound = max(
                    0., min(MAX_SETTLE_REBOUND_N,
                            tension - immediate_tension))
                settle_rebound = .5 * (settle_rebound + observed_rebound)
            gcmd.respond_info("Belt %s after head settle: %.1f N, "
                              "slider=%d (%.2f mm)" %
                              (axis, tension, info["position"],
                               info["position"] / UNITS_PER_MM))
            if abs(target - tension) <= target * self.tolerance:
                settled_in_band += 1
                if settled_in_band >= SETTLE_PASSES:
                    self._settle_head_cycle(toolhead)
                    tension = self._measure(axis, info)
                    self._check_tension_range(gcmd, axis, tension)
                    gcmd.respond_info(
                        "Belt %s final verification: %.1f N, slider=%d "
                        "(%.2f mm)" %
                        (axis, tension, info["position"],
                         info["position"] / UNITS_PER_MM))
                    if abs(target - tension) <= target * self.tolerance:
                        return tension
                    settled_in_band = 0
            else:
                settled_in_band = 0
            if total_moves >= MAX_ADJUSTMENTS:
                raise gcmd.error(
                    "Belt %s did not converge after %d adjustments. "
                    "Measured %.1f N, target %.1f N. %s"
                    % (axis, MAX_ADJUSTMENTS, tension, target, MANUAL_GUIDE))
            if moves == 0 and abs(target - tension) > target * self.tolerance:
                direction = 1 if tension < target else -1
                at_limit = (info["position"] == self.slider_max if direction > 0
                            else info["position"] == 0)
                if at_limit:
                    return tension

    def _settle_head_cycle(self, toolhead):
        # Match Creality's out-and-back CoreXY motor sweep. Sensor readings
        # happen only after the head returns to the same parked location.
        self._force_motor_path(toolhead, (
            ("stepper_x", -SETTLE_SWEEP_MM),
            ("stepper_y", SETTLE_SWEEP_MM),
            ("stepper_x", SETTLE_SWEEP_MM),
            ("stepper_y", -SETTLE_SWEEP_MM)))
        self.reactor.pause(self.reactor.monotonic() + MOTOR_RELAX_TIME)

    def _force_motor_path(self, toolhead, path):
        force_move = self.printer.lookup_object("force_move")
        motors = self.printer.lookup_object("stepper_enable")
        steppers = {name: force_move.lookup_stepper(name)
                    for name in ("stepper_x", "stepper_y")}
        motors.set_motors_enable(["stepper_x", "stepper_y"], True)
        try:
            for name, distance in path:
                force_move.manual_move(steppers[name], distance, 60.)
            toolhead.wait_moves()
        finally:
            motors.set_motors_enable(["stepper_x", "stepper_y"], False)

    def _check_tension_range(self, gcmd, axis, tension):
        if not self.adjustment_min <= tension <= self.adjustment_max:
            raise gcmd.error(
                "%s belt tension measured %.1f N, outside the %.1f-%.1f N "
                "automatic adjustment range. %s" %
                (axis, tension, self.adjustment_min,
                 self.adjustment_max, MANUAL_GUIDE))

    def _adjust_axis(self, gcmd, axis, info, target, start_count=0,
                     max_moves=MAX_MOVES_BEFORE_SETTLE,
                     initial_tension=None, slope=None,
                     settle_rebound=INITIAL_SETTLE_REBOUND_N):
        start_position = info["position"]
        try:
            return self._adjust_steps(
                gcmd, axis, info, target, start_count, max_moves,
                initial_tension, slope, settle_rebound)
        finally:
            if info["position"] != start_position:
                self._save_position(gcmd, axis, info)

    def _adjust_steps(self, gcmd, axis, info, target, start_count, max_moves,
                      initial_tension, slope, settle_rebound):
        tolerance = target * self.tolerance
        previous_error = None
        step_limit = MAX_STEP
        travel_budget = round(MAX_TRAVEL_BEFORE_SETTLE_MM * UNITS_PER_MM)
        moved = 0
        tension = (self._measure(axis, info) if initial_tension is None
                   else initial_tension)
        large_gap = abs(target - tension) >= FAR_ERROR_N
        if large_gap:
            step_limit = travel_budget
        elif abs(target - tension) <= NEAR_TARGET_ERROR_N:
            step_limit = min(step_limit, NEAR_TARGET_MAX_STEP)
        batch_moves = min(
            max_moves, 1 if large_gap else MAX_MOVES_BEFORE_SETTLE)
        for attempt in range(batch_moves + 1):
            self._check_tension_range(gcmd, axis, tension)
            error = target - tension
            tightening = error > 0.
            position = info["position"]
            remaining = self.slider_max - position if tightening else position
            if abs(error) <= tolerance or remaining == 0:
                return tension, attempt
            if attempt == batch_moves or moved >= travel_budget:
                return tension, attempt
            if previous_error is not None:
                if abs(error) > abs(previous_error) + 2.:
                    raise gcmd.error(
                        "Belt %s tension moved farther from the target. %s"
                        % (axis, MANUAL_GUIDE))
                if error * previous_error < 0.:
                    step_limit = max(1, step_limit // 2)
            previous_error = error
            aim_tension = (target - settle_rebound
                           if abs(error) <= NEAR_TARGET_ERROR_N else target)
            correction = abs(aim_tension - tension)
            proposed = (round(SLOPE_GAIN * correction / slope)
                        if slope is not None and slope > 0. else
                        round(correction))
            if large_gap and slope is None and start_count > 0:
                proposed = travel_budget
            current_step_limit = (min(step_limit, NEAR_TARGET_MAX_STEP)
                                  if abs(error) <= NEAR_TARGET_ERROR_N
                                  else step_limit)
            steps = min(remaining, current_step_limit,
                        travel_budget - moved,
                        max(1, proposed))
            self._move_slider(gcmd, axis, info, tightening, steps)
            moved += steps
            next_tension = self._measure(axis, info)
            gcmd.respond_info(
                "Belt %s adjustment %d: %s %d %s; slider %d -> %d "
                "(%.2f -> %.2f mm of %.2f mm); tension %.1f -> %.1f N "
                "(target %.1f N)" %
                (axis, start_count + attempt + 1,
                 "tighten" if tightening else "loosen",
                 steps, "unit" if steps == 1 else "units",
                 position, info["position"],
                 position / UNITS_PER_MM,
                 info["position"] / UNITS_PER_MM,
                 self.slider_max / UNITS_PER_MM,
                 tension, next_tension, target))
            tension = next_tension

    def _move_slider(self, gcmd, axis, info, tightening, steps):
        move = bytes([int(tightening)]) + steps.to_bytes(4, "big")
        try:
            if self._request(axis, MOVE, move, 5) != move:
                raise gcmd.error("Move reply did not match the request")
        except self.printer.command_error as exc:
            self.uncertain_axes.add(axis)
            info["position"] = None
            raise gcmd.error(
                "%s tensioner slider position is unknown after a move. "
                "Contact Creality support to restore the slider reference "
                "before retrying." % axis) from exc
        info["position"] += steps if tightening else -steps
        self.reactor.pause(
            self.reactor.monotonic() + steps * MOVE_SECONDS_PER_UNIT + .15)

    def _save_position(self, gcmd, axis, info):
        position = info["position"]
        word = UNSET if position is None else position.to_bytes(4, "big")
        flash = b"\x03" + word + info["flash_calibration"]
        try:
            if self._request(axis, WRITE_FLASH, flash, 13) != flash:
                raise gcmd.error("Unexpected flash acknowledgement")
        except self.printer.command_error as exc:
            self.uncertain_axes.add(axis)
            raise gcmd.error(
                "%s tensioner slider position could not be saved. "
                "Contact Creality support to restore the slider reference "
                "before retrying." % axis) from exc


def load_config(config):
    return K2BeltTension(config)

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
# Use the controller's calibrated coordinate: 1000 position units per mm.
UNITS_PER_MM = 1000
MAX_STEP = 12
MAX_ADJUSTMENTS = 200
# The belt MCU's 10 kHz, 16-bit timer needs at least 0.0131072 s per unit.
MOVE_SECONDS_PER_UNIT = 0.0135
SETTLE_PASSES = 2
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
        self.target = config.getfloat("target_tension", 140., above=0.)
        self.tolerance = config.getfloat("tension_tolerance", .02,
                                         above=0., below=1.)
        self.low = config.getfloat("calibration_low_tension", 140., above=0.)
        self.high = config.getfloat("calibration_high_tension", 160.,
                                    above=self.low)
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
        gcode = self.printer.lookup_object("gcode")
        gcode.register_command("BELT_TENSION_STATUS", self.cmd_status,
                               desc="Read K2 Plus belt tensioners")
        gcode.register_command("BELT_TENSION", self.cmd_adjust,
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
            label = ("%.1f N" % tension if tension is not None
                     else "uncalibrated")
            low_adc, high_adc = info["calibration"]
            gcmd.respond_info(
                "Belt %s: %s, slider=%s, firmware=%s, adc=%s, "
                "calibration_adc=%s/%s" %
                (axis, label, info["position"], info["version"],
                 self.results[axis]["adc"], low_adc, high_adc))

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
        toolhead.wait_moves()
        now = self.reactor.monotonic()
        if "xyz" not in toolhead.get_status(now)["homed_axes"]:
            raise gcmd.error("Home XYZ before adjusting belt tension")
        if toolhead.get_position()[2] < 5.:
            raise gcmd.error("Move to Z5 before adjusting belt tension")
        axes = self._axes(gcmd)
        readings = {axis: self._read(axis) for axis in axes}
        self._validate_readings(gcmd, readings)
        self._run_adjustment(gcmd, toolhead, readings, target)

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
        status = toolhead.get_status(self.reactor.monotonic())
        minimum, maximum = status["axis_minimum"], status["axis_maximum"]
        center_x = (minimum[0] + maximum[0]) / 2.
        rear_y = maximum[1] - 20.
        front_y = max(minimum[1] + 20., rear_y - 200.)
        if front_y >= rear_y:
            raise gcmd.error("Insufficient Y travel to settle the belts")
        toolhead.manual_move([center_x, rear_y], 60.)
        toolhead.wait_moves()
        for _ in range(SETTLE_PASSES):
            for axis, info in readings.items():
                self._adjust_axis(gcmd, axis, info, target)
            # Use normal CoreXY moves so Klipper checks the travel limits.
            toolhead.manual_move([center_x, front_y], 60.)
            toolhead.manual_move([center_x, rear_y], 60.)
            toolhead.wait_moves()
        errors = []
        for axis, info in readings.items():
            tension = self._adjust_axis(gcmd, axis, info, target)
            error = target - tension
            if abs(error) <= target * self.tolerance:
                gcmd.respond_info("Belt %s: %.1f N" % (axis, tension))
                continue
            action, side = ("tighten", "below") if error > 0 else (
                "loosen", "above")
            errors.append(
                "Belt %s at the %.3f mm limit: %.1f N, %.1f N %s the "
                "%.1f N target. Manually %s the %s belt with its rear "
                "adjustment screw, then rerun:\n"
                "BELT_TENSION AXES=%s TARGET=%s\n%s"
                % (axis, info["position"] / UNITS_PER_MM, tension, abs(error),
                   side, target, action, axis, axis, target, MANUAL_GUIDE))
        if errors:
            raise gcmd.error("\n".join(errors))

    def _check_tension_range(self, gcmd, axis, tension):
        if not 10. <= tension <= self.high * 1.25:
            raise gcmd.error(
                "%s belt tension measured %.1f N, outside the automatic "
                "adjustment range. %s" % (axis, tension, MANUAL_GUIDE))

    def _adjust_axis(self, gcmd, axis, info, target):
        start_position = info["position"]
        try:
            return self._adjust_steps(gcmd, axis, info, target)
        finally:
            if info["position"] != start_position:
                self._save_position(gcmd, axis, info)

    def _adjust_steps(self, gcmd, axis, info, target):
        tolerance = target * self.tolerance
        previous_error = None
        step_limit = MAX_STEP
        for attempt in range(MAX_ADJUSTMENTS + 1):
            tension = self._measure(axis, info)
            self._check_tension_range(gcmd, axis, tension)
            error = target - tension
            tightening = error > 0.
            position = info["position"]
            remaining = self.slider_max - position if tightening else position
            if abs(error) <= tolerance or remaining == 0:
                return tension
            if attempt == MAX_ADJUSTMENTS:
                raise gcmd.error(
                    "Belt %s did not converge after %d adjustments. "
                    "Measured %.1f N, target %.1f N. %s"
                    % (axis, MAX_ADJUSTMENTS, tension, target, MANUAL_GUIDE))
            if previous_error is not None:
                if abs(error) > abs(previous_error) + 2.:
                    raise gcmd.error(
                        "Belt %s tension moved farther from the target. %s"
                        % (axis, MANUAL_GUIDE))
                if error * previous_error < 0.:
                    step_limit = max(1, step_limit // 2)
            previous_error = error
            steps = min(remaining, step_limit,
                        max(1, round(abs(error) - tolerance)))
            self._move_slider(gcmd, axis, info, tightening, steps)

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

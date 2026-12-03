# K2 Plus automatic belt tensioners on the shared motor bus.
# Protocol and factory calibration layout reference:
# Jacob10383/kalico ae3c05e, klippy/extras/belt_mdl.py.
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
        self.print_stats = self.printer.load_object(config, "print_stats")
        self.results = {}
        self.uncertain_axes = set()
        gcode = self.printer.lookup_object("gcode")
        gcode.register_command("BELT_TENSION_STATUS", self.cmd_status,
                               desc="Read K2 Plus belt tensioners")
        gcode.register_command("BELT_TENSION", self.cmd_adjust,
                               desc="Adjust K2 Plus belts after confirmation")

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
            gcmd.respond_info("Belt %s: %s, slider=%s, firmware=%s" %
                              (axis, label, info["position"], info["version"]))

    def cmd_adjust(self, gcmd):
        if not self.adjustment_enabled:
            raise gcmd.error(
                "Automatic belt adjustment needs printer qualification")
        if gcmd.get_int("CONFIRM", 0) != 1:
            raise gcmd.error("BELT_TENSION requires CONFIRM=1")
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
        for axis, info in readings.items():
            self._adjust_axis(gcmd, axis, info, target)

    def _check_tension_range(self, gcmd, axis, tension):
        if not 10. <= tension <= self.high * 1.25:
            raise gcmd.error(
                "%s belt tension measured %.1f N, outside the automatic "
                "adjustment range. %s" % (axis, tension, MANUAL_GUIDE))

    def _adjust_axis(self, gcmd, axis, info, target):
        # Track acknowledged moves and persist once at the end of the operation.
        start_position = info["position"]
        total_steps = 0
        previous_error = None
        try:
            while True:
                tension = self._measure(axis, info)
                self._check_tension_range(gcmd, axis, tension)
                error = target - tension
                if abs(error) <= target * self.tolerance:
                    break
                if total_steps >= 120:
                    raise gcmd.error(
                        "%s belt is still %s after automatic adjustment. "
                        "Measured %.1f N, target %.1f N. %s"
                        % (axis, "too loose" if error > 0 else "too tight",
                           tension, target, MANUAL_GUIDE))
                if (previous_error is not None
                        and abs(error) > abs(previous_error) + 2.):
                    raise gcmd.error(
                        "Automatic adjustment stopped because the %s belt "
                        "tension moved farther from the target. %s"
                        % (axis, MANUAL_GUIDE))
                previous_error = error
                steps = min(6, max(1, round(abs(error))), 120 - total_steps)
                position = info["position"] + (steps if error > 0 else -steps)
                if not 0 <= position < 0xffffffff:
                    raise gcmd.error(
                        "Belt %s slider position out of range" % axis)
                move = bytes([int(error > 0.)]) + steps.to_bytes(4, "big")
                try:
                    if self._request(axis, MOVE, move, 5) != move:
                        raise gcmd.error("Move reply did not match the request")
                except self.printer.command_error as exc:
                    self.uncertain_axes.add(axis)
                    info["position"] = None
                    raise gcmd.error(
                        "%s tensioner slider position is unknown after a move. "
                        "Contact Creality support to restore the slider "
                        "reference before retrying."
                        % axis) from exc
                settle = steps * .007 + .15
                self.reactor.pause(self.reactor.monotonic() + settle)
                info["position"] = position
                total_steps += steps
        finally:
            position = info["position"]
            if position != start_position:
                word = (UNSET if position is None
                        else position.to_bytes(4, "big"))
                flash = b"\x03" + word + info["flash_calibration"]
                try:
                    if self._request(axis, WRITE_FLASH, flash, 13) != flash:
                        raise gcmd.error("Unexpected flash acknowledgement")
                except self.printer.command_error as exc:
                    self.uncertain_axes.add(axis)
                    raise gcmd.error(
                        "%s tensioner slider position could not be saved. "
                        "Contact Creality support to restore the slider "
                        "reference before retrying." % axis) from exc
        gcmd.respond_info("Belt %s: %.1f N" % (axis, tension))


def load_config(config):
    return K2BeltTension(config)

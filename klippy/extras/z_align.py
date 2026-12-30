# Copyright (C) 2026  36573259+Jacob10383@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# Ported from Jacob10383/kalico at
# ae3c05e7449bfa6343ae26e9a7fe59dafed14350, klippy/extras/z_align.py.
# Modified for K2 Unlocked Klipper through 2026-12-24.
# Source for these modifications:
# https://github.com/carmanspb/k2-unlocked-klipper
# MCU-assisted Z prep helper for integrated homing.
#
# Coordinates the MCU-side photoelectric bottom alignment (one switch per Z
# motor: two on a K2 Plus, one on a K2 Pro) before final host Z homing. XY
# homing can run while the MCU alignment is active; the post-align bed rise is
# a normal homing move.
#
# Example config with current Python defaults:
# [z_align]
# quick_speed: 30  # mm/s for the MCU-side fast drop into the switches.
# slow_speed: 10  # mm/s for the MCU-side slow settle pass.
# rising_dist: 10  # mm lift between the fast and slow MCU passes.
# safe_dist: 40  # mm max extra one-sided drop after the other switch triggers.
#   These four are real bed mm and mm/s, whether or not the Z driver steps on
#   both edges (z_align converts to pin toggles per driver).
# filter_cnt: 10  # Consecutive switch samples required before accepting a
# trigger.
# timeout: 30  # Seconds allowed for a single MCU z_align attempt.
# retries: 5  # Max MCU retry attempts before aborting.
# retry_tolerance: 10  # Allowed left/right mismatch in MCU-reported steps.
# endstop_pin_z: PA15, PA8  # Bottom photoelectric switch pins, one per Z
# motor.
# zd_up: 0  # Direction level that moves Z away from the switches.
# zes_untrig: 1  # Logic level reported by an untriggered switch.
# rise_end_z: 10  # Z coordinate where the monitored rise ends.
# rise_speed: 50  # mm/s for that long post-align rise.
# temp_rise_max_z_accel: 200  # Temporary accel cap for the post-align rise.
# zmax: 350  # Logical Z coordinate after MCU bottom-switch alignment: the
#   printer's nominal height, at or above which every unit's switch sits.
#
# Once the nozzle has homed Z, z_align measures where the bottom switch is and
# moves Klipper's Z limit by the same amount: [stepper_z] position_max +
# (measured switch - zmax). position_max is therefore set as zmax plus the
# travel allowed past the switch (at most MAX_PAST_SWITCH).
#
from contextlib import ExitStack
import logging
import math

import chelper
import mcu

from .motor_control import MOTOR_COMMAND_TIMEOUT


def _klog(msg, *args, level=logging.info):
    level("z_align: " + msg, *args)


POLL_INTERVAL = 0.010
TEMP_RISE_MAX_Z_VELOCITY = 100.0
TEMP_RISE_MAX_Z_ACCEL = 200.0
STARTUP_RISE_PRIME_MAX_DIST = 0.1
STARTUP_RISE_PRIME_SPEED = 10.0
# A measured bottom switch further than this from zmax is a bad measurement.
MAX_BOTTOM_FROM_ZMAX = 15.0
# Most Z travel allowed past the measured switch, whatever position_max says.
MAX_PAST_SWITCH = 2.5
MAX_TILT_BIAS = 1.0


class RiseFan:
    def __init__(self, toolhead, fan, height):
        self.toolhead = toolhead
        self.fan = fan
        self.height = height
        self.start_time = None
        self.previous_speed = None

    def _crossing_time(self, start):
        # A single vertical drip move has up to three trapezoid phases.
        ffi, lib = chelper.get_ffi()
        phases = ffi.new("struct pull_move[3]")
        count = lib.trapq_extract_old(self.toolhead.get_trapq(), phases,
                                      3, start, 1.e30)
        # Newest first. Solve distance = v*t + a*t*t/2 in the
        # crossing phase, including triangular and speed-limited moves.
        for i in range(count):
            phase = phases[i]
            if phase.z_r >= 0. or phase.start_z < self.height:
                continue
            distance = (self.height - phase.start_z) / phase.z_r
            v = phase.start_v
            end_v = math.sqrt(max(0., v*v + 2.*phase.accel*distance))
            dt = 2.*distance / (v + end_v) if distance else 0.
            if dt <= phase.move_t + 1.e-8:
                return phase.print_time + dt
        return None

    def flush(self, flush_time, step_time):
        if self.previous_speed is not None:
            return
        start = self.toolhead.motion_queuing.check_drip_timing()
        if start is None:
            return
        if self.start_time is None:
            self.start_time = self._crossing_time(start)
        # Only commit PWM with the segment containing the crossing.
        if self.start_time is not None and step_time >= self.start_time:
            now = self.toolhead.printer.get_reactor().monotonic()
            speed = self.fan.get_status(now)["speed"]
            self.previous_speed = min(1., speed / self.fan.max_power)
            self.fan.set_speed(1., self.start_time)

    def restore(self):
        if self.previous_speed is not None:
            self.fan.set_speed_from_command(self.previous_speed)


class ZAlignNullEndstop:
    def __init__(self, steppers, reactor):
        self._steppers = tuple(steppers)
        self._reactor = reactor

    def get_steppers(self):
        return list(self._steppers)

    def home_start(
        self, print_time, sample_time, sample_count, rest_time, triggered=True
    ):
        return self._reactor.completion()

    def home_wait(self, home_end_time):
        return 0.0

    def query_endstop(self, print_time):
        return False


class BottomGuard:
    """Any bottom switch stops every Z motor on the main MCU."""
    def __init__(self, printer, main_mcu, pins, untriggered):
        self.printer = printer
        self.dispatch = mcu.TriggerDispatch(main_mcu)
        self.inputs = []
        for desc in pins:
            pin = printer.lookup_object("pins").parse_pin(
                desc, can_pullup=True, can_invert=True)
            if pin["chip"] is not main_mcu or pin["invert"]:
                raise printer.config_error(
                    "Use main MCU bottom pins and zes_untrig for polarity")
            pin["invert"] = untriggered
            self.inputs.append(mcu.MCU_endstop(main_mcu, pin, self.dispatch))

    def get_steppers(self):
        return self.dispatch.get_steppers()

    def reset_steppers(self, print_time):
        # All inputs share one dispatch, including its stepper reset.
        self.inputs[0].reset_steppers(print_time)

    def read(self, print_time):
        return tuple(pin.query_endstop(print_time) for pin in self.inputs)

    def home_start(self, print_time, sample_time, sample_count, rest_time,
                   triggered=True):
        completion = self.dispatch.start(print_time)
        try:
            for pin in self.inputs:
                pin.arm(print_time, sample_time, sample_count, rest_time,
                        triggered)
        except Exception:
            self._stop()
            raise
        return completion

    def _stop(self):
        try:
            with ExitStack() as cleanup:
                for pin in self.inputs:
                    cleanup.callback(pin.disarm)
        finally:
            result = self.dispatch.stop()
        return result

    def home_wait(self, home_end_time):
        try:
            self.dispatch.wait_end(home_end_time)
        finally:
            result = self._stop()
        if result == mcu.MCU_trsync.REASON_PAST_END_TIME:
            return 0.
        if result != mcu.MCU_trsync.REASON_ENDSTOP_HIT:
            raise self.printer.command_error("Bottom switch guard failed")
        # Only the halt position matters. No switch coordinate is learned.
        return home_end_time


class ZAlign:
    def __init__(self, config):
        self.config = config
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self._tilt_bias = config.getfloat("tilt_bias", None,
                                          minval=-MAX_TILT_BIAS,
                                          maxval=MAX_TILT_BIAS)
        self.endstop_pin_z = config.getlist("endstop_pin_z", ("PA15", "PA8"))
        if len(self.endstop_pin_z) not in (1, 2):
            raise config.error("z_align requires one or two bottom switches")
        if config.getsection("printer").get("kinematics") != "corexy":
            raise config.error("K2 z_align requires corexy kinematics")
        self.zd_up = config.getint("zd_up", 0, minval=0, maxval=1)
        self.zes_untrig = config.getint("zes_untrig", 1, minval=0, maxval=1)
        self.fast_drop_speed = config.getfloat("quick_speed", 30.0, above=0.0)
        self.settle_drop_speed = config.getfloat("slow_speed", 10.0, above=0.0)
        self.mcu_rising_dist = config.getfloat("rising_dist", 10.0, above=0.0)
        self.mcu_filter_count = config.getint(
            "filter_cnt", 10, minval=1, maxval=255
        )
        self.retries = config.getint("retries", 5, minval=1)
        self.retry_tolerance = config.getint("retry_tolerance", 10, minval=0)
        self.rise_speed = config.getfloat("rise_speed", 50.0, above=0.0)
        self.rise_slow_start_z = config.getfloat(
            "rise_slow_start_z", None, above=0.0)
        self.rise_slow_speed = config.getfloat(
            "rise_slow_speed", self.rise_speed * 0.5, above=0.0)
        self.blow_bed = config.getboolean("blow_bed", False)
        self.blow_bed_start_z = config.getfloat(
            "blow_bed_start_z", 60.0, above=0.0)
        self.temp_rise_max_z_accel = config.getfloat(
            "temp_rise_max_z_accel", TEMP_RISE_MAX_Z_ACCEL, above=0.0
        )
        self.safe_dist = config.getfloat("safe_dist", 40.0, above=0.0)
        self.timeout = config.getfloat("timeout", 30.0, above=0.0)
        self.zmax = config.getfloat("zmax", 350.0, above=0.0)
        self.rise_end_z = config.getfloat(
            "rise_end_z", None, above=0., below=self.zmax)
        if self.rise_end_z is None:
            # Preserve the distance and repeat-home floor of legacy profiles.
            self.rise_distance = config.getfloat(
                "rise_distance", 340., above=0.)
        else:
            if config.get("rise_distance", None) is not None:
                raise config.error(
                    "Specify only one of rise_end_z or rise_distance")
            self.rise_distance = self.zmax - self.rise_end_z
        for name in ("fast_drop_speed", "settle_drop_speed", "mcu_rising_dist",
                     "rise_distance", "rise_speed", "rise_slow_start_z",
                     "rise_slow_speed", "blow_bed_start_z",
                     "temp_rise_max_z_accel",
                     "safe_dist", "timeout", "zmax"):
            if name == "rise_slow_start_z" and self.rise_slow_start_z is None:
                continue
            if not math.isfinite(getattr(self, name)):
                raise config.error(
                    "z_align distances and speeds must be finite")
        self._toolhead = None
        self._z_align_query_cmd = None
        self._z_align_force_stop_cmd = None
        self._main_mcu = mcu.get_printer_mcu(self.printer, "mcu")
        self._oidz = self._main_mcu.create_oid()
        self._main_mcu.register_config_callback(self._build_config)
        self._unmanaged_z_pins = {}
        managed_axes = {
            axis.strip() for axis in config.getsection("motor_control")
            .get("motor_axes").lower().split(",")
        }
        if len(self.endstop_pin_z) == 1 and "z" not in managed_axes:
            pins = self.printer.lookup_object("pins")
            stepper_z = config.getsection("stepper_z")
            for kind in ("step", "dir"):
                desc = stepper_z.get(kind + "_pin")
                pins.allow_multi_use_pin(desc.lstrip("!^~"))
                pin = pins.setup_pin("digital_out", desc)
                invert = pins.parse_pin(desc, can_invert=True)["invert"]
                pin.setup_max_duration(0.0)
                pin.setup_start_value(invert, invert)
                self._unmanaged_z_pins[kind] = (pin, invert)
        self._safety_endstop = None
        safety_pin = config.get("safety_endstop_pin", None)
        if safety_pin is not None:
            if safety_pin.startswith("prtouch:"):
                self.printer.load_object(config, "prtouch")
            self._safety_endstop = self.printer.lookup_object("pins").setup_pin(
                "endstop", safety_pin)
            self.printer.register_event_handler(
                "klippy:mcu_identify", self._attach_safety_steppers)
        self._service_drop = None
        self._step_distance = None
        self._z_align_status = {}
        self._status_subscription = None
        self._state = "idle"
        self._error = None
        self._phase_deadline = None
        self._prepared_zmax = None
        self._target_z = None
        self._logical_z_applied = False
        self._settle_attempt = 0
        self._last_retry_delta_mm = 0.0
        self._last_retry_delta_steps = 0
        self._z_tilt = None
        self._learn_delta = None
        self._bottom_anchor = None
        self._toggles_per_step = 2
        self.endstop_pin_status = [0] * min(len(self.endstop_pin_z), 8)
        self.pin_len = min(len(self.endstop_pin_z), 8)
        self._timer = self.reactor.register_timer(
            self._handle_timer, self.reactor.NEVER
        )
        buttons = self.printer.load_object(config, "buttons")
        buttons.register_buttons(self.endstop_pin_z, self._button_handler)
        self._bottom_guard = BottomGuard(
            self.printer, self._main_mcu, self.endstop_pin_z, self.zes_untrig)
        self.printer.register_event_handler(
            "klippy:connect", self._handle_connect
        )
        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        self.printer.register_event_handler(
            "klippy:shutdown", self._handle_shutdown
        )
        self.printer.register_event_handler(
            "stepper_enable:motor_off", self._handle_motor_off
        )
        self.printer.register_event_handler(
            "gcode:request_restart", self._handle_request_restart
        )
        # Homing (G28, HOME_Z_PRECISE) resets the Z limit to the rail range.
        self.printer.register_event_handler(
            "toolhead:set_position", self.apply_measured_z_limit
        )

    def _build_config(self):
        config_z_align = "config_z_align oid=%d" % (self._oidz,)
        self._main_mcu.add_config_cmd(config_z_align)
        pins = self.printer.lookup_object("pins")
        reference_dir = pins.parse_pin(
            self.config.getsection("stepper_z").get("dir_pin"),
            can_invert=True)["invert"]
        for stepper_index, endstop_pin in enumerate(self.endstop_pin_z):
            section_name = (
                "stepper_z"
                if stepper_index == 0
                else "stepper_z%d" % (stepper_index,)
            )
            section = self.config.getsection(section_name)
            pins = self.printer.lookup_object("pins")
            descriptions = (section.get("step_pin"), section.get("dir_pin"),
                            endstop_pin)
            parsed = [pins.parse_pin(desc, can_invert=True, can_pullup=True)
                      for desc in descriptions]
            if any(pin["chip"] is not self._main_mcu for pin in parsed):
                raise self.printer.config_error(
                    "z_align pins must belong to the main MCU")
            if parsed[0]["invert"]:
                raise self.printer.config_error(
                    "z_align requires non-inverted STEP pins")
            direction = self.zd_up ^ reference_dir ^ parsed[1]["invert"]
            step_pin, dir_pin, endstop_pin = [pin["pin"] for pin in parsed]
            config_z_align_add = (
                "config_z_align_add oid=%d z_indx=%d zs_pin=%s zd_pin=%s "
                "zd_up=%d zes_pin=%s zes_untrig=%d"
                % (
                    self._oidz,
                    stepper_index,
                    step_pin,
                    dir_pin,
                    direction,
                    endstop_pin,
                    self.zes_untrig,
                )
            )
            self._main_mcu.add_config_cmd(config_z_align_add)
            _klog(
                "config_z_align_add oid=%d z_indx=%d zs_pin=%s "
                "zd_pin=%s zd_up=%d zes_pin=%s zes_untrig=%d",
                self._oidz,
                stepper_index,
                step_pin,
                dir_pin,
                direction,
                endstop_pin,
                self.zes_untrig,
            )

    def get_switch_states(self, state):
        return [
            ((state >> i) & 1) ^ self.zes_untrig for i in range(self.pin_len)
        ]

    def _button_handler(self, _eventtime, state):
        self.endstop_pin_status = self.get_switch_states(state)

    def _handle_connect(self):
        self._toolhead = self.printer.lookup_object("toolhead")
        if self._status_subscription is not None:
            self._status_subscription.unregister()
        self._status_subscription = self._main_mcu.register_serial_response(
            self._handle_z_align_status,
            "z_align_status oid=%c flag=%i deltaError1=%i",
            self._oidz,
        )
        self._z_align_query_cmd = self._main_mcu.lookup_command(
            "query_z_align oid=%c enable=%c quickSpeed=%u slowSpeed=%u"
            " risingDist=%u filterCnt=%c safeDist=%u"
        )
        self._z_align_force_stop_cmd = self._main_mcu.lookup_command(
            "z_align_force_stop oid=%c", cq=None
        )
        steppers = {
            stepper.get_name(): stepper
            for stepper in self._toolhead.get_kinematics().get_steppers()
        }
        stepper_z = steppers.get("stepper_z")
        if stepper_z is None:
            raise self.printer.config_error(
                "z_align requires the stepper_z object"
            )
        self._step_distance = stepper_z.get_step_dist()
        z_steppers = self._z_steppers()
        if len(z_steppers) != len(self.endstop_pin_z) or any(
            abs(stepper.get_step_dist() - self._step_distance) > 1.0e-12
            for stepper in z_steppers
        ):
            raise self.printer.config_error(
                "z_align requires one Z motor per bottom switch, with equal"
                " step distance"
            )
        for stepper in z_steppers:
            self._bottom_guard.dispatch.add_stepper(stepper)
        motor = self.printer.lookup_object("motor_control")
        if len(z_steppers) == 2 and not {"z", "z1"}.issubset(
            motor.kinematic_axes
        ):
            raise self.printer.config_error(
                "z_align requires motor_control to manage Z and Z1")
        self._reset_runtime()

    def _read_toggles_per_step(self):
        # The MCU z_align routine toggles each step pin itself. A driver that
        # steps on both edges moves one step per toggle; otherwise it takes
        # two toggles (a full pulse) per step.
        modes = {
            stepper.get_name(): bool(stepper.get_pulse_duration()[1])
            for stepper in self._z_steppers()
        }
        if len(set(modes.values())) > 1:
            raise self.printer.config_error(
                "z_align needs every Z stepper in the same step mode: %s"
                % (modes,)
            )
        both_edges = all(modes.values())
        _klog(
            "Z steppers step on %s (%s)",
            "both edges" if both_edges else "one edge",
            ", ".join(sorted(modes)),
        )
        return 1 if both_edges else 2

    def _attach_safety_steppers(self):
        toolhead = self.printer.lookup_object("toolhead")
        endstop = self._safety_endstop
        for stepper in toolhead.get_kinematics().get_steppers():
            if stepper.is_active_axis("z"):
                if stepper not in endstop.get_steppers():
                    endstop.add_stepper(stepper)

    def _check_monitor_support(self):
        if getattr(self, "_safety_endstop", None) is not None:
            return
        from .probe import HomingViaProbeHelper
        endstops = self._toolhead.get_kinematics().rails[2].get_endstops()
        if any(isinstance(endstop, HomingViaProbeHelper)
               for endstop, name in endstops):
            pprobe = self.printer.lookup_object("probe")
            if not callable(getattr(pprobe, "start_endstop_monitoring", None)):
                raise self.printer.config_error(
                    "z_align needs a probe with endstop monitoring or an "
                    "explicit safety_endstop_pin")

    def _handle_ready(self):
        self._check_monitor_support()
        enables = self.printer.lookup_object("stepper_enable")
        for stepper in self._z_steppers():
            enables.lookup_enable(stepper.get_name()).register_state_callback(
                self._z_enable_changed)
        self._toggles_per_step = self._read_toggles_per_step()
        try:
            self._install_tilt_learning()
        except Exception:
            self._z_tilt = None
            _klog(
                "learned Z-tilt setup failed; continuing without it",
                level=logging.exception,
            )

    def _install_tilt_learning(self):
        z_tilt = self.printer.lookup_object("z_tilt", None)
        if z_tilt is None or len(z_tilt.z_helper.z_steppers) != 2:
            return
        original_finalize = z_tilt.probe_helper.finalize_callback
        original_adjust = z_tilt.z_helper.adjust_steppers

        def finalize(positions):
            try:
                result = original_finalize(positions)
            except Exception:
                self._learn_delta = None
                raise
            if self._learn_delta is not None and z_tilt.z_status.applied:
                learned = (self._tilt_bias or 0.0) + self._learn_delta
                self._learn_delta = None
                self._save_tilt_bias(learned)
            return result

        def adjust(adjustments, speed):
            result = original_adjust(adjustments, speed)
            if self._learn_delta is not None:
                try:
                    self._learn_delta += float(adjustments[1]) - float(
                        adjustments[0]
                    )
                except Exception:
                    self._learn_delta = None
                    _klog(
                        "discarding invalid Z-tilt learning data",
                        level=logging.exception,
                    )
            return result

        z_tilt.probe_helper.finalize_callback = finalize
        z_tilt.z_helper.adjust_steppers = adjust
        self._z_tilt = z_tilt

    def _z_enable_changed(self, print_time, enabled):
        if not enabled:
            self._handle_motor_off()

    def _handle_motor_off(self, *_args):
        self._service_drop = None
        if self._state == "prepared":
            self._reset_runtime()
        self._learn_delta = None
        self._bottom_anchor = None

    def _save_tilt_bias(self, value):
        try:
            value = round(float(value), 6)
            if not math.isfinite(value) or abs(value) > MAX_TILT_BIAS:
                raise ValueError("learned bias outside +/-%.1fmm" %
                                 MAX_TILT_BIAS)
            configfile = self.printer.lookup_object("configfile")
            pending = configfile.get_status(self.reactor.monotonic())[
                "save_config_pending_items"]
            staged_bias = (pending.get("z_align") or {}).get("tilt_bias")
            if value == self._tilt_bias and staged_bias is None:
                return
            other_pending = any(
                section != "z_align" or any(
                    option != "tilt_bias" for option in (options or {}))
                for section, options in pending.items())
            configfile.set("z_align", "tilt_bias", "%.6f" % value)
            self._tilt_bias = value
            if other_pending:
                _klog("Z-tilt bias staged; automatic save deferred because "
                      "other calibration is pending")
                return
            self.gcode.run_script_from_command("SAVE_CONFIG RESTART=0")
            _klog("learned Z-tilt bias %.6fmm", value)
        except Exception:
            _klog("unable to save learned Z-tilt bias",
                  level=logging.exception)

    def _apply_tilt_bias(self):
        if self._z_tilt is None:
            return False
        if self._tilt_bias:
            self._z_tilt.z_helper.adjust_steppers(
                [0.0, self._tilt_bias], self.settle_drop_speed
            )
            self._toolhead.wait_moves()
        self._learn_delta = 0.0
        return self._tilt_bias is not None

    def _handle_z_align_status(self, params, source="callback"):
        self._z_align_status = dict(params)

    def _handle_request_restart(self, _print_time):
        self._learn_delta = None
        self._bottom_anchor = None
        self._reset_runtime()

    def _handle_shutdown(self):
        self.reactor.update_timer(self._timer, self.reactor.NEVER)
        self._reset_runtime()

    def _reset_runtime(self):
        self._state = "idle"
        self._error = None
        self._phase_deadline = None
        self._prepared_zmax = None
        self._target_z = None
        self._logical_z_applied = False
        self._settle_attempt = 0
        self._last_retry_delta_mm = 0.0
        self._last_retry_delta_steps = 0
        self._z_align_status = {}

    def _say(self, msg):
        _klog("%s", msg)
        try:
            self.gcode.respond_info("Z prep: %s" % (msg,))
        except Exception:
            _klog("failed to echo console message", level=logging.exception)

    def _request_homing_abort(self, reason):
        homing = self.printer.lookup_object("homing")
        if not homing.has_active_homing_session():
            return
        homing.request_homing_abort(
            reason=reason, detail={"source": "z_align"}, abort_z_align=False
        )

    def _ensure_ready(self):
        if self.printer.is_shutdown():
            raise self.printer.command_error(
                "Z_ALIGN unavailable after shutdown")
        if self._toolhead is None:
            raise self.printer.command_error("Z_ALIGN is not connected")
        if (
            self._z_align_query_cmd is None
            or self._z_align_force_stop_cmd is None
        ):
            raise self.printer.command_error(
                "Z_ALIGN MCU path is not connected"
            )

    def _is_toolhead_z_homed(self):
        if self._toolhead is None:
            return False
        try:
            eventtime = self.reactor.monotonic()
            homed_axes = (
                self._toolhead.get_kinematics()
                .get_status(eventtime)
                .get("homed_axes", "")
            )
        except Exception:
            _klog(
                "failed reading toolhead Z homed state",
                level=logging.exception,
            )
            return False
        return "z" in homed_axes

    def _homing_session_aborted(self):
        homing = self.printer.lookup_object("homing")
        return bool(homing.is_homing_session_aborted())

    def _get_homing_abort_reason(self):
        homing = self.printer.lookup_object("homing")
        return homing.motor_fault_abort_reason

    def _z_protection_active(self):
        motor_control = self.printer.lookup_object("motor_control")
        managed_z = set(motor_control.kinematic_axes).intersection(("z", "z1"))
        if not managed_z:
            return False
        try:
            result = motor_control.query_kinematic_protection_status(
                data=11, timeout=MOTOR_COMMAND_TIMEOUT
            )
        except Exception as err:
            _klog(
                "failed querying Z protection before logical Z apply",
                level=logging.exception,
            )
            raise self.printer.command_error(
                "Z prep could not verify Z motor protection state: %s" % (err,)
            )
        if self._homing_session_aborted():
            raise self.printer.command_error(
                self._get_homing_abort_reason() or "Z alignment cancelled")
        return any(bool(result.get(axis, {}).get("has_error"))
                   for axis in managed_z)

    def _calc_speed_ticks(self, speed):
        # Ticks between step-pin toggles.
        mcu_freq = self._main_mcu.get_constant_float("CLOCK_FREQ")
        return max(
            1,
            int(
                (self._step_distance / speed)
                * mcu_freq
                / self._toggles_per_step
            ),
        )

    def _calc_distance_steps(self, distance):
        # Step-pin toggles for a distance (the MCU counts toggles).
        return max(
            1, int(distance / self._step_distance) * self._toggles_per_step
        )

    def _toggles_to_mm(self, toggles):
        return toggles * (self._step_distance or 0.0) / self._toggles_per_step

    def _enable_z_align_steppers(self):
        # Returns the reactor time at which the enable pins take effect.
        stepper_enable = self.printer.lookup_object("stepper_enable", None)
        if stepper_enable is None or not hasattr(
            stepper_enable, "set_motors_enable"
        ):
            raise self.printer.command_error(
                "Z_ALIGN requires stepper_enable.set_motors_enable"
            )
        did_enable = False
        for stepper_index in range(len(self.endstop_pin_z)):
            stepper_name = (
                "stepper_z"
                if stepper_index == 0
                else "stepper_z%d" % (stepper_index,)
            )
            try:
                if stepper_enable.set_motors_enable([stepper_name], True):
                    did_enable = True
            except Exception as err:
                raise self.printer.command_error(
                    "Z_ALIGN failed enabling %s before MCU z_align: %s"
                    % (stepper_name, err)
                )
        now = self.reactor.monotonic()
        if not did_enable:
            return now
        # Enable is scheduled on the toolhead timeline (~BUFFER_TIME_START
        # ahead when idle); the MCU z_align command runs immediately.
        enable_time = self._toolhead.get_last_move_time()
        lead = enable_time - self._main_mcu.estimated_print_time(now)
        return now + max(0.0, lead)

    def _force_stop_mcu_z_align(self):
        if self._z_align_force_stop_cmd is None:
            return
        try:
            self._z_align_force_stop_cmd.send([self._oidz])
        except Exception:
            _klog("failed to force stop MCU z_align", level=logging.exception)
            self.printer.invoke_shutdown("Could not stop MCU Z alignment")

    def _consume_startup_rise_prime(self):
        homing = self.printer.lookup_object("homing")
        return bool(homing.consume_z_align_rise_startup_prime())

    def _start_mcu_z_align_attempt(self):
        self._ensure_ready()
        if self._homing_session_aborted():
            raise self.printer.command_error("Z alignment cancelled")
        quick_ticks = self._calc_speed_ticks(self.fast_drop_speed)
        slow_ticks = self._calc_speed_ticks(self.settle_drop_speed)
        rising_steps = self._calc_distance_steps(self.mcu_rising_dist)
        safe_steps = self._calc_distance_steps(self.safe_dist)
        if not self._settle_attempt:
            self._settle_attempt = 1
        self._z_align_status = {}
        self._z_align_query_cmd.send([
            self._oidz,
            1,
            quick_ticks,
            slow_ticks,
            rising_steps,
            self.mcu_filter_count,
            safe_steps,
        ])
        self._phase_deadline = self.reactor.monotonic() + self.timeout
        self._state = "mcu_wait"

    def _poll_mcu_z_align(self, eventtime):
        if (
            self._phase_deadline is not None
            and eventtime > self._phase_deadline
        ):
            _klog("timeout waiting status=%s", self._z_align_status)
            self._force_stop_mcu_z_align()
            self._fail(
                "timed out waiting for MCU z_align", request_homing_abort=True
            )
            return self.reactor.NEVER
        status = self._z_align_status
        flag = int(status.get("flag", 0) or 0)
        if flag == 0:
            return eventtime + POLL_INTERVAL
        _klog(
            "MCU z-align attempt %d/%d status=%s",
            self._settle_attempt,
            self.retries,
            status,
        )
        if flag == 2:
            self._force_stop_mcu_z_align()
            if self._settle_attempt >= self.retries:
                self._fail(
                    "MCU z_align reported photoelectric error"
                    " after %d/%d attempts"
                    % (self._settle_attempt, self.retries),
                    request_homing_abort=True,
                )
                return self.reactor.NEVER
            self._say(
                "mcu z_align reported photoelectric error; retrying attempt"
                " %d/%d" % (self._settle_attempt + 1, self.retries)
            )
            self._settle_attempt += 1
            self._phase_deadline = None
            self._state = "mcu_start"
            return self.reactor.NOW
        if flag != 1 or "deltaError1" not in status:
            self._force_stop_mcu_z_align()
            self._fail("invalid MCU z_align status", request_homing_abort=True)
            return self.reactor.NEVER
        delta_steps = int(status["deltaError1"])
        delta_mm = self._toggles_to_mm(delta_steps)
        self._last_retry_delta_steps = delta_steps
        self._last_retry_delta_mm = delta_mm
        tolerance_mm = self._toggles_to_mm(self.retry_tolerance)
        if abs(delta_steps) <= self.retry_tolerance:
            self._say(
                "MCU z-align attempt %d/%d: delta %.4fmm"
                % (self._settle_attempt, self.retries, delta_mm)
            )
            self._phase_deadline = None
            self._restore_z_stepper_pins()
            self._ensure_ready()
            if self._homing_session_aborted():
                raise self.printer.command_error("Z alignment cancelled")
            self._prepared_zmax = self.zmax
            self._target_z = max(0.0, self._prepared_zmax - self.rise_distance)
            self._state = "prepared"
            return self.reactor.NEVER
        if self._settle_attempt >= self.retries:
            self._fail(
                "MCU z-align delta %.4fmm exceeded tolerance %.4fmm"
                " after %d/%d attempts"
                % (delta_mm, tolerance_mm, self._settle_attempt, self.retries),
                request_homing_abort=True,
            )
            return self.reactor.NEVER
        self._settle_attempt += 1
        self._say(
            "MCU z-align attempt %d/%d: delta %.4fmm exceeds tolerance %.4fmm;"
            " retrying attempt %d/%d"
            % (
                self._settle_attempt - 1,
                self.retries,
                delta_mm,
                tolerance_mm,
                self._settle_attempt,
                self.retries,
            )
        )
        self._state = "mcu_start"
        return self.reactor.NOW

    def _restore_z_stepper_pins(self):
        motor = self.printer.lookup_object("motor_control")
        manager = motor.pin_manager
        sequence = []
        for stepper in self._z_steppers():
            axis = stepper.get_name().removeprefix("stepper_")
            if axis not in motor.kinematic_axes:
                # The MCU has driven these pins directly. Restore both to
                # Klipper's tracked state before its next step sequence.
                if axis == "z" and self._unmanaged_z_pins:
                    start = (self._main_mcu.estimated_print_time(
                        self.reactor.monotonic()) + 0.05)
                    deadline = start
                    for index, (kind, level) in enumerate((
                        ("step", 0), ("dir", stepper.get_last_dir_level())
                    )):
                        pin, invert = self._unmanaged_z_pins[kind]
                        deadline = start + index * 0.003
                        pin.set_digital(deadline, level ^ invert)
                    deadline += 0.010
                    while True:
                        now = self.reactor.monotonic()
                        remaining = (deadline -
                                     self._main_mcu.estimated_print_time(now))
                        if remaining <= 0.0:
                            break
                        self.reactor.pause(now + remaining)
                continue
            sequence.extend((
                ("motor_%s_step" % axis, 0),
                ("motor_%s_dir" % axis, stepper.get_last_dir_level()),
            ))
        if sequence:
            manager._schedule_sequence(sequence)

    def _get_z_home_endstops(self, cleanup):
        if getattr(self, "_safety_endstop", None) is not None:
            return [(self._safety_endstop, "z_safety")]
        kin = self._toolhead.get_kinematics()
        rails = getattr(kin, "rails", None)
        if rails is None or len(rails) < 3:
            raise self.printer.command_error(
                "Z prep requires Z rail endstops for safety-monitored rise"
            )
        endstops = rails[2].get_endstops()
        from .probe import HomingViaProbeHelper
        if any(isinstance(endstop, HomingViaProbeHelper)
               for endstop, name in endstops):
            pprobe = self.printer.lookup_object("probe")
            monitor = getattr(pprobe, "start_endstop_monitoring", None)
            if monitor is None:
                raise self.printer.command_error(
                    "The configured probe must support endstop monitoring "
                    "for a safety-monitored Z rise")
            gcmd = self.gcode.create_gcode_command("Z_ALIGN_RISE", "", {})
            endstop = cleanup.enter_context(monitor(gcmd))
            return [(endstop, "probe")]
        return endstops

    def _get_z_limit_snapshot(self):
        kin = self._toolhead.get_kinematics()
        if not hasattr(kin, "max_z_velocity") or not hasattr(
            kin, "max_z_accel"
        ):
            raise self.printer.command_error(
                "Z prep requires kinematics support for"
                " max_z_velocity/max_z_accel"
            )
        return {
            "max_z_velocity": kin.max_z_velocity,
            "max_z_accel": kin.max_z_accel,
        }

    def _apply_temp_z_limits(self):
        kin = self._toolhead.get_kinematics()
        snapshot = self._get_z_limit_snapshot()
        kin.max_z_velocity = TEMP_RISE_MAX_Z_VELOCITY
        kin.max_z_accel = self.temp_rise_max_z_accel
        return snapshot

    def _restore_z_limits(self, snapshot):
        if snapshot is None:
            return
        kin = self._toolhead.get_kinematics()
        kin.max_z_velocity = snapshot["max_z_velocity"]
        kin.max_z_accel = snapshot["max_z_accel"]

    def _fail(self, msg, request_homing_abort=False):
        self._say(msg)
        self._error = msg
        self._state = "error"
        self.invalidate_homing_state()
        if request_homing_abort:
            self._request_homing_abort(msg)

    def _handle_timer(self, eventtime):
        try:
            while True:
                if self._state == "mcu_start":
                    self._start_mcu_z_align_attempt()
                    continue
                if self._state == "mcu_wait":
                    return self._poll_mcu_z_align(eventtime)
                return self.reactor.NEVER
        except Exception:
            _klog("crashed", level=logging.exception)
            self._force_stop_mcu_z_align()
            self._fail("crashed; check klippy.log", request_homing_abort=True)
            return self.reactor.NEVER

    def is_active(self):
        return self._state in (
            "mcu_start",
            "mcu_wait",
            "prepared",
            "blocking_rise",
        )

    def bottom_prepared(self):
        return (self._state == "prepared" and self._prepared_zmax is not None
                and not self._z_protection_active())

    def needs_prep(self):
        return not self._is_toolhead_z_homed()

    def _read_bottom(self, homing):
        # Buttons report changes only. Query each GPIO directly at rest.
        print_time = self._toolhead.get_last_move_time()
        first = self._bottom_guard.read(print_time)
        self.reactor.pause(self.reactor.monotonic() + POLL_INTERVAL)
        second = self._bottom_guard.read(print_time)
        homing._check_homing_cancelled()
        if (first != second or len(first) != len(self.endstop_pin_z)
                or any(value not in (0, 1) for value in first)):
            raise self.printer.command_error("Unstable bottom switch readings")
        return first

    def _service_position(self, distance):
        # A relative drop gives clearance, never an absolute Z reference.
        return (distance, tuple(s.get_mcu_position()
                                for s in self._z_steppers()))

    def verified_service_clearance(self, minimum):
        """Cached clearance evidence; never query hardware from get_status."""
        record = self._service_drop
        if record is None or record[0] < minimum:
            return False
        if self._state not in ("idle", "prepared"):
            return False
        motor = self.printer.lookup_object("motor_control", None)
        return (motor is not None and motor.is_ready
                and record == self._service_position(record[0]))

    def prepare_xy_clearance(self, distance, reuse=False):
        """Establish a gap for an idle XY home without referencing Z."""
        try:
            self._prepare_xy_clearance(distance, reuse)
        except Exception:
            self._service_drop = None
            raise

    def _prepare_xy_clearance(self, distance, reuse):
        from .homing import HomingMove
        self._ensure_ready()
        homing = self.printer.lookup_object("homing")
        motor = self.printer.lookup_object("motor_control")
        if (not homing.has_active_homing_session() or not motor.is_ready
                or self._state not in ("idle", "prepared")
                or self._is_toolhead_z_homed() or self._z_protection_active()):
            raise self.printer.command_error(
                "Cannot verify bed clearance for XY movement. "
                "Check for obstructions and home all axes before retrying.")
        toolhead = self._toolhead
        toolhead.wait_moves()
        switches = self._read_bottom(homing)
        if all(switches):
            self._service_drop = self._service_position(self.zmax)
            return
        if (reuse and not any(switches) and self._state == "idle"
                and self._service_drop == self._service_position(distance)):
            return
        self.invalidate_homing_state()
        if not any(switches):
            kin = toolhead.get_kinematics()
            if (not math.isfinite(distance) or not 0. < distance < self.zmax
                    or len(self._bottom_guard.get_steppers()) != len(switches)):
                raise self.printer.command_error("Invalid guarded Z clearance")
            # A host restart may leave direction flags from a prior move.
            self._bottom_guard.reset_steppers(toolhead.get_last_move_time())
            homing._check_homing_cancelled()
            original = list(toolhead.get_position())
            start = original[:]
            start[2] = 0.
            target = start[:]
            target[2] = distance
            move = HomingMove(self.printer, [(self._bottom_guard, "bottom")],
                              toolhead)
            try:
                toolhead.set_position(start, homing_axes="z")
                move.homing_move(target, kin.max_z_velocity, probe_pos=True,
                                 check_triggered=False)
                toolhead.wait_moves()
            finally:
                kin.clear_homing_state("z")
                toolhead.set_position(original)
            homing._check_homing_cancelled()
            if self._z_protection_active():
                raise self.printer.command_error(
                    "Z protection during XY clearance")
            switches = self._read_bottom(homing)
            if all(switches):
                self._service_drop = self._service_position(self.zmax)
                return
            if not any(switches):
                if move.triggered_endstops:
                    raise self.printer.command_error(
                        "Bottom switch did not stay active")
                # Check the MCU counters for each side before allowing XY.
                positions = move.stepper_positions
                if len(positions) != len(switches) or any(
                        abs((sp.halt_pos - sp.start_pos) * self._step_distance
                            - distance) > self._step_distance
                        for sp in positions):
                    raise self.printer.command_error(
                        "Incomplete Z clearance move")
                self._service_drop = self._service_position(distance)
                return
        # One side of a dual-Z bed is down. Only the alignment routine
        # can move the other side independently.
        self.start_prepare()
        self.wait_prepare_complete()
        self._service_drop = self._service_position(self.zmax)

    def start_prepare(self):
        self._ensure_ready()
        if self._is_toolhead_z_homed():
            return False
        homing = self.printer.lookup_object("homing")
        if not homing.has_active_homing_session():
            raise self.printer.command_error(
                "Z preparation requires a managed homing session"
            )
        motor = self.printer.lookup_object("motor_control")
        if not motor.is_ready or self._z_protection_active():
            raise self.printer.command_error("Z motors are not ready")
        if self._state in ("prepared", "mcu_start", "mcu_wait"):
            homing._check_homing_cancelled()
            return False
        if self._state not in ("idle", "error"):
            raise self.printer.command_error("Z prep is already running")
        self._toolhead.wait_moves()
        homing._check_homing_cancelled()
        self.invalidate_homing_state()
        self._reset_runtime()
        start_time = self._enable_z_align_steppers()
        if self._homing_session_aborted():
            self.printer.lookup_object("stepper_enable").motor_off()
            raise self.printer.command_error("Z preparation cancelled")
        self._state = "mcu_start"
        self.reactor.update_timer(self._timer, start_time)
        return True

    def wait_prepare_complete(self):
        if self._is_toolhead_z_homed():
            return {
                "skipped": True,
                "z_known": self._is_toolhead_z_homed(),
            }
        self._ensure_ready()
        while True:
            if self._state == "prepared":
                return {
                    "prepared_zmax": self._prepared_zmax,
                    "target_z": self._target_z,
                    "delta_steps": self._last_retry_delta_steps,
                    "delta_mm": self._last_retry_delta_mm,
                    "skipped": False,
                    "z_known": self._is_toolhead_z_homed(),
                }
            if self._state == "error":
                raise self.printer.command_error(
                    self._error or "Z prep failed"
                )
            if self._state == "idle":
                raise self.printer.command_error(
                    "Z prep was not started before wait_prepare_complete"
                )
            eventtime = self.reactor.monotonic()
            self.reactor.pause(eventtime + 0.100)

    def _z_steppers(self):
        return list(self._toolhead.get_kinematics().rails[2].get_steppers())

    def validate_reference_frame(self, frame):
        try:
            values = [float(value) for value in frame]
            steppers = self._z_steppers()
            z_min, z_max = self._toolhead.get_kinematics().rails[2].get_range()
            z_max = max(z_max, self.zmax + MAX_BOTTOM_FROM_ZMAX)
            if not values or len(values) != len(steppers):
                raise ValueError("expected one position per Z stepper")
            if not all(math.isfinite(value) for value in values):
                raise ValueError("non-finite Z position")
            if min(values) < z_min or max(values) > z_max:
                raise ValueError("Z position outside configured range")
            if max(values) - min(values) > (
                MAX_TILT_BIAS + max(s.get_step_dist() for s in steppers)
            ):
                raise ValueError("Z differential exceeds limit")
            return values
        except Exception as err:
            raise self.printer.command_error(
                "Invalid Z reference frame: %s" % err
            )

    def _record_bottom_anchor(self):
        try:
            self._bottom_anchor = [
                stepper.get_mcu_position() for stepper in self._z_steppers()
            ]
        except Exception:
            self._bottom_anchor = None
            _klog("unable to capture PLR Z anchor", level=logging.exception)

    def measured_bottom_z(self):
        """Where the bottom switch is in the homed Z frame (the lower of the
        Z steppers' anchors), or None before Z is homed against it."""
        if not self._is_toolhead_z_homed():
            return None
        frame = self.capture_reference_frame()
        return min(frame) if frame else None

    def apply_measured_z_limit(self):
        """Move Klipper's Z limit to this unit's switch: position_max +
        (measured switch - zmax), with at most MAX_PAST_SWITCH past it. Runs
        on every toolhead set_position, so it follows homing and frame
        restores; unhoming Z clears it."""
        bottom = self.measured_bottom_z()
        if bottom is None:
            return None
        if abs(bottom - self.zmax) > MAX_BOTTOM_FROM_ZMAX:
            _klog(
                "measured bottom switch at Z %.3f is more than %.0f mm from "
                "zmax %.3f; keeping the configured Z limit",
                bottom,
                MAX_BOTTOM_FROM_ZMAX,
                self.zmax,
                level=logging.warning,
            )
            return None
        kin = self._toolhead.get_kinematics()
        z_min, z_max = kin.rails[2].get_range()
        lo, hi = kin.limits[2]
        if lo > hi:
            return None
        limit = bottom + min(z_max - self.zmax, MAX_PAST_SWITCH)
        if abs(hi - limit) > 1.0e-9:
            kin.limits[2] = (lo, limit)
            _klog("bottom switch at Z %.3f; Z limit %.3f", bottom, limit)
        return limit

    def capture_reference_frame(self):
        if self._bottom_anchor is None or not self._logical_z_applied:
            return None
        try:
            return self.validate_reference_frame([
                stepper.mcu_to_commanded_position(anchor)
                for stepper, anchor in zip(
                    self._z_steppers(), self._bottom_anchor
                )
            ])
        except Exception:
            return None

    def _apply_reference_frame(self, frame):
        values = self.validate_reference_frame(frame)
        common = max(values)
        adjustments = [common - value for value in values]
        adjusted = max(adjustments) > 1.0e-9
        if adjusted:
            if self._z_tilt is None:
                raise self.printer.command_error(
                    "Z reference restore requires z_tilt"
                )
            self._z_tilt.z_helper.adjust_steppers(
                adjustments, self.settle_drop_speed
            )
            self._toolhead.wait_moves()
        restored = self.capture_reference_frame()
        if restored is None or any(
            abs(actual - expected) > stepper.get_step_dist() * 1.5
            for actual, expected, stepper in zip(
                restored, values, self._z_steppers()
            )
        ):
            raise self.printer.command_error(
                "Z reference restore did not verify"
            )
        return adjusted

    def _rise_fan(self, start_z, target_z):
        if not self.blow_bed or not target_z < self.blow_bed_start_z <= start_z:
            return None
        auxiliary = self.printer.lookup_object(
            "fan_generic auxiliary_fan", None)
        if auxiliary is None:
            raise self.printer.command_error(
                "BLOW_BED requires fan_generic auxiliary_fan")
        return RiseFan(self._toolhead, auxiliary.fan, self.blow_bed_start_z)

    def _rise_move(self, move, start_z, target, speed, monitored, blower):
        with ExitStack() as callbacks:
            if blower and start_z >= blower.height >= target[2]:
                queue = self._toolhead.motion_queuing
                queue.register_flush_callback(blower.flush)
                callbacks.callback(queue.unregister_flush_callback,
                                   blower.flush)
            # A safety trip is not a home at the planned destination.
            # Keep the actual halt coordinate for the abort and diagnostics.
            move.homing_move(target, speed, probe_pos=monitored,
                             triggered=monitored, check_triggered=False)
        if monitored and move.triggered_endstops:
            _klog(
                "rise safety trip: start=%.3f target=%.3f halt=%.3f "
                "endstops=%s cached_bottom_switches=%s",
                start_z, target[2], self._toolhead.get_position()[2],
                move.triggered_endstops, self.endstop_pin_status,
                level=logging.warning,
            )

    def _known_rise_stage(self, endstops, pos, height, speed, blower):
        from .homing import HomingMove
        target = list(pos)
        target[2] = height
        move = HomingMove(self.printer, endstops, self._toolhead)
        self._rise_move(move, pos[2], target, speed, True, blower)
        if move.triggered_endstops:
            raise self.printer.command_error(
                "Z endstop triggered during bed rise")
        if self._homing_session_aborted() or self._z_protection_active():
            raise self.printer.command_error("Bed rise aborted")

    def perform_known_z_rise(self, target_z, before_move=None,
                             center_head=None, *, blow_off=True):
        """Monitor endstops during a rise in the existing coordinate frame."""
        self._ensure_ready()
        if not self._is_toolhead_z_homed():
            raise self.printer.command_error("Bed rise requires known Z")
        pos = list(self._toolhead.get_position())
        z_min, z_max = self._toolhead.get_kinematics().rails[2].get_range()
        target_z = float(target_z)
        if (not math.isfinite(target_z) or not z_min <= target_z < pos[2]
                or target_z > z_max or not math.isfinite(self.rise_speed)
                or self.rise_speed <= 0.):
            raise self.printer.command_error(
                "Invalid known-Z rise target/speed")
        if self._homing_session_aborted() or self._z_protection_active():
            raise self.printer.command_error("Bed rise blocked by Z protection")
        try:
            with ExitStack() as cleanup:
                endstops = self._get_z_home_endstops(cleanup)
                if before_move is not None:
                    before_move()
                # Repeat homes use the same endpoint as the full rise.
                end_z = target_z
                if center_head is not None:
                    endpoint = self.rise_end_z
                    if endpoint is None:
                        endpoint = max(10., self.zmax - self.rise_distance)
                    end_z = min(target_z, max(endpoint, z_min))
                blower = self._rise_fan(pos[2], end_z) if blow_off else None
                if blower:
                    cleanup.callback(blower.restore)
                self._known_rise_stage(endstops, pos, target_z,
                                       self.rise_speed, blower)
                if center_head is not None:
                    center_head()
                    if (self._homing_session_aborted()
                            or self._z_protection_active()):
                        raise self.printer.command_error(
                            "Z rise aborted during homing travel")
                    if end_z < target_z:
                        # Use the new XY position for the vertical approach.
                        self._known_rise_stage(
                            endstops, self._toolhead.get_position(), end_z,
                            min(self.rise_speed, self.rise_slow_speed), blower)
        except Exception:
            self.invalidate_homing_state()
            raise
        return True

    def perform_blocking_rise(
        self,
        monitored=True,
        target_z=None,
        rise_speed=None,
        reference_frame=None,
        travel_at=None,
    ):
        if self._is_toolhead_z_homed():
            if travel_at is not None:
                raise self.printer.command_error(
                    "Unexpected known Z before rise")
            return False
        self._ensure_ready()
        if self._state != "prepared":
            self.wait_prepare_complete()
        if self._homing_session_aborted():
            self.invalidate_homing_state()
            raise self.printer.command_error(
                "Z prep refusing blocking rise after an aborted homing session"
            )
        if monitored and self._z_protection_active():
            self.invalidate_homing_state()
            raise self.printer.command_error(
                "Z prep refusing blocking rise while a Z protection fault is"
                " active"
            )
        zmax = (
            self._prepared_zmax
            if self._prepared_zmax is not None
            else self.zmax
        )
        frame = (
            self.validate_reference_frame(reference_frame)
            if reference_frame is not None
            else None
        )
        reference_z = max(frame) if frame is not None else zmax
        default_target = (
            self._target_z
            if self._target_z is not None
            else max(0.0, zmax - self.rise_distance)
        )
        target_z = default_target if target_z is None else float(target_z)
        move_speed = (
            self.rise_speed if rise_speed is None else float(rise_speed)
        )
        z_min, z_limit = self._toolhead.get_kinematics().rails[2].get_range()
        margin = (
            max(frame) - min(frame)
            if frame is not None
            else abs(self._tilt_bias or 0.0)
            if self._z_tilt is not None else 0.0
        )
        # Rising from the bottom: the target must be above it. A restored frame
        # puts the bottom at its measured switch, which may sit past zmax.
        ceiling = reference_z if frame is not None else zmax
        if (
            not math.isfinite(target_z)
            or not math.isfinite(move_speed)
            or move_speed <= 0.0
            or target_z < z_min
            or target_z > min(ceiling, z_limit - margin)
        ):
            raise self.printer.command_error("Invalid targeted Z rise")
        travel_z = None
        if travel_at is not None:
            height, move_xy = travel_at
            if not monitored or not 0 < height < reference_z:
                raise self.printer.command_error("Invalid homing travel height")
            travel_z = max(target_z, height)
        run_startup_prime = self._consume_startup_rise_prime()
        z_limit_snapshot = None
        monitor_cleanup = ExitStack()
        try:
            self._state = "blocking_rise"
            self._toolhead.get_last_move_time()
            z_limit_snapshot = self._apply_temp_z_limits()
            from .homing import HomingMove

            if monitored:
                endstops = self._get_z_home_endstops(monitor_cleanup)
            else:
                kin = self._toolhead.get_kinematics()
                z_steppers = [
                    s for s in kin.get_steppers() if "z" in s.get_name()
                ]
                endstops = [
                    (ZAlignNullEndstop(z_steppers, self.reactor), "z_rise")
                ]
            pos = list(self._toolhead.get_position())
            self._logical_z_applied = True
            self._target_z = target_z
            if run_startup_prime:
                prime_dist = min(
                    STARTUP_RISE_PRIME_MAX_DIST,
                    max(0.1, self.mcu_rising_dist * 0.5),
                )
                prime_start = list(pos)
                prime_start[2] = reference_z - prime_dist
                self._toolhead.set_position(prime_start, homing_axes="z")
                # A restored frame's switch can sit past position_max; the
                # next set_position puts the normal limit back.
                kin = self._toolhead.get_kinematics()
                kin.limits[2] = (
                    kin.limits[2][0],
                    max(kin.limits[2][1], reference_z),
                )
                prime_target = list(prime_start)
                prime_target[2] = reference_z
                _klog(
                    "priming first %s Z move after restart dist=%.3f"
                    " speed=%.3f",
                    "normal" if monitored else "unmonitored",
                    prime_dist,
                    STARTUP_RISE_PRIME_SPEED,
                )
                prime_hmove = HomingMove(
                    self.printer, endstops, self._toolhead
                )
                self._rise_move(prime_hmove, prime_start[2], prime_target,
                                STARTUP_RISE_PRIME_SPEED, monitored, None)
                if monitored and prime_hmove.triggered_endstops:
                    raise self.printer.command_error(
                        "Z endstop triggered during startup rise prime")
            pos[2] = reference_z
            self._toolhead.set_position(pos, homing_axes="z")
            self._record_bottom_anchor()
            stage_positions = {target_z}
            # Profiles may override the slowdown separately. Standalone
            # rises without XY travel retain the original 25 mm default.
            slow_start = self.rise_slow_start_z or travel_z or 25.
            slow_enabled = (monitored and target_z < slow_start
                            < reference_z)
            if slow_enabled:
                stage_positions.add(slow_start)
            if travel_at is not None:
                stage_positions.add(travel_z)
            stages = [
                (stage_z,
                 min(move_speed, self.rise_slow_speed)
                 if slow_enabled and stage_z < slow_start
                 else move_speed)
                for stage_z in sorted(stage_positions, reverse=True)
            ]
            blower = (self._rise_fan(reference_z, target_z)
                      if monitored else None)
            try:
                for stage_z, stage_speed in stages:
                    target = list(pos)
                    target[2] = stage_z
                    hmove = HomingMove(self.printer, endstops, self._toolhead)
                    self._rise_move(hmove, pos[2], target, stage_speed,
                                    monitored, blower)
                    if monitored and getattr(hmove, "triggered_endstops", ()):
                        triggered = ",".join(hmove.triggered_endstops)
                        raise self.printer.command_error(
                            "Z prep safety stop: Z endstop triggered during"
                            " rise (%s)" % (triggered,))
                    if self._homing_session_aborted():
                        raise self.printer.command_error(
                            self._get_homing_abort_reason()
                            or "Z prep blocking rise aborted with the"
                            " homing session")
                    pos = target
                    if stage_z == travel_z:
                        if self._z_protection_active():
                            raise self.printer.command_error(
                                "Z protection active before homing travel")
                        move_xy()
                        # Subsequent HomingMove targets must remain Z-only.
                        pos = list(self._toolhead.get_position())
                        if (self._homing_session_aborted()
                                or self._z_protection_active()):
                            raise self.printer.command_error(
                                "Z rise aborted during homing travel")
            finally:
                if blower is not None:
                    blower.restore()
            if self._homing_session_aborted():
                raise self.printer.command_error(
                    self._get_homing_abort_reason()
                    or "Z prep blocking rise aborted with the homing session"
                )
            if monitored and self._z_protection_active():
                raise self.printer.command_error(
                    "Z prep refusing to finish the blocking rise while"
                    " Z protection fault is active"
                )
            if frame is None:
                adjusted = self._apply_tilt_bias()
            else:
                adjusted = self._apply_reference_frame(frame)
            if adjusted and self._homing_session_aborted():
                raise self.printer.command_error(
                    self._get_homing_abort_reason()
                    or "Z prep blocking rise aborted with the homing session"
                )
            if adjusted and monitored and self._z_protection_active():
                raise self.printer.command_error(
                    "Z prep refusing to finish after Z reference adjustment"
                )
            if frame is not None:
                # A restored frame (power-loss resume) is the homed frame.
                self.apply_measured_z_limit()
            elif adjusted:
                self._z_tilt.z_status.applied = True
            self._state = "idle"
            return True
        except Exception:
            self.invalidate_homing_state()
            raise
        finally:
            try:
                monitor_cleanup.close()
            finally:
                self._restore_z_limits(z_limit_snapshot)

    def perform_unmonitored_rise(self):
        """Rise through the null-endstop reference-frame path."""
        return self.perform_blocking_rise(monitored=False)

    def invalidate_homing_state(self):
        self._service_drop = None
        if self._state == "prepared":
            self._reset_runtime()
        if self._toolhead is not None:
            self._toolhead.get_kinematics().clear_homing_state("z")
        if self._z_tilt is not None:
            self._z_tilt.z_status.reset()
        self._logical_z_applied = False
        self._prepared_zmax = None
        self._target_z = None
        self._learn_delta = None
        self._bottom_anchor = None

    def abort_internal(
        self,
        reason="Z prep aborted",
        motor_off=False,
        restore_motor_mode=False,
        wait_until_safe=False,
        cancelled_at_rest=False,
    ):
        if self._state in ("idle", "error"):
            return False
        self._force_stop_mcu_z_align()
        # A completed bottom alignment has stopped. Discard its reference
        # on print cancellation so the next XY home rechecks clearance.
        if (cancelled_at_rest and self._state == "prepared"
                and self._prepared_zmax is not None):
            self.invalidate_homing_state()
        else:
            self._fail(reason, request_homing_abort=False)
        if motor_off:
            try:
                self.printer.lookup_object("stepper_enable").motor_off()
            except Exception:
                _klog(
                    "failed to motor_off during abort", level=logging.exception
                )
        return True

    def get_status(self, _eventtime):
        bottom_z = None
        z_limit = None
        if self._toolhead is not None and self._is_toolhead_z_homed():
            bottom_z = self.measured_bottom_z()
            z_limit = self._toolhead.get_kinematics().limits[2][1]
        return {
            "bottom_z": bottom_z,
            "z_limit": z_limit,
            "rising_dist": self.mcu_rising_dist,
            "endstop_pin_status": list(self.endstop_pin_status),
            "state": self._state,
            "target_z": self._target_z,
            "prepared_zmax": self._prepared_zmax,
            "z_known": self._is_toolhead_z_homed(),
            "logical_z_applied": self._logical_z_applied,
            "last_retry_delta_steps": self._last_retry_delta_steps,
            "last_retry_delta_mm": self._last_retry_delta_mm,
            "error": self._error or "",
        }


def load_config(config):
    return ZAlign(config)

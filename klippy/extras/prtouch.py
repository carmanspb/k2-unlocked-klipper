# Copyright (C) 2026  36573259+Jacob10383@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
# Ported from Jacob10383/kalico at
# ae3c05e7449bfa6343ae26e9a7fe59dafed14350, klippy/extras/prtouch.py.
# Modified for K2 Unlocked Klipper on 2026-11-27.
# Source for these modifications:
# https://github.com/carmanspb/k2-unlocked-klipper
# prtouch - K2 nozzle load-cell Z probe (CS1237 + cross-MCU swap endstop)
import logging
import math
from contextlib import contextmanager
from functools import partial
import random
from statistics import median

from . import probe, manual_probe, prtouch_pad
from .k2_homing_sequence import require_z_homing_allowed

_POST_HOME_LIFT = 3.0
_PRE_TOUCH_SLOW_START = 15.0


def _sample_range(values):
    return max(values) - min(values)


def _decode_prtouch_frame(payload, signed_first):
    """Decode the nozzle firmware's delta-packed integer array."""
    payload = bytes(payload)
    if not payload:
        return []
    count = payload[0]
    descriptor_len = (count + 3) // 4
    data_pos = 1 + descriptor_len
    if len(payload) < data_pos:
        raise ValueError("truncated descriptor")
    descriptors = payload[1:data_pos]
    values = []
    for index in range(count):
        descriptor = descriptors[-1 - index // 4]
        width = ((descriptor >> (2 * (index % 4))) & 3) + 1
        if data_pos + width > len(payload):
            raise ValueError("truncated data")
        raw = payload[data_pos : data_pos + width]
        data_pos += width
        value = int.from_bytes(
            raw, "little", signed=signed_first if index == 0 else True
        )
        if index:
            value += values[-1]
        values.append(value)
    return values


def _best_subset(values, size):
    if len(values) < size:
        return None
    values = sorted(values)
    start = min(
        range(len(values) - size + 1),
        key=lambda i: values[i + size - 1] - values[i],
    )
    return values[start : start + size]


def _thermal_z_comp(rate_mm_c, print_temp, touch_temp):
    """Z shift so a touch at touch_temp is correct when printing at print_temp.

    Hotter nozzle grows toward the bed. Label contact lower by rate*(T_print -
    T_touch) so that after heating, tip-bed contact lands at z_offset.
    """
    return rate_mm_c * (print_temp - touch_temp)


class _PRTouchHardwareSession:
    def __init__(self, wrapper, offsets, params):
        self.wrapper = wrapper
        self.offsets = offsets
        self.params = params
        self.results = []

    def run_probe(self, gcmd):
        wrapper = self.wrapper
        toolhead = wrapper.printer.lookup_object("toolhead")
        pos = list(toolhead.get_position())
        pos[2] = wrapper.z_position
        speed = self.params.get_probe_params(gcmd)["probe_speed"]
        result = wrapper.probing_move(pos, speed, gcmd)
        self.results.append(
            manual_probe.create_probe_result(
                result, self.offsets.get_offsets()
            )
        )

    def pull_probed_results(self):
        result, self.results = self.results, []
        return result

    def end_probe_session(self):
        self.results = []
        self.wrapper.multi_probe_end()


class _PRTouchPrinterProbe(probe.PrinterProbe):
    """Compose the upstream probe session API for the nozzle endstop."""

    def __init__(self, config, wrapper):
        self.printer = config.get_printer()
        self.mcu_probe = wrapper
        self.probe_offsets = probe.ProbeOffsetsHelper(config)
        self.param_helper = probe.ProbeParameterHelper(config)
        self.probe_session = probe.SampleAveragingHelper(
            config,
            self.param_helper,
            lambda gcmd: _PRTouchHardwareSession(
                wrapper, self.probe_offsets, self.param_helper
            ),
            nozzle_probe=True,
        )
        self.cmd_helper = probe.ProbeCommandHelper(
            config, self, wrapper.query_endstop
        )
        self.printer.lookup_object("pins").register_chip("probe", wrapper)

    @contextmanager
    def start_endstop_monitoring(self, gcmd):
        try:
            yield self.mcu_probe
        finally:
            self.mcu_probe.multi_probe_end()


class PRTouchEndstopWrapper:
    def __init__(self, config):
        self.config = config
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.ppins = self.printer.lookup_object("pins")

        # Default z_offset in memory, not in the shipped include, so
        # SAVE_CONFIG can save it without an include conflict. Runs before
        # PrinterProbe, which requires the option.
        if not config.fileconfig.has_option(config.get_name(), "z_offset"):
            config.fileconfig.set(config.get_name(), "z_offset", "0")
        self.position_endstop = config.getfloat("z_offset")
        # When true: claim Klipper probe object + probe:z_virtual_endstop.
        # When false: HOME_Z_PRECISE still works; endstop chip is prtouch:.
        self.register_as_probe = config.getboolean("register_as_probe", True)
        self.speed = config.getfloat("speed", 5.0, above=0.0)
        self.lift_speed = config.getfloat("lift_speed", self.speed, above=0.0)
        self.sample_retract_dist = config.getfloat(
            "sample_retract_dist", 2.0, above=0.0
        )
        # Always consume PrinterProbe knobs so they stay valid when
        # register_as_probe is false (otherwise Klipper errors unused options).
        self.sample_count = config.getint("samples", 1, minval=1)
        self.touch_temperature = config.getfloat(
            "touch_temperature", 140.0, above=0.0, maxval=150.0)
        self.clean_fallback_temperature = config.getfloat(
            "clean_fallback_temperature", 220.0,
            minval=self.touch_temperature)
        self.samples_result = config.getchoice(
            "samples_result", ["median", "average"], "average"
        )
        self.samples_tolerance = config.getfloat(
            "samples_tolerance", 0.100, minval=0.0
        )
        self.samples_retries = config.getint(
            "samples_tolerance_retries", 0, minval=0
        )
        self.no_trigger_retries = config.getint(
            "no_trigger_retries", 1, minval=0, maxval=3
        )
        self.no_trigger_retry_max_distance = config.getfloat(
            "no_trigger_retry_max_distance", 10.0, above=0.0
        )
        self.step_swap_pin = config.get("step_swap_pin", "!PC7")
        self.pres_swap_pin = config.get("pres_swap_pin", "nozzle_mcu:PA15")
        self.pres_cfg_regs = config.getint(
            "pres_cfg_regs", 60, minval=0, maxval=255
        )
        self.pres_tri_hold = config.getintlist(
            "pres_tri_hold", [4000, 10000, 500], count=3
        )
        # Match CS1237 rate from pres_cfg_regs (60 -> 1280 SPS -> 0.78125ms).
        self.pres_acq_tkms = config.getfloat(
            "pres_acq_tkms", 0.78125, minval=0.1, maxval=1000.0
        )
        self.pres_tri_fter = config.getfloatlist(
            "pres_tri_fter", [5.0, 1.0, 0.8], count=3
        )
        self.pres_ded_tkms = config.getfloat(
            "pres_ded_tkms", 128.0, minval=0.0, maxval=2000.0
        )
        # K2: inverted !PC7 is open when nozzle MCU drives idle=1.
        self.pres_idle_swap_state = config.getint(
            "pres_idle_swap_state", 1, minval=0, maxval=1
        )
        self.pres_release_timeout = config.getfloat(
            "pres_release_timeout", 0.250, above=0.0
        )
        self.pres_ack_timeout = config.getfloat(
            "pres_ack_timeout", 0.250, above=0.0
        )
        self.pres_rearm_delay = config.getfloat(
            "pres_rearm_delay", 0.010, minval=0.0
        )
        self.pres_arm_settle = config.getfloat(
            "pres_arm_settle", 0.050, minval=0.0
        )
        self.probe_heatbreak_fan_limit = config.getfloat(
            "probe_heatbreak_fan_limit", 0.60, above=0.0, maxval=1.0)
        self.probe_heatbreak_fan_settle = config.getfloat(
            "probe_heatbreak_fan_settle", 4.0, minval=0.0)
        self._saved_heatbreak_fan = None
        self._probe_fan_scope_depth = 0

        # HOME_Z_PRECISE: multi-sample Z home (same probe / z_offset as G28 Z)
        self.home_xy = config.getfloatlist("home_xy", (175.0, 175.0), count=2)
        self.home_samples = config.getint("home_samples", 3, minval=1)
        self.home_max_samples = config.getint(
            "home_max_samples",
            max(10, self.home_samples),
            minval=self.home_samples,
        )
        self.home_max_noisy = config.getint("home_max_noisy", 3, minval=0)
        self.home_sample_range = config.getfloat(
            "home_sample_range", 0.010, minval=0.0
        )
        # A bottom switch or an earlier home supplies only a coarse Z frame.
        # Reject grossly misplaced contacts; this is not a Z calibration.
        self.home_contact_max_deviation = config.getfloat(
            "home_contact_max_deviation", 1.5, above=0.0
        )
        self.home_travel_speed = config.getfloat(
            "home_travel_speed", 200.0, above=0.0
        )
        self.home_z_hop = config.getfloat("home_z_hop", 2.0, above=0.0)
        # Nozzle/stack growth (mm/°C). Used only when HOME_Z_PRECISE PRINT_TEMP=
        # is set.
        self.thermal_expansion = config.getfloat(
            "thermal_expansion", 0.0, minval=0.0
        )

        # PRTOUCH_SCRUB: detect the flexible rear tab, then scrub its surface.
        self.auto_scrub = config.getboolean("auto_scrub", False)
        self.scrub_x_start = config.getfloat("scrub_x_start", 173.0)
        self.scrub_x_end = config.getfloat("scrub_x_end", 223.0)
        self.scrub_y_min = config.getfloat("scrub_y_min", 353.0)
        self.scrub_y_max = config.getfloat("scrub_y_max", 356.0)
        if self.scrub_y_min > self.scrub_y_max:
            raise config.error(
                "prtouch: scrub_y_min must not exceed scrub_y_max"
            )
        self.scrub_detect_hold_ratio = config.getfloat(
            "scrub_detect_hold_ratio", 2.5, above=1.0
        )
        self.scrub_detect_deflection = config.getfloat(
            "scrub_detect_deflection", 0.035, above=0.0
        )
        self.scrub_tab_depth = config.getfloat(
            "scrub_tab_depth", 0.15, minval=0.0, maxval=0.20
        )
        self.scrub_no_tab_depth = config.getfloat(
            "scrub_no_tab_depth", 0.05, minval=0.0, maxval=0.20
        )
        if self.scrub_no_tab_depth > self.scrub_tab_depth:
            raise config.error(
                "prtouch: scrub_no_tab_depth must not exceed scrub_tab_depth"
            )
        self.scrub_speed = config.getfloat("scrub_speed", 10.0, above=0.0)

        if config.has_section("stepper_z"):
            zconfig = config.getsection("stepper_z")
            self.z_position = zconfig.getfloat(
                "position_min", 0.0, note_valid=False
            )
        else:
            pconfig = config.getsection("printer")
            self.z_position = pconfig.getfloat(
                "minimum_z_position", 0.0, note_valid=False
            )

        # Set by load_config when register_as_probe is true.
        self._printer_probe = None
        self._extended_zone = None
        if config.has_section("extended_zone_transform"):
            self._extended_zone = self.printer.load_object(
                config, "extended_zone_transform")

        self.pres_cs_pins = []
        for i in range(8):
            default_pin = (
                "nozzle_mcu:PB13, nozzle_mcu:PB14" if i == 0 else None
            )
            pin_val = config.get("pres_cs%d_pin" % i, default_pin)
            if pin_val:
                self.pres_cs_pins.append(pin_val)
        if not self.pres_cs_pins:
            raise config.error("prtouch: at least one pres_csN_pin required")

        self.step_mcu = self.ppins.parse_pin(self.step_swap_pin, True, True)[
            "chip"
        ]
        self.pres_mcu = self.ppins.parse_pin(self.pres_swap_pin, True, True)[
            "chip"
        ]
        self.step_oid = self.step_mcu.create_oid()
        self.pres_oid = self.pres_mcu.create_oid()

        pin_params = self.ppins.lookup_pin(
            self.step_swap_pin, can_invert=True, can_pullup=True
        )
        self.mcu_endstop = self.step_mcu.setup_pin("endstop", pin_params)
        self.get_mcu = self.mcu_endstop.get_mcu
        self.add_stepper = self.mcu_endstop.add_stepper
        self.get_steppers = self.mcu_endstop.get_steppers
        self.query_endstop = self.mcu_endstop.query_endstop
        self._mcu_home_wait = self.mcu_endstop.home_wait

        # _armed means both MCUs acked start with err=0 — not "we sent start".
        self._armed = False
        self._last_probe_no_trigger = False
        self._last_probe_cleanup_ok = False
        self._last_home_wait_result = None
        self._probing_move_active = False
        self._step_acq_tick = None
        self._pres_acq_tick = None
        self._ack_by_source_oid = {}
        self._last_ack = None
        self.start_step_cmd = None
        self.stop_step_cmd = None
        self.start_pres_cmd = None
        self.stop_pres_cmd = None
        self.read_pres_cmd = None
        self._pres_clock_freq = None
        self._pres_hold_ratio = 1.0

        for name, value in vars(self).items():
            values = value if isinstance(value, (tuple, list)) else (value,)
            if any(isinstance(item, float) and not math.isfinite(item)
                   for item in values):
                raise config.error("prtouch requires finite values: " + name)

        self.step_mcu.register_config_callback(self._build_step_config)
        self.pres_mcu.register_config_callback(self._build_pres_config)
        self._pres_subscription = self.pres_mcu.register_serial_response(
            lambda params: self._handle_ack("pres", params),
            "ack_prtouch oid=%c err=%c expar0=%u expar1=%u",
            self.pres_oid,
        )
        self._step_subscription = self.step_mcu.register_serial_response(
            lambda params: self._handle_ack("step", params),
            "ack_prtouch oid=%c err=%c expar0=%u expar1=%u",
            self.step_oid,
        )

        self.printer.register_event_handler(
            "klippy:mcu_identify", self._handle_mcu_identify
        )
        self.printer.register_event_handler(
            "klippy:shutdown", self._force_disarm
        )
        self.printer.register_event_handler(
            "stepper_enable:motor_off", self._force_disarm
        )

        self.gcode.register_command(
            "HOME_Z_PRECISE",
            self.cmd_HOME_Z_PRECISE,
            desc=self.cmd_HOME_Z_PRECISE_help,
        )
        self.gcode.register_command(
            "PREPARE_Z", self.cmd_PREPARE_Z,
            desc="Clean the nozzle, align Z when available, and set precise Z",
        )
        self.gcode.register_command(
            "PREPARE_PRINT_Z", self.cmd_PREPARE_PRINT_Z,
            desc="Prepare the nozzle during warmup and establish print Z",
        )
        self.gcode.register_command(
            "PRTOUCH_SCRUB",
            self.cmd_PRTOUCH_SCRUB,
            desc=self.cmd_PRTOUCH_SCRUB_help,
        )

        if not self.register_as_probe:
            # Alternate chip so carto (or another probe) can own "probe".
            self.ppins.register_chip("prtouch", self)
        self.printer.register_event_handler(
            "homing:homing_move_begin", self._handle_homing_move_begin
        )
        self.printer.register_event_handler(
            "homing:homing_move_end", self._handle_homing_move_end
        )
        self.printer.register_event_handler(
            "gcode:command_error", self._handle_command_error
        )

    def _handle_mcu_identify(self):
        kin = self.printer.lookup_object("toolhead").get_kinematics()
        for stepper in kin.get_steppers():
            if stepper.is_active_axis("z"):
                self.add_stepper(stepper)

    def _handle_ack(self, source, params):
        oid = params.get("oid")
        self._last_ack = params
        if oid is not None:
            self._ack_by_source_oid[(source, oid)] = params
        err = params.get("err", 0)
        if err:
            logging.warning(
                "prtouch: %s ack err=%s expar0=%s expar1=%s oid=%s",
                source,
                err,
                params.get("expar0"),
                params.get("expar1"),
                oid,
            )

    def _check_operation(self):
        if self.printer.is_shutdown():
            raise self.printer.command_error(
                "PRTouch unavailable after shutdown"
            )
        homing = self.printer.lookup_object("homing", None)
        if homing is not None and hasattr(homing, "_check_homing_cancelled"):
            homing._check_homing_cancelled()

    def _await_ack_ok(self, source, oid, label, expected_expar0):
        """Block until ack_prtouch for oid arrives with err=0."""
        key = (source, oid)
        deadline = self.reactor.monotonic() + self.pres_ack_timeout
        while True:
            self._check_operation()
            ack = self._ack_by_source_oid.pop(key, None)
            if ack is not None:
                if (
                    ack.get("expar0", 0) != expected_expar0
                    or ack.get("expar1", 0) != 0
                ):
                    continue
                err = ack.get("err", 0)
                if err:
                    raise self.printer.command_error(
                        "prtouch: %s failed (ack err=%s expar0=%s expar1=%s)"
                        % (label, err, ack.get("expar0"), ack.get("expar1"))
                    )
                return
            now = self.reactor.monotonic()
            if now >= deadline:
                raise self.printer.command_error(
                    "prtouch: %s ack timeout" % (label,)
                )
            self.reactor.pause(min(deadline, now + 0.005))

    def _run_checked(self, source, cmd, params, oid, label, expected_expar0):
        """Require a clean MCU acknowledgment before continuing."""
        self._check_operation()
        self._ack_by_source_oid.pop((source, oid), None)
        cmd.send(params)
        self._await_ack_ok(source, oid, label, expected_expar0)

    def _build_step_config(self):
        toolhead = self.printer.lookup_object("toolhead")
        kin_name = str(self.config.getsection("printer").get("kinematics"))
        is_corexz = kin_name == "corexz"

        oid_zstp = oid_xstp = oid_ystp = 0
        found_z = False
        for stepper in toolhead.get_kinematics().get_steppers():
            name = stepper.get_name()
            if name in ("stepper_z", "stepper_z1", "stepper_z2"):
                if stepper.get_mcu() is not self.step_mcu:
                    raise self.printer.config_error(
                        "PRTouch Z steppers must use the swap-input MCU")
            if name == "stepper_z":
                found_z = True
                oid_zstp = stepper.get_oid()
            elif name == "stepper_x" and is_corexz:
                oid_xstp = stepper.get_oid()
            elif name == "stepper_z1" and not is_corexz:
                # Firmware packs secondary Z into x/y OID slots.
                oid_xstp = stepper.get_oid()
            elif name == "stepper_z2" and not is_corexz:
                oid_ystp = stepper.get_oid()

        if not found_z:
            raise self.printer.config_error("prtouch requires stepper_z")

        step_swap_pin_num = self.ppins.parse_pin(
            self.step_swap_pin, True, True
        )["pin"]
        self.step_mcu.add_config_cmd(
            "config_prtouch_step oid=%d oid_xstp=%d oid_ystp=%d "
            "oid_zstp=%d swp_pin=%s"
            % (self.step_oid, oid_xstp, oid_ystp, oid_zstp, step_swap_pin_num)
        )
        self.start_step_cmd = self.step_mcu.lookup_command(
            "start_prtouch_step oid=%c aqc_tick=%u", cq=None
        )
        self.stop_step_cmd = self.step_mcu.lookup_command(
            "stop_prtouch_step oid=%c", cq=None
        )
        step_freq = self.step_mcu.get_constant_float("CLOCK_FREQ")
        self._step_acq_tick = max(
            1, int(round(self.pres_acq_tkms * 0.001 * step_freq))
        )

    def _build_pres_config(self):
        pres_swap_pin_num = self.ppins.parse_pin(
            self.pres_swap_pin, True, True
        )["pin"]
        for idx, pin_str in enumerate(self.pres_cs_pins):
            pins = [p.strip() for p in pin_str.split(",") if p.strip()]
            if len(pins) != 2:
                raise self.printer.config_error(
                    "prtouch: pres_cs%d_pin must be 'clk_pin, sdo_pin'" % idx
                )
            parsed = [self.ppins.parse_pin(pin, True, True) for pin in pins]
            if any(pin["chip"] is not self.pres_mcu for pin in parsed):
                raise self.printer.config_error(
                    "PRTouch ADC pins must use the pressure MCU")
            clk_pin, sdo_pin = [pin["pin"] for pin in parsed]
            self.pres_mcu.add_config_cmd(
                "config_prtouch_pres oid=%d idx=%d swp_pin=%s "
                "clk_pin=%s sdo_pin=%s"
                % (self.pres_oid, idx, pres_swap_pin_num, clk_pin, sdo_pin)
            )

        self.start_pres_cmd = self.pres_mcu.lookup_command(
            "start_prtouch_pres oid=%c cfg_regs=%c acq_tick=%u "
            "ned_tftr=%c ned_hftr=%c ned_lftr=%u min_hold=%i max_hold=%i "
            "add_hold=%i lmt_dead=%u",
            cq=None,
        )
        self.stop_pres_cmd = self.pres_mcu.lookup_command(
            "stop_prtouch_pres oid=%c sta_swap=%c", cq=None
        )
        self.read_pres_cmd = self.pres_mcu.lookup_query_command(
            "read_prtouch_pres oid=%c is_src=%c ch=%c idx=%c len=%c",
            "resault_prtouch_pres oid=%c tri_chxs=%c buf_len=%c "
            "ch=%c idx=%c len=%c ticks=%.*s datas=%.*s",
            oid=self.pres_oid,
            cq=None,
        )
        pres_freq = self.pres_mcu.get_constant_float("CLOCK_FREQ")
        self._pres_clock_freq = pres_freq
        self._pres_acq_tick = max(
            1, int(round(self.pres_acq_tkms * 0.001 * pres_freq))
        )

    def get_position_endstop(self):
        return self.position_endstop

    def setup_pin(self, pin_type, pin_params):
        if pin_type != "endstop" or pin_params["pin"] != "z_virtual_endstop":
            raise self.config.error(
                "prtouch virtual endstop only useful as endstop pin"
            )
        if pin_params["invert"] or pin_params["pullup"]:
            raise self.config.error(
                "Can not pullup/invert prtouch virtual endstop"
            )
        return self

    def get_status(self, eventtime=None):
        last = self._last_ack
        return {
            "armed": self._armed,
            "last_ack_err": None if last is None else last.get("err", 0),
            "last_ack_oid": None if last is None else last.get("oid"),
        }

    def _query_swap_triggered(self):
        # Query at the main MCU's current time. The last planned toolhead
        # move can be older than pressure arming while motion is idle.
        print_time = self.step_mcu.estimated_print_time(
            self.reactor.monotonic())
        return bool(self.mcu_endstop.query_endstop(print_time))

    def _wait_for_swap_release(self):
        deadline = self.reactor.monotonic() + self.pres_release_timeout
        while True:
            if not self._query_swap_triggered():
                return
            eventtime = self.reactor.monotonic()
            if eventtime >= deadline:
                raise self.printer.command_error(
                    "prtouch: swap endstop did not release after probe"
                )
            self.reactor.pause(min(deadline, eventtime + 0.005))

    def _force_disarm(self, print_time=None):
        self._disarm(swallow=True)

    def _disarm(self, verify_release=False, swallow=False):
        # Stop pressure (idle swap) before step capture so !PC7 doesn't latch.
        try:
            if self.stop_pres_cmd is not None:
                self.stop_pres_cmd.send(
                    [self.pres_oid, self.pres_idle_swap_state]
                )
        except Exception as exc:
            if not swallow:
                raise
            logging.warning("prtouch: stop_pres during force disarm: %s", exc)
        finally:
            try:
                if self.stop_step_cmd is not None:
                    self.stop_step_cmd.send([self.step_oid])
            except Exception as exc:
                if not swallow:
                    raise
                logging.warning(
                    "prtouch: stop_step during force disarm: %s", exc
                )
            finally:
                self._armed = False
        if verify_release:
            self._wait_for_swap_release()

    def _arm(self):
        """Fail-closed arm: both MCUs must ack start ok, swap must stay idle.

        Probe motion is only allowed after this returns. A send that merely
        enqueues is not enough — that was the bed-crash footgun.
        """
        self._disarm(verify_release=True)
        self.printer.lookup_object("toolhead").wait_moves()
        if self.pres_rearm_delay:
            self.reactor.pause(
                self.reactor.monotonic() + self.pres_rearm_delay
            )

        ned_tftr = max(0, min(255, int(round(self.pres_tri_fter[0]))))
        ned_hftr = max(0, min(255, int(round(self.pres_tri_fter[1]))))
        ned_lftr = max(
            0, min(0xFFFFFFFF, int(round(self.pres_tri_fter[2] * 1000.0)))
        )
        lmt_dead = max(0, int(round(self.pres_ded_tkms / self.pres_acq_tkms)))
        min_hold, max_hold, add_hold = self.pres_tri_hold
        min_hold = int(round(min_hold * self._pres_hold_ratio))
        max_hold = int(round(max_hold * self._pres_hold_ratio))

        try:
            # Step capture first so a swap trigger can't beat the timestamp
            # stream.
            # Firmware START markers: step=(0, 0), pressure=(0x40, 0).
            self._run_checked(
                "step",
                self.start_step_cmd,
                [self.step_oid, self._step_acq_tick],
                self.step_oid,
                "start_prtouch_step",
                0,
            )
            self._run_checked(
                "pres",
                self.start_pres_cmd,
                [
                    self.pres_oid,
                    self.pres_cfg_regs,
                    self._pres_acq_tick,
                    ned_tftr,
                    ned_hftr,
                    ned_lftr,
                    min_hold,
                    max_hold,
                    add_hold,
                    lmt_dead,
                ],
                self.pres_oid,
                "start_prtouch_pres",
                0x40,
            )
            self._check_operation()
            # The pressure MCU suppresses contact detection for lmt_dead
            # acquisition samples. Wait through that window before checking
            # the swap line or allowing Klipper to start probe motion.
            arm_settle = max(
                self.pres_arm_settle,
                (lmt_dead + 8) * self.pres_acq_tkms / 1000.0)
            if arm_settle:
                self.reactor.pause(
                    self.reactor.monotonic() + arm_settle)
            self._check_operation()
            if self._query_swap_triggered():
                raise self.printer.command_error(
                    "prtouch: swap endstop asserted after arm — refusing probe"
                )
        except Exception:
            self._disarm(swallow=True)
            raise
        self._armed = True

    def home_start(
        self, print_time, sample_time, sample_count, rest_time, triggered=True
    ):
        self._check_operation()
        if not self._armed:
            raise self.printer.command_error("PRTouch was not armed")
        self._last_home_wait_result = None
        try:
            return self.mcu_endstop.home_start(
                print_time, sample_time, sample_count, rest_time, triggered
            )
        except Exception:
            if self._armed:
                self._disarm()
            raise

    def home_wait(self, home_end_time):
        result = self._mcu_home_wait(home_end_time)
        self._last_home_wait_result = result
        return result

    def _prepare_heatbreak_fan(self):
        if self._saved_heatbreak_fan is not None:
            return
        fan = self.printer.lookup_object("heater_fan heatbreak_fan", None)
        limit = self.probe_heatbreak_fan_limit
        if fan is None or fan.fan_speed <= limit:
            return
        self._saved_heatbreak_fan = (fan, fan.fan_speed)
        try:
            fan.fan_speed = limit
            if fan.last_speed > limit:
                fan.callback(self.reactor.monotonic())
                self.reactor.pause(
                    self.reactor.monotonic()
                    + self.probe_heatbreak_fan_settle)
        except Exception:
            self._restore_heatbreak_fan()
            raise

    def _restore_heatbreak_fan(self):
        saved, self._saved_heatbreak_fan = self._saved_heatbreak_fan, None
        if saved is None:
            return
        fan, previous_speed = saved
        if fan.fan_speed == self.probe_heatbreak_fan_limit:
            fan.fan_speed = previous_speed
            try:
                fan.callback(self.reactor.monotonic())
            except Exception:
                logging.exception("prtouch: restoring heatbreak fan failed")

    @contextmanager
    def _probe_fan_scope(self):
        self._probe_fan_scope_depth += 1
        try:
            yield
        finally:
            self._probe_fan_scope_depth -= 1
            if not self._probe_fan_scope_depth:
                self._restore_heatbreak_fan()

    def probe_prepare(self, hmove):
        self._prepare_heatbreak_fan()
        try:
            self._arm()
        except Exception:
            self._restore_heatbreak_fan()
            raise

    def _report_probe_diagnostic(self, log_only=False):
        armed = self._armed
        ack = dict(self._last_ack or {})
        swap_triggered = None
        notes = []
        try:
            swap_triggered = self._query_swap_triggered()
        except Exception as exc:
            notes.append("swap query failed: %s" % exc)
        frozen = False
        try:
            self.stop_pres_cmd.send([self.pres_oid, self.pres_idle_swap_state])
            frozen = True
        except Exception as exc:
            notes.append("PRES freeze failed: %s" % exc)

        params = {}
        ticks = []
        pressures = []
        index = 0
        buf_len = 64
        pages = 0
        while index < buf_len and pages < 64:
            try:
                page = self.read_pres_cmd.send(
                    [self.pres_oid, 1, 0, index, buf_len - index], retry=False
                )
            except Exception as exc:
                notes.append("PRES read failed at idx=%d: %s" % (index, exc))
                break
            pages += 1
            if not params:
                params = page
                try:
                    buf_len = max(0, min(64, int(page.get("buf_len", 64))))
                except Exception:
                    notes.append("invalid buf_len=%r" % page.get("buf_len"))
            try:
                page_ticks = _decode_prtouch_frame(
                    page.get("ticks", b""), False
                )
            except Exception as exc:
                page_ticks = []
                notes.append("tick decode failed at idx=%d: %s" % (index, exc))
            try:
                page_pressures = _decode_prtouch_frame(
                    page.get("datas", b""), True
                )
            except Exception as exc:
                page_pressures = []
                notes.append(
                    "pressure decode failed at idx=%d: %s" % (index, exc)
                )
            decoded_len = max(len(page_ticks), len(page_pressures))
            if not decoded_len:
                notes.append("empty PRES page at idx=%d" % index)
                break
            try:
                page_index = int(page.get("idx", index))
                page_len = int(page.get("len", decoded_len))
                if page_index != index:
                    notes.append(
                        "firmware idx=%d requested=%d" % (page_index, index)
                    )
                if page_len != decoded_len:
                    notes.append(
                        "firmware len=%d decoded=%d at idx=%d"
                        % (page_len, decoded_len, index)
                    )
            except Exception:
                notes.append("invalid page metadata at idx=%d" % index)
            remaining = max(0, buf_len - index)
            ticks.extend(
                value & 0xFFFFFFFF for value in page_ticks[:remaining]
            )
            pressures.extend(page_pressures[:remaining])
            index += min(decoded_len, remaining)

        age_ms = span_ms = None
        try:
            if ticks and self._pres_clock_freq:
                now_clock = self.pres_mcu.print_time_to_clock(
                    self.pres_mcu.estimated_print_time(
                        self.reactor.monotonic()
                    )
                )
                age_ms = (now_clock - ticks[-1]) & 0xFFFFFFFF
                age_ms *= 1000.0 / self._pres_clock_freq
                span_ms = (ticks[-1] - ticks[0]) & 0xFFFFFFFF
                span_ms *= 1000.0 / self._pres_clock_freq
        except Exception as exc:
            notes.append("sample timing failed: %s" % exc)
        summary = "pressure_samples=0"
        if pressures:
            summary = (
                "pressure_samples=%d first=%d last=%d min=%d max=%d "
                "range=%d delta=%d"
                % (
                    len(pressures),
                    pressures[0],
                    pressures[-1],
                    min(pressures),
                    max(pressures),
                    max(pressures) - min(pressures),
                    pressures[-1] - pressures[0],
                )
            )
        tri_chxs = params.get("tri_chxs")
        tri_text = "n/a" if tri_chxs is None else "0x%02x" % tri_chxs
        report = (
            "PRTouch probe diagnostic:\n"
            "armed=%s arm_ack=(err=%s expar0=%s expar1=%s) "
            "swap_triggered=%s buffer_frozen=%s tri_chxs=%s "
            "buf_len=%s ch=%s pages=%d ticks=%d pressure=%d target=%d\n"
            "last_sample_age_ms=%s sample_span_ms=%s %s\n"
            "notes=%s\nticks=%s\npressure=%s"
            % (
                armed,
                ack.get("err"),
                ack.get("expar0"),
                ack.get("expar1"),
                swap_triggered,
                frozen,
                tri_text,
                params.get("buf_len"),
                params.get("ch"),
                pages,
                len(ticks),
                len(pressures),
                buf_len,
                "n/a" if age_ms is None else "%.3f" % age_ms,
                "n/a" if span_ms is None else "%.3f" % span_ms,
                summary,
                "; ".join(notes) if notes else "none",
                ticks,
                pressures,
            )
        )
        if log_only:
            logging.warning(report)
        else:
            self.gcode.respond_info(report)

    def probe_finish(self, hmove):
        no_step_trigger = (
            self._probing_move_active
            and bool(getattr(hmove, "triggered_endstops", ()))
            and any(sp.start_pos == sp.trig_pos
                    for sp in getattr(hmove, "stepper_positions", ()))
        )
        self._last_probe_no_trigger = (
            self._probing_move_active
            and self._last_home_wait_result == 0.0
            and not getattr(hmove, "triggered_endstops", ())
            and not getattr(hmove, "force_stop_requested", False)
        )
        self._last_probe_cleanup_ok = False
        try:
            if self._armed:
                try:
                    if no_step_trigger:
                        self._report_probe_diagnostic(log_only=True)
                    elif self._last_probe_no_trigger:
                        self._report_probe_diagnostic()
                finally:
                    self._disarm(verify_release=True)
                    self._last_probe_cleanup_ok = True
        except Exception:
            self._restore_heatbreak_fan()
            raise

    def multi_probe_begin(self, always_restore_toolhead=False):
        pass

    def multi_probe_end(self):
        try:
            if self._armed:
                self._disarm()
        finally:
            if not self._probe_fan_scope_depth:
                self._restore_heatbreak_fan()

    def _handle_homing_move_begin(self, hmove):
        if self in hmove.get_mcu_endstops():
            self.probe_prepare(hmove)

    def _handle_homing_move_end(self, hmove):
        if self in hmove.get_mcu_endstops():
            self.probe_finish(hmove)

    def _handle_command_error(self):
        try:
            self.multi_probe_end()
        except Exception:
            logging.exception("prtouch: multi_probe_end after command error")

    def probing_move(self, pos, speed, gcmd):
        toolhead = self.printer.lookup_object("toolhead")
        command = gcmd.get_command()
        # G28 uses a provisional Z frame. The scrub probes a rear tab, not
        # the bed. Neither has a reliable bed-contact height to stage from.
        if command not in ("G28", "PRTOUCH_SCRUB_PROBE"):
            contact_z = (gcmd.get_float("CONTACT_Z", self.position_endstop)
                         if command == "PRTOUCH_SAMPLE"
                         else self.position_endstop)
            self.stage_contact_approach(toolhead, contact_z)
        start_z = toolhead.get_position()[2]
        probe_distance = abs(start_z - pos[2])
        self._probing_move_active = True
        try:
            return self._probe_with_retry(
                toolhead, pos, speed, start_z, probe_distance)
        finally:
            self._probing_move_active = False

    def _probe_with_retry(self, toolhead, pos, speed, start_z, distance):
        homing = self.printer.lookup_object("homing")
        for retry in range(self.no_trigger_retries + 1):
            self._last_probe_no_trigger = False
            self._last_probe_cleanup_ok = False
            try:
                return homing.probing_move(self, pos, speed)
            except self.printer.command_error as error:
                if (
                    str(error) != "No trigger on probe after full movement"
                    or self.printer.is_shutdown()
                    or not self._last_probe_no_trigger
                    or not self._last_probe_cleanup_ok
                    or distance > self.no_trigger_retry_max_distance
                    or retry >= self.no_trigger_retries
                ):
                    raise
                homed = toolhead.get_status(self.reactor.monotonic())[
                    "homed_axes"
                ]
                if "z" not in homed:
                    raise
                self.gcode.respond_info(
                    "prtouch: no trigger; restoring Z=%.3f and "
                    "retrying (%d/%d)"
                    % (start_z, retry + 1, self.no_trigger_retries)
                )
                self._check_operation()
                toolhead.manual_move(
                    [None, None, start_z], self.lift_speed)
                toolhead.wait_moves()

    def _probe_one(self, gcmd):
        """Single touch sample."""
        if self._printer_probe is not None:
            session = self._printer_probe.start_probe_session(gcmd)
            try:
                session.run_probe(gcmd)
                result = session.pull_probed_results()[0]
                return [result.test_x, result.test_y, result.test_z]
            finally:
                session.end_probe_session()
        toolhead = self.printer.lookup_object("toolhead")
        curtime = self.reactor.monotonic()
        if "z" not in toolhead.get_status(curtime)["homed_axes"]:
            raise gcmd.error("prtouch: must home Z before probe")
        speed = gcmd.get_float("PROBE_SPEED", self.speed, above=0.0)
        pos = toolhead.get_position()
        pos[2] = self.z_position
        try:
            epos = self.probing_move(pos, speed, gcmd)
        finally:
            self.multi_probe_end()
        self.gcode.respond_info(
            "probe at %.3f,%.3f is z=%.6f" % (epos[0], epos[1], epos[2])
        )
        return epos[:3]

    def _multi_sample_probe_z(self, gcmd=None, expected_z=None):
        with self._probe_fan_scope():
            return self._collect_probe_z_samples(gcmd, expected_z)

    def _collect_probe_z_samples(self, gcmd=None, expected_z=None):
        samples = self.home_samples
        max_samples = max(self.home_max_samples, samples)
        max_noisy = self.home_max_noisy
        sample_range = self.home_sample_range
        sample_params = {
            "SAMPLES": "1",
            "SAMPLES_RESULT": "median",
            "SAMPLES_TOLERANCE": "999",
            "SAMPLES_TOLERANCE_RETRIES": "0",
        }
        if expected_z is not None:
            sample_params["CONTACT_Z"] = str(expected_z)
        if gcmd is not None:
            samples = gcmd.get_int("SAMPLES", samples, minval=1, maxval=50)
            max_samples = gcmd.get_int(
                "MAX_SAMPLES",
                max(max_samples, samples),
                minval=samples,
                maxval=100,
            )
            max_noisy = gcmd.get_int(
                "MAX_NOISY", max_noisy, minval=0, maxval=100
            )
            sample_range = gcmd.get_float(
                "SAMPLE_RANGE", sample_range, minval=0.0, maxval=1.0
            )
            for key in ("PROBE_SPEED", "LIFT_SPEED", "SAMPLE_RETRACT_DIST"):
                val = gcmd.get(key, None)
                if val is not None:
                    sample_params[key] = val
        window_size = samples + max_noisy
        sample_gcmd = self.gcode.create_gcode_command(
            "PRTOUCH_SAMPLE", "PRTOUCH_SAMPLE", sample_params
        )
        collected = []
        best = None
        rejected = []
        for attempt in range(1, max_samples + 1):
            epos = self._probe_one(sample_gcmd)
            if (expected_z is not None and
                    abs(epos[2] - expected_z) >
                    self.home_contact_max_deviation):
                rejected.append(epos[2])
                if len(rejected) >= 2:
                    break
            else:
                collected.append(epos[2])
                window = collected[-window_size:]
                if len(window) >= samples:
                    best = _best_subset(window, samples)
                    if best is not None and _sample_range(best) <= sample_range:
                        break
            if attempt < max_samples:
                self._retract_home_sample(sample_gcmd)
        if best is None or _sample_range(best) > sample_range:
            if rejected:
                raise self.printer.command_error(
                    "prtouch: %d contact(s) outside %.1fmm of expected "
                    "Z %.3f (last %.3f); clean the nozzle and verify Z "
                    "reference" % (len(rejected),
                                   self.home_contact_max_deviation,
                                   expected_z, rejected[-1]))
            raise self.printer.command_error(
                "prtouch: unable to find %d samples within %.4fmm "
                "after %d touches" % (samples, sample_range, max_samples)
            )
        return float(median(best)), collected, best

    def stage_contact_approach(self, toolhead, contact_z=None):
        if contact_z is None:
            contact_z = self.position_endstop
        slow_start = contact_z + _PRE_TOUCH_SLOW_START
        if toolhead.get_position()[2] > slow_start:
            toolhead.manual_move(
                [None, None, slow_start], self.home_travel_speed)
            toolhead.wait_moves()

    def _seed_z_homed_if_needed(self, toolhead):
        curtime = self.reactor.monotonic()
        if "z" in toolhead.get_status(curtime)["homed_axes"]:
            return False
        z_align = self.printer.lookup_object("z_align", None)
        if z_align is None:
            raise self.printer.command_error(
                "HOME_Z_PRECISE requires known Z or configured Z alignment"
            )
        z_align.start_prepare()
        z_align.wait_prepare_complete()
        z_align.perform_blocking_rise()
        return True

    cmd_HOME_Z_PRECISE_help = (
        "Home missing axes, clean at the waste area, and set precise Z. "
        "CLEAN=0 reuses an already prepared nozzle. "
        "CURRENT_XY=1 sets contact zero at the current X/Y position. "
        "Optional PRINT_TEMP applies thermal_expansion compensation."
    )

    def _get_extruder_temp(self):
        pheaters = self.printer.lookup_object("heaters")
        heater = pheaters.lookup_heater("extruder")
        temp, _target = heater.get_temp(self.reactor.monotonic())
        return float(temp)

    @contextmanager
    def _nozzle_ready_for_touch(self, preserve_xy=False, clean_temp=None,
                                wait_at_wastebin=None):
        """Clean at the waste area, then hold the touch temperature."""
        toolhead = self.printer.lookup_object("toolhead")
        heater = self.printer.lookup_object("heaters").lookup_heater(
            "extruder")
        temperature, saved_target = heater.get_temp(
            self.reactor.monotonic())
        sequence = self.printer.lookup_object("k2_homing_sequence", None)
        clearance = sequence.clearance if sequence is not None else 5.0
        if (sequence is not None
                and self.touch_temperature > sequence.probe_max_temperature):
            raise self.printer.command_error(
                "Touch temperature exceeds the Z probe limit")
        start = toolhead.get_position()[:2]
        if toolhead.get_position()[2] < clearance:
            toolhead.manual_move([None, None, clearance], self.lift_speed)
            toolhead.wait_moves()
        box = self.printer.lookup_object("box", None)
        if box is None:
            raise self.printer.command_error(
                "Precise Z cleaning requires the nozzle service area")
        detected, sensor_error = box.get_filament_sensor_state()
        previous = box.hotend_filament()
        if clean_temp is None:
            clean_temp = (previous.get("temperature") if previous else None)
        if clean_temp is None:
            clean_temp = self.clean_fallback_temperature
        clean_temp = float(clean_temp)
        touch_temp = self.touch_temperature
        if clean_temp < touch_temp:
            clean_temp = touch_temp
        if not math.isfinite(clean_temp):
            raise self.printer.command_error(
                "Invalid nozzle cleaning temperature")
        logging.info(
            "prtouch: cleaning for precise Z at %.0f C "
            "(filament_detected=%s sensor_error=%s)",
            clean_temp, detected, sensor_error)
        try:
            # Finish the move before heating: the nozzle must not ooze over
            # the print bed while it approaches the cleaning temperature.
            self.gcode.run_script_from_command("BOX_GO_TO_WASTEBIN")
            toolhead.wait_moves()
            if abs(temperature - clean_temp) > 2.0:
                self.gcode.respond_info(
                    "Waiting for the nozzle to reach %g C for cleaning."
                    % clean_temp)
            self.gcode.run_script_from_command("M109 S%g" % clean_temp)
            self.gcode.run_script_from_command("NOZZLE_CLEAN RETURN=0")
            if clean_temp > touch_temp:
                self.gcode.respond_info(
                    "Cooling the nozzle to %g C before probing." % touch_temp)
                self.gcode.run_script_from_command("M109 S%g" % touch_temp)
                # Remove anything deposited while cooling.
                self.gcode.run_script_from_command(
                    "NOZZLE_CLEAN RETURN=0 SCRUB=0")
            # Let the nozzle relax at the waste area after cleaning.
            toolhead.dwell(2.0)
            toolhead.wait_moves()
            if wait_at_wastebin is not None:
                wait_at_wastebin()
                # Clear residue from the time spent waiting over the bin.
                self.gcode.run_script_from_command(
                    "NOZZLE_CLEAN RETURN=0 SCRUB=0")
            # Subsequent probe moves use toolhead.manual_move directly. Exit
            # the rear service area through its routed corridor first.
            target_xy = start if preserve_xy else self.home_xy
            box.service_zone.manual_move(
                [target_xy[0], target_xy[1], None, None],
                box.travel_velocity / 60.0)
            toolhead.wait_moves()
            yield
        finally:
            self.gcode.run_script_from_command("M104 S%g" % saved_target)

    def cmd_PREPARE_Z(self, gcmd):
        self._prepare_z(gcmd)

    def cmd_PREPARE_PRINT_Z(self, gcmd):
        self._prepare_z(gcmd, print_warmup=True)

    def _prepare_z(self, gcmd, print_warmup=False):
        require_z_homing_allowed(self.printer, gcmd)
        scan_reference = gcmd.get_int("SCAN_REFERENCE", 0, minval=0, maxval=1)
        tilt_available = self.printer.lookup_object("z_tilt", None) is not None
        tilt = gcmd.get_int("TILT", int(tilt_available), minval=0, maxval=1)
        if tilt and not tilt_available:
            raise gcmd.error("TILT=1 requires Z tilt support")
        clean_temp = gcmd.get_float("CLEAN_TEMP", None,
                                    minval=self.touch_temperature)
        bed_temp = None
        if print_warmup:
            warmup = self.printer.lookup_object("k2_print_warmup")
            print_bed_temp = gcmd.get_float("BED_TEMP", minval=0.)
            chamber_temp = gcmd.get_float(
                "CHAMBER_TEMP", 0., minval=0.,
                maxval=warmup.max_chamber_target)
        else:
            bed_temp = gcmd.get_float("BED_TEMP", None, above=0.)
        sequence = self.printer.lookup_object("k2_homing_sequence", None)
        if sequence is not None:
            heater = self.printer.lookup_object("heaters").lookup_heater(
                "extruder")
            temperature, target = heater.get_temp(self.reactor.monotonic())
            if max(temperature, target) > sequence.probe_max_temperature:
                raise gcmd.error("Cool the nozzle before preparing Z")
        self.gcode.run_script_from_command("BED_MESH_CLEAR")
        if bed_temp is not None:
            self.gcode.run_script_from_command("M140 S%g" % bed_temp)
        self.gcode.run_script_from_command("HOME_IF_NEEDED AXIS=XYZ")
        if clean_temp is None:
            box = self.printer.lookup_object("box", None)
            if (box is not None
                    and box.change_engine.can_wipe_loaded_print_filament()):
                clean_temp = self.touch_temperature

        # Resolve the operation's policy once. Warmup and standalone
        # callers execute the same prepared-reference sequence.
        prepare = partial(
            self._complete_z_preparation, gcmd, clean_temp=clean_temp,
            bed_temp=bed_temp, tilt=bool(tilt),
            inspect_pad=bool(print_warmup or scan_reference or tilt))
        if print_warmup:
            warmup.warmup(gcmd, print_bed_temp, chamber_temp, True, prepare)
        else:
            prepare()

    def _complete_z_preparation(self, gcmd, wait_at_wastebin=None, *,
                                clean_temp, bed_temp, tilt, inspect_pad):
        """Prepare the nozzle and establish one final Z reference."""
        with self._nozzle_ready_for_touch(
                clean_temp=clean_temp, wait_at_wastebin=wait_at_wastebin):
            if bed_temp is not None:
                gcmd.respond_info(
                    "Waiting for the bed to reach %g C." % bed_temp)
                self.gcode.run_script_from_command("M190 S%g" % bed_temp)
            if tilt:
                self._run_native_z_tilt(gcmd)
            if inspect_pad:
                self._auto_scrub(gcmd)
            # The nozzle is already prepared. Never start a second clean.
            self.gcode.run_script_from_command("HOME_Z_PRECISE CLEAN=0")

    def _run_native_z_tilt(self, gcmd):
        """Correct mechanical tilt without entering the public Z macro."""
        params = gcmd.get_command_parameters()
        args = ["%s=%s" % (key, value)
                for key, value in params.items()
                if key not in ("TILT", "CLEAN_TEMP", "BED_TEMP",
                               "CHAMBER_TEMP", "SCAN_REFERENCE")]
        if "SAMPLES" not in params:
            args.append("SAMPLES=3")
        self.gcode.run_script_from_command(
            "Z_TILT_ADJUST_BASE " + " ".join(args))

    def cmd_HOME_Z_PRECISE(self, gcmd):
        require_z_homing_allowed(self.printer, gcmd)
        current_xy = bool(gcmd.get_int("CURRENT_XY", 0, minval=0, maxval=1))
        scan_reference = gcmd.get_int("SCAN_REFERENCE", 0, minval=0, maxval=1)
        clean = bool(gcmd.get_int("CLEAN", 1, minval=0, maxval=1))
        clean_temp = (gcmd.get_float("CLEAN_TEMP", None,
                                     minval=self.touch_temperature)
                      if clean else None)
        sequence = self.printer.lookup_object("k2_homing_sequence", None)
        if sequence is not None:
            heater = self.printer.lookup_object("heaters").lookup_heater(
                "extruder")
            temperature, target = heater.get_temp(self.reactor.monotonic())
            if max(temperature, target) > sequence.probe_max_temperature:
                raise gcmd.error("Cool the nozzle before precise Z homing")
        toolhead = self.printer.lookup_object("toolhead")
        homed = toolhead.get_status(self.reactor.monotonic())["homed_axes"]
        if current_xy and any(axis not in homed for axis in "xyz"):
            raise gcmd.error("Home XYZ before CURRENT_XY=1")
        if not current_xy:
            missing = [axis for axis in "yxz" if axis not in homed]
            if missing:
                self.gcode.run_script_from_command(
                    "G28 " + " ".join(axis.upper() for axis in missing))
            # The K2 sequence wipes during G28 Z. Other homing paths, such
            # as the bundled safe_z_home profile, do not.
        if clean:
            with self._nozzle_ready_for_touch(
                    preserve_xy=current_xy, clean_temp=clean_temp):
                if current_xy and scan_reference:
                    self._auto_scrub(gcmd)
                return self._managed_home(gcmd, current_xy=current_xy)
        return self._managed_home(gcmd, current_xy=current_xy)

    def _managed_home(self, gcmd, current_xy=False):
        homing = self.printer.lookup_object("homing")
        owned = not homing._session_active
        try:
            if owned:
                homing._start_managed_homing_session("Z")
            homing._check_homing_cancelled()
            result = self._cmd_HOME_Z_PRECISE(gcmd, current_xy=current_xy)
            homing._check_homing_cancelled()
            if owned:
                homing._finish_managed_homing_session()
            return result
        except Exception as exc:
            if homing._session_active:
                homing.request_homing_abort(str(exc))
            raise
        finally:
            if owned and homing._session_active:
                try:
                    homing._restore_homing_stall_mode()
                finally:
                    if not homing.is_homing_abort_in_progress():
                        homing.end_homing_session()

    def _cmd_HOME_Z_PRECISE(self, gcmd, current_xy=False):
        toolhead = self.printer.lookup_object("toolhead")
        curtime = self.reactor.monotonic()
        homed = toolhead.get_status(curtime)["homed_axes"]
        if "x" not in homed or "y" not in homed:
            raise gcmd.error("prtouch: must home X/Y before HOME_Z_PRECISE")

        if current_xy and "z" not in homed:
            raise gcmd.error("prtouch: must home XYZ for CURRENT_XY=1")
        contact_z = 0.0 if current_xy else self.position_endstop
        travel_speed = gcmd.get_float(
            "TRAVEL_SPEED", self.home_travel_speed, above=0.0
        )
        z_hop = gcmd.get_float("Z_HOP", self.home_z_hop, above=0.0)
        print_temp = gcmd.get_float("PRINT_TEMP", None, minval=0.0)

        thermal_comp = 0.0
        touch_temp = None
        if print_temp is not None:
            if self.thermal_expansion <= 0.0:
                raise gcmd.error(
                    "prtouch: PRINT_TEMP requires thermal_expansion "
                    "in [prtouch] config"
                )
            touch_temp = self._get_extruder_temp()
            thermal_comp = _thermal_z_comp(
                self.thermal_expansion, print_temp, touch_temp
            )

        gcmd.respond_info(
            "Checking where the nozzle touches the bed to set Z zero.")
        z_was_unhomed = "z" not in homed
        try:
            if z_was_unhomed:
                self._seed_z_homed_if_needed(toolhead)

            pos = toolhead.get_position()
            self._check_operation()
            toolhead.manual_move([None, None, pos[2] + z_hop], travel_speed)
            self._check_operation()
            if not current_xy:
                toolhead.manual_move(
                    [self.home_xy[0], self.home_xy[1], None], travel_speed
                )
            toolhead.wait_moves()

            trigger_z, collected, best = self._multi_sample_probe_z(
                gcmd, expected_z=contact_z)
            toolhead.get_last_move_time()  # sync print_time before rewriting Z
            pos = toolhead.get_position()
            # Contact becomes z_offset - thermal_comp so hotter print tip
            # lands at z_offset after nozzle growth.
            pos[2] = pos[2] - trigger_z + contact_z - thermal_comp
        finally:
            if z_was_unhomed:
                toolhead.get_kinematics().clear_homing_state("z")

        self._check_operation()
        toolhead.set_position(pos, homing_axes="z")
        pos = toolhead.get_position()
        pos[2] = _POST_HOME_LIFT
        self._check_operation()
        toolhead.manual_move([None, None, pos[2]], self.lift_speed)
        toolhead.wait_moves()
        gcode_move = self.printer.lookup_object("gcode_move", None)
        if gcode_move is not None:
            gcode_move.reset_last_position()
        msg = (
            "prtouch: Z home at (%.3f, %.3f) z=%.4f "
            "(median=%.4f range=%.4f attempts=%d)"
            % (
                pos[0],
                pos[1],
                contact_z - thermal_comp,
                trigger_z,
                _sample_range(best),
                len(collected),
            )
        )
        if print_temp is not None:
            msg += (
                " thermal=%.4fmm (touch=%.1fC print=%.1fC rate=%.6fmm/C)"
                % (
                    thermal_comp,
                    touch_temp,
                    print_temp,
                    self.thermal_expansion,
                )
            )
        gcmd.respond_info(msg)

    def _retract_home_sample(self, gcmd):
        retract = gcmd.get_float(
            "SAMPLE_RETRACT_DIST", self.sample_retract_dist, above=0.0
        )
        lift_speed = gcmd.get_float("LIFT_SPEED", self.lift_speed, above=0.0)
        toolhead = self.printer.lookup_object("toolhead")
        pos = toolhead.get_position()
        self._check_operation()
        toolhead.manual_move([None, None, pos[2] + retract], lift_speed)

    def _zone_manual_move(self, coord, speed):
        if self._extended_zone is None:
            raise self.printer.command_error(
                "PRTOUCH_SCRUB requires [extended_zone_transform]")
        self._check_operation()
        self._extended_zone.manual_move(coord, speed)

    def _scrub_probe(self, probe_gcmd, hold_ratio=1.0):
        previous = self._pres_hold_ratio
        self._pres_hold_ratio = hold_ratio
        try:
            return self._probe_one(probe_gcmd)[2]
        finally:
            self._pres_hold_ratio = previous

    def _scrub_probe_line(self, toolhead, probe_gcmd, start, end):
        values = []
        for point in (start, end):
            self._zone_manual_move(
                [point[0], point[1], None], self.home_travel_speed
            )
            toolhead.wait_moves()
            values.append(self._scrub_probe(probe_gcmd))
            self._retract_home_sample(probe_gcmd)
        if abs(values[1] - values[0]) > prtouch_pad.MAX_SPREAD:
            raise self.printer.command_error(
                "prtouch: scrub endpoints differ by more than 0.500mm"
            )
        return values

    def _scrub_round_trip(
        self, toolhead, start, end, z_start, z_center, z_end, depth
    ):
        center = [
            0.5 * (start[0] + end[0]),
            0.5 * (start[1] + end[1]),
        ]
        clear_z = max(z_start, z_center, z_end) + self.sample_retract_dist
        self._zone_manual_move([None, None, clear_z], self.lift_speed)
        self._zone_manual_move(
            [start[0], start[1], None], self.home_travel_speed
        )
        self._zone_manual_move([None, None, z_start - depth], self.lift_speed)
        toolhead.wait_moves()
        self._zone_manual_move(
            [center[0], center[1], z_center - depth], self.scrub_speed
        )
        self._zone_manual_move(
            [end[0], end[1], z_end - depth], self.scrub_speed
        )
        self._zone_manual_move(
            [center[0], center[1], z_center - depth], self.scrub_speed
        )
        self._zone_manual_move(
            [start[0], start[1], z_start - depth], self.scrub_speed
        )
        toolhead.wait_moves()
        self._zone_manual_move([None, None, clear_z], self.lift_speed)
        toolhead.wait_moves()

    def _scrub_lift(self, toolhead):
        pos = toolhead.get_position()
        z_max = self.config.getsection("stepper_z").getfloat("position_max")
        lift_z = min(pos[2] + self.sample_retract_dist, z_max)
        if lift_z > pos[2]:
            self._zone_manual_move([None, None, lift_z], self.lift_speed)
            toolhead.wait_moves()

    def _check_pad_contact(self, gcmd, toolhead, sequence):
        self._check_operation()
        require_z_homing_allowed(self.printer, gcmd)
        now = self.reactor.monotonic()
        axes = toolhead.get_status(now)["homed_axes"]
        if not all(axis in axes for axis in "xyz"):
            raise gcmd.error("Automatic scrub requires homed XYZ")
        heater = self.printer.lookup_object("heaters").lookup_heater(
            "extruder")
        if not all(math.isfinite(t) and t <= sequence.probe_max_temperature
                   for t in heater.get_temp(now)):
            raise gcmd.error("Cool the nozzle before automatic scrub")

    def _pad_row(self, gcmd, toolhead, sequence, scan, line, y):
        values = []
        for x in line.points():
            self._zone_manual_move([x, y, None], self.home_travel_speed)
            toolhead.wait_moves()
            taps = []
            for repeat in range(2):
                self._check_pad_contact(gcmd, toolhead, sequence)
                z = self._scrub_probe(gcmd)
                if not (self.z_position < z - scan.depth
                        and abs(z - self.position_endstop)
                        <= self.home_contact_max_deviation
                        and z + self.sample_retract_dist <= sequence.clearance):
                    return None
                if repeat == 0:
                    self._retract_home_sample(gcmd)
                else:
                    self._zone_manual_move(
                        [None, None, sequence.clearance], self.lift_speed)
                toolhead.wait_moves()
                taps.append(z)
            if _sample_range(taps) > scan.tolerance:
                return None
            values.append(median(taps))
        return values

    def _identify_pad(self, gcmd, toolhead, sequence, scan):
        selected = None
        for line in (scan.original, scan.flipped):
            rows = []
            for y in (scan.far_y, scan.near_y, line.y):
                row = self._pad_row(gcmd, toolhead, sequence, scan, line, y)
                if row is None:
                    return None
                rows.append(row)
            signature = prtouch_pad.classify(scan, rows)
            if signature == 'flat':
                continue
            if signature != 'recess' or selected is not None:
                return None
            selected = line, rows
        return selected

    def _auto_scrub(self, gcmd):
        if not self.auto_scrub or self._extended_zone is None:
            return
        sequence = self.printer.lookup_object("k2_homing_sequence", None)
        toolhead = self.printer.lookup_object("toolhead")
        limits = toolhead.get_kinematics().limits
        scan = prtouch_pad.plan(self, sequence, limits)
        if scan is None:
            return
        self._check_pad_contact(gcmd, toolhead, sequence)
        start = toolhead.get_position()[:2]
        with self._probe_fan_scope():
            self._zone_manual_move(
                [None, None, sequence.clearance], self.lift_speed)
            selected = self._identify_pad(
                self._scrub_command(), toolhead, sequence, scan)
            if selected is not None:
                line, rows = selected
                self._finish_pad_scan(gcmd, toolhead, sequence, scan,
                                      line, rows)
            # Only return on success or inconclusive identification. A real
            # motion/probe fault must propagate without speculative XY moves.
            self._zone_manual_move(
                [None, None, sequence.clearance], self.lift_speed)
            self._zone_manual_move([*start, None], self.home_travel_speed)
            toolhead.wait_moves()

    def _finish_pad_scan(self, gcmd, toolhead, sequence, scan, line, rows):
        # The first candidate may have been sampled well before the second.
        # Recheck it in place instead of trusting an elapsed-time estimate.
        fresh = self._pad_row(self._scrub_command(), toolhead, sequence,
                              scan, line, line.y)
        if fresh is None or any(abs(a - b) > scan.tolerance
                                for a, b in zip(fresh, rows[-1])):
            return
        if prtouch_pad.classify(scan, rows[:2] + [fresh]) != 'recess':
            return
        first = (line.left, line.y)
        last = (line.right, line.y)
        self._zone_manual_move([*first, None], self.home_travel_speed)
        toolhead.wait_moves()
        self._check_pad_contact(gcmd, toolhead, sequence)
        limits = toolhead.get_kinematics().limits
        if prtouch_pad.plan(self, sequence, limits) == scan:
            self._scrub_round_trip(
                toolhead, first, last, *fresh, scan.depth)

    def _scrub_command(self):
        return self.gcode.create_gcode_command(
            "PRTOUCH_SCRUB_PROBE",
            "PRTOUCH_SCRUB_PROBE",
            {
                "SAMPLES": "1",
                "SAMPLES_RESULT": "median",
                "SAMPLES_TOLERANCE": "999",
                "SAMPLES_TOLERANCE_RETRIES": "0",
            },
        )

    cmd_PRTOUCH_SCRUB_help = (
        "Detect the flexible rear bed tab and scrub the nozzle against it."
    )

    def cmd_PRTOUCH_SCRUB(self, gcmd):
        with self._probe_fan_scope():
            return self._cmd_PRTOUCH_SCRUB(gcmd)

    def _cmd_PRTOUCH_SCRUB(self, gcmd):
        if self._extended_zone is None:
            raise gcmd.error("PRTOUCH_SCRUB requires [extended_zone_transform]")
        self.gcode.run_script_from_command("HOME_IF_NEEDED AXIS=XYZ")
        toolhead = self.printer.lookup_object("toolhead")
        probe_gcmd = self._scrub_command()
        try:
            y = random.uniform(self.scrub_y_min, self.scrub_y_max)
            start = (self.scrub_x_start, y)
            end = (self.scrub_x_end, y)
            self._scrub_lift(toolhead)

            center = [
                0.5 * (start[0] + end[0]),
                0.5 * (start[1] + end[1]),
            ]
            self._zone_manual_move(
                [center[0], center[1], None], self.home_travel_speed
            )
            toolhead.wait_moves()
            deflections = []
            normal_zs = []
            for _sample in range(3):
                normal_z = self._scrub_probe(probe_gcmd)
                normal_zs.append(normal_z)
                self._retract_home_sample(probe_gcmd)
                high_z = self._scrub_probe(
                    probe_gcmd, self.scrub_detect_hold_ratio
                )
                self._retract_home_sample(probe_gcmd)
                deflections.append(abs(normal_z - high_z))
            deflection = round(float(median(deflections)), 6)
            tab_detected = deflection > self.scrub_detect_deflection
            depth = (
                self.scrub_tab_depth
                if tab_detected
                else self.scrub_no_tab_depth
            )
            gcmd.respond_info(
                "prtouch: %s: deflection %.4fmm %s %.4fmm; "
                "wiping %.3fmm deep at %.1fmm/s"
                % (
                    "tab detected" if tab_detected else "no tab",
                    deflection,
                    ">" if tab_detected else "<=",
                    self.scrub_detect_deflection,
                    depth,
                    self.scrub_speed,
                )
            )

            z_start, z_end = self._scrub_probe_line(
                toolhead, probe_gcmd, start, end
            )
            z_center = float(median(normal_zs))
            center_offset = z_center - 0.5 * (z_start + z_end)
            passes = 0
            shortened = 0.0
            for passes in range(1, 4):
                self._scrub_round_trip(
                    toolhead, start, end, z_start, z_center, z_end, depth
                )
                next_start, next_end = self._scrub_probe_line(
                    toolhead, probe_gcmd, start, end
                )
                shortened = 0.5 * (z_start + z_end) - 0.5 * (
                    next_start + next_end
                )
                z_start, z_end = next_start, next_end
                z_center = 0.5 * (z_start + z_end) + center_offset
                if shortened < 0.01:
                    break
            gcmd.respond_info(
                "prtouch: scrub tab=%s deflection=%.4fmm depth=%.3fmm "
                "passes=%d shorten=%.4fmm"
                % (tab_detected, deflection, depth, passes, shortened)
            )
        except self.printer.command_error as error:
            self.multi_probe_end()
            homed = toolhead.get_status(self.reactor.monotonic())["homed_axes"]
            if self.printer.is_shutdown() or not all(
                axis in homed for axis in "xyz"
            ):
                raise
            gcmd.respond_info("prtouch: scrub stopped: %s" % (error,))
        finally:
            try:
                self._scrub_lift(toolhead)
            except Exception:
                logging.exception("prtouch: scrub cleanup lift")


def load_config(config):
    prtouch = PRTouchEndstopWrapper(config)
    if prtouch.register_as_probe:
        pprobe = _PRTouchPrinterProbe(config, prtouch)
        prtouch._printer_probe = pprobe
        config.get_printer().add_object("probe", pprobe)
    return prtouch

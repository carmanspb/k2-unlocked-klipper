# Copyright (C) 2026  36573259+Jacob10383@users.noreply.github.com
# Ported from Jacob10383/kalico at
# ae3c05e7449bfa6343ae26e9a7fe59dafed14350,
# klippy/extras/chamber_heater_circulation_fan.py.
# Modified for K2 Unlocked Klipper on 2026-11-27.
# Source for these modifications:
# https://github.com/carmanspb/k2-unlocked-klipper
# This file may be distributed under the terms of the GNU GPLv3 license.
# Chamber heater circulation fan control based on heater pwm

import math

from . import fan, pulse_counter

PIN_MIN_TIME = 0.100
POLL_INTERVAL = 1.0
HEATER_PWM_THRESHOLD = 0.01
TACH_SAMPLE_TIME = 1.0
TACH_MAX_SAMPLE_AGE = 3 * TACH_SAMPLE_TIME


class RequiredTachometer:
    """Independent, freshness-checked RPM from a native MCU edge counter."""

    def __init__(self, printer, pin, ppr, poll_time):
        self.reactor = printer.get_reactor()
        self.ppr = ppr
        self.last_receipt = self.last_sample = None
        self.last_time = self.last_count = None
        self.rpm = 0.0
        self.counter = pulse_counter.MCU_counter(
            printer, pin, TACH_SAMPLE_TIME, poll_time)
        self.counter.setup_callback(self._sample)

    def _sample(self, sample_time, count, count_time):
        now = self.reactor.monotonic()
        if (not math.isfinite(sample_time) or not math.isfinite(count_time)
                or (self.last_sample is not None
                    and sample_time <= self.last_sample)):
            self.rpm = 0.0
            return

        # After a missing report, require two fresh samples again instead of
        # averaging old edges across the gap. Native MCU_counter unwraps
        # the 32-bit hardware count; the mask keeps the delta modulo 32
        # bits even if an out-of-order sample was discarded.
        rpm = 0.0
        if (self.last_receipt is not None
                and 0 <= now - self.last_receipt < TACH_MAX_SAMPLE_AGE):
            delta_time = count_time - self.last_time
            delta_count = (count - self.last_count) & 0xffffffff
            if delta_time > 0 and delta_count:
                rpm = delta_count / delta_time * 30. / self.ppr
        self.rpm = rpm if math.isfinite(rpm) and rpm > 0 else 0.0
        self.last_receipt = now
        self.last_sample = sample_time
        self.last_time = count_time if self.rpm else sample_time
        self.last_count = count

    def get_rpm(self, eventtime):
        if (self.last_receipt is None
                or not 0 <= eventtime - self.last_receipt
                < TACH_MAX_SAMPLE_AGE):
            return 0.0
        return self.rpm


class ChamberHeaterCirculationFan:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.printer.load_object(config, "heaters")
        self.print_stats = self.printer.load_object(config, "print_stats")
        self.heater_name = config.get("heater", "chamber_heater")
        self.fluidd_alias = config.get(
            "fluidd_alias", "heater_fan %s" % (self.name,)
        )
        self.preheat_speed = config.getfloat(
            "preheat_speed", 1.0, minval=0.0, maxval=1.0
        )
        self.printing_speed = config.getfloat(
            "printing_speed", 0.30, minval=0.0, maxval=1.0
        )
        if not all(
            math.isfinite(value)
            for value in (self.preheat_speed, self.printing_speed)
        ):
            raise config.error("Circulation speeds must be finite")
        pins = config.getlist("tachometer_pins", None)
        self.required_tachometers = {}
        if pins is not None:
            if config.get("tachometer_pin", None) is not None:
                raise config.error(
                    "Use either tachometer_pin or tachometer_pins, not both")
            if len(pins) < 2 or any(not pin for pin in pins):
                raise config.error("tachometer_pins requires two or more pins")
            if len(set(pins)) != len(pins):
                raise config.error("tachometer_pins must be distinct")
            ppr = config.getint("tachometer_ppr", 2, minval=1)
            poll_time = config.getfloat(
                "tachometer_poll_interval", 0.0015, above=0.)
            if not math.isfinite(poll_time):
                raise config.error("Tachometer poll interval must be finite")
            self.required_tachometers = {
                pin: RequiredTachometer(self.printer, pin, ppr, poll_time)
                for pin in pins
            }
        self.fan = fan.Fan(config, default_shutdown_speed=0.0)
        self.heater = None
        self.last_speed = 0.0
        if self.fluidd_alias:
            self.printer.add_object(self.fluidd_alias, self)
        self.printer.register_event_handler("klippy:ready", self._handle_ready)

    def _handle_ready(self):
        pheaters = self.printer.lookup_object("heaters")
        self.heater = pheaters.lookup_heater(self.heater_name)
        reactor = self.printer.get_reactor()
        reactor.register_timer(
            self._callback, reactor.monotonic() + PIN_MIN_TIME
        )

    def _actual_printing(self, eventtime):
        status = self.print_stats.get_status(eventtime)
        return (
            status.get("state") == "printing"
            and status.get("print_duration", 0.0) > 0.0
        )

    def _callback(self, eventtime):
        if self.printer.is_shutdown():
            return self.printer.get_reactor().NEVER
        heater_status = self.heater.get_status(eventtime)
        power = heater_status.get("power", 0.0)

        speed = 0.0
        if power > HEATER_PWM_THRESHOLD:
            if self._actual_printing(eventtime):
                speed = self.printing_speed
            else:
                speed = self.preheat_speed

        if speed != self.last_speed:
            self.last_speed = speed
            curtime = self.printer.get_reactor().monotonic()
            print_time = self.fan.get_mcu().estimated_print_time(curtime)
            self.fan.set_speed(speed, print_time + PIN_MIN_TIME)
        return eventtime + POLL_INTERVAL

    def get_status(self, eventtime):
        status = self.fan.get_status(eventtime)
        if self.required_tachometers:
            if eventtime is None:
                eventtime = self.printer.get_reactor().monotonic()
            rpm_by_pin = {pin: tach.get_rpm(eventtime)
                          for pin, tach in self.required_tachometers.items()}
            # All channels are required. Do not let one spinning fan
            # conceal a stalled or unavailable tachometer.
            status = dict(status, rpm=min(rpm_by_pin.values()),
                          rpm_by_pin=rpm_by_pin)
        return status


def load_config_prefix(config):
    return ChamberHeaterCirculationFan(config)

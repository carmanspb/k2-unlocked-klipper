# K2 thermal and fan supervision

These GPLv3 modules were ported from
[Jacob10383/kalico at ae3c05e](https://github.com/Jacob10383/kalico/tree/ae3c05e7449bfa6343ae26e9a7fe59dafed14350/klippy/extras):
`fan_feedback`, `chamber_heater_circulation_fan`, `ptc_power_limiter` and
`temperature_fan_manual_floor`. Source attribution is retained in each file.

## Fan feedback and heater interlock

`[fan_feedback]` reads native fan tachometer status. Each configured fan can
have one shutdown, pause or warning policy. A shutdown policy turns off the
configured `shutdown_heaters` through their heater objects and requests printer
shutdown; it does not depend on an M141 macro. The default protected heater
object is `heater_generic chamber_heater`.

A fan commanded on with zero or unavailable RPM starts a stall interval.
Confirmation uses elapsed reactor time, with a default 20-second interval.
Recovery or a commanded-off fan clears that interval. Missing telemetry during
operation does not disable monitoring. Every monitored fan must supply a native
`tachometer_pin`; missing fan objects or absent tachometer support fail startup.

Pause-policy faults pause an active print and warn otherwise. Warning repeats
are bounded by `repeat_warn_seconds`. Fan object names, displayed names and
policy lists must match the companion printer profile. Policy lists cannot
overlap. `FAN_FEEDBACK_STATUS` and `fan_feedback/status` expose the readings.

## Circulation and manual ventilation

`[chamber_heater_circulation_fan NAME]` runs its fan when reported chamber-heater
PWM exceeds the source threshold. It uses `preheat_speed` before extrusion has
started and `printing_speed` during actual printing. A zero heater output turns
the circulation request off. The physical pin remains owned by the fan object;
an optional status alias supports existing interfaces.

`[temperature_fan_manual_floor NAME]` adds a manual speed floor to one watermark
controlled temperature fan. Automatic cooling always has priority when it
requests a higher speed. The manual command is
`SET_TEMPERATURE_FAN_MANUAL_SPEED TEMPERATURE_FAN=NAME SPEED=VALUE`.
The imported temperature stages and hysteresis remain active. G-code mappings
such as M106 channel selection belong in k2-unlocked-config.

## PTC power budget

`[ptc_power_limiter]` caps the chamber heater's final requested PWM using the
reported bed-heater PWM and configured normalized full-load coefficients.
Very small available chamber power is reduced to zero. Invalid or unavailable
bed-power data forces zero chamber output and requests asynchronous shutdown,
which is safe to request from a temperature callback.

The default coefficients are source defaults, not measured electrical ratings.
The model limits chamber requests against the last reported bed output; it does
not measure current or guarantee instantaneous combined power during independent
bed-output transitions. Qualify the supply, coefficients and update timing on
hardware. A hardware electrical limit remains independent of this host policy.

## Validation and qualification

Run `python3 -m unittest discover -s test/k2` in the Klipper environment.
Tests cover elapsed stall confirmation, recovery, disabled fans, telemetry loss,
policy conflicts, heater shutdown without macros, available power, invalid bed
readings, small power caps, circulation stages and manual ventilation priority.

Before deployment, verify tach pulses per revolution and filtering, commanded
speed versus real fan rotation, spin-up allowance, stall response, chamber
heater cutoff, pause delivery, circulation direction, shutdown behavior and the
combined electrical load across heating transitions. Check the final configured
fan ownership and aliases. No live heating, fan operation, deployment or
controller flashing was performed.

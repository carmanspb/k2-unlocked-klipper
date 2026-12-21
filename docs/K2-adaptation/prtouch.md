# K2 PRTouch compatibility

The nozzle load-cell driver was ported from
[Jacob10383/kalico at ae3c05e](https://github.com/Jacob10383/kalico/blob/ae3c05e7449bfa6343ae26e9a7fe59dafed14350/klippy/extras/prtouch.py),
with GPLv3 attribution retained. Grant's
[protocol definitions](https://github.com/grant0013/K2-OpenKlipper/blob/main/klippy/extras/prtouch_open/mcu_protocol.py)
provided an additional check of the full upstream response formats.

## Probe ownership

With `register_as_probe: True`, `[prtouch]` owns the `probe` object and
`probe:z_virtual_endstop`. It implements upstream probe sessions, sample
averaging and `ProbeResult` values. As a nozzle-contact probe, it avoids applying
axis-twist correction a second time to its measurements.

With `register_as_probe: False`, the existing primary probe keeps those names.
The nozzle driver instead provides `prtouch:z_virtual_endstop` and its direct
commands. A mixed profile can select that pin as `[z_align] safety_endstop_pin`
without changing the primary probe's workflow. Do not configure two owners for
`probe`. Profiles and G-code macros belong in k2-unlocked-config.

This port does not add Jacob's Cartographer scan-calibration or axis-twist
workflow wrappers. Existing mixed Cartographer/PRTouch workflows remain the
integration point for those operations.

## Controller protocol and arming

The main controller captures step timing; the nozzle controller captures load
samples and drives the cross-MCU swap signal. Compatible Creality firmware is
required on both. Unmodified upstream MCU firmware does not provide these
PRTouch commands.

A touch arms step capture first, then pressure acquisition. Both controllers
must acknowledge the expected start marker with no error before an endstop
move can start. Timeout, shutdown, cancellation or an asserted swap signal
rejects arming. Release is checked after acquisition stops. Z stepper OIDs
must belong to the swap-input MCU; ADC pins must belong to the pressure MCU.

Nozzle-contact probing sets the K2 heatbreak fan to 60% and waits four seconds
for it to slow before arming. The speed stays reduced for the probe session and
is restored when the session ends or fails. The extruder motor fan remains at
its normal speed. `probe_heatbreak_fan_limit` and
`probe_heatbreak_fan_settle` in `[prtouch]` configure this behavior. The
partial-power tachometer reading is unreliable; verify actual heatbreak fan
rotation and cooling on each printer model.

Upstream response subscriptions retain separate acknowledgment state for each
source and OID. The wire protocol lacks a transaction ID, so delayed replies
and controller-specific acknowledgment timing remain hardware qualification
items. Limited no-trigger retries require successful cleanup and a bounded
travel distance; they do not turn arbitrary errors into retries.

## Direct operations

`HOME_Z_PRECISE` performs bounded multi-sample contact homing in a managed
homing session. It homes missing axes and prepares the nozzle for contact by
default. `CLEAN=0` lets a caller that already prepared it avoid another heat
and cleaning cycle. By default
it travels to configured `home_xy` and uses the
profile's `z_offset`. `CURRENT_XY=1` instead stays at the current X/Y and sets
nozzle contact to Z zero; it requires known XYZ. `PRINT_TEMP` optionally applies
configured thermal-expansion compensation. The K2 `G28 Z` sequence still uses
the probe for a single-contact home.

The precision mode defaults to three accepted contacts. Shared `PREPARE_Z`
clears the mesh, homes missing axes, moves the nozzle to the waste area,
heats it to the last known material temperature (or the 220 C fallback),
scrubs it, cools it to the configured touch temperature (140 C by default),
and gives it a final scraper pass. It holds that temperature during the
pause, Z motor alignment when present, and
`HOME_Z_PRECISE CLEAN=0`. The original nozzle target is restored even if
preparation or probing fails. `CLEAN_TEMP` overrides the cleaning temperature
for a standalone command or `PREPARE_Z`. No filament is extruded, and a clear
filament sensor does not skip cleaning because residue may remain on the tip.
`START_PRINT` and the K2 Plus `Z_TILT_ADJUST` use this same path.
Standalone `Z_TILT_ADJUST` starts heating the bed to its configured target
(40 C by default) before homing. It waits for the bed after the nozzle wipe
and before tilt probing. `START_PRINT` supplies its own bed temperature.
K2 Plus uses monitored bottom
alignment before its fast contact home; K2 Pro takes an initial contact to
establish safe Z travel. Failure invalidates homing state and runs coordinated
cleanup.

`PRTOUCH_SCRUB` retains Jacob's contact-based scrub implementation. It requires
an `[extended_zone_transform]` profile section, loaded during configuration.
The companion helper routes service travel through the configured X corridor
before crossing the standard Y boundary; unsafe targets and unsafe extruding
crossings are rejected. The helper also retains Jacob's service-position,
mesh/skew-aware travel and temporary cutter-envelope interfaces. Its contact
thresholds, tab geometry and allowed deflection require physical qualification.
It must not be invoked by an unqualified update or startup hook.

The driver retains pressure diagnostics and packed-frame decoding. Runtime
calibration, printer identity and measured values are not supplied by the port.

## Automatic rear cleaning before precise Z

The Plus and Pro profiles set `auto_scrub: True` in `[prtouch]`. The option
defaults to false when omitted. Print startup and standalone
`Z_TILT_ADJUST` enter the same driver sequence through `PREPARE_PRINT_Z`
and `PREPARE_Z TILT=1`, respectively. The driver resolves whether tilt
and pad inspection are needed before running the shared sequence:

1. Prepare the nozzle at the chute and finish any bed warmup.
2. Run native `Z_TILT_ADJUST_BASE` if tilt is requested. It does not
   invoke the public macro or repeat preparation.
3. Detect and scrub the rear pad once if requested and enabled.
4. Run `HOME_Z_PRECISE CLEAN=0` to establish the final Z reference without
   repeating nozzle preparation.

Print startup, tilt preparation and standalone Cartographer scans request
pad inspection. Cartographer passes `SCAN_REFERENCE=1` to `PREPARE_Z` for
standalone scans or to `HOME_Z_PRECISE CURRENT_XY=1 CLEAN=1` for direct
commissioning. A plain `PREPARE_Z TILT=0` without a scan request, prepared
scans and ordinary G28 skip detection.

`prtouch_pad.plan` mirrors the configured strip about the bed center and
keeps each stroke inside its exclusive footprint and the service corridor.
At each endpoint and midpoint, PRTouch repeats contacts on two bare rows
inside the mesh rectangle and on the strip. Equal row spacing gives an
expected surface height of twice the near reading minus the far reading.
A recess must exceed the propagated contact tolerance at all three points.
The opposite site must be flat.

The driver rechecks the selected recess, runs one round trip at the
shallower configured depth and returns to the reference XY. Unreachable
geometry or inconclusive readings leave the chute wipe as the only cleaning.
Probe and motion errors propagate. Each call discards its measurements.

`test/k2/test_prtouch_pad.py` exercises both orientations, route limits,
tilt, ambiguous readings, drift and faults with simulated contacts.
Set `K2_CONFIG_DIR` to the installed profile directory to run the same
tests against Config defaults.

## Validation

Run `python3 -m unittest discover -s test/k2` in the Klipper environment.
Simulations cover command formats, source-specific acknowledgments, rejected
arming, controller errors, timeout, shutdown, frame truncation, the upstream
probe session contract and rejection of assumed unknown-Z coordinates.

Before deployment, verify CS1237 settings, physical swap polarity, actual
pressure thresholds, both start acknowledgments, endstop termination, release,
loss of either controller, cancellation during arming, repeatability, thermal
compensation and scrub behavior. Check the exact profile's existing primary
probe and mixed workflow after enabling the secondary driver.
## Cartographer reference command

Cartographer commissioning calls `HOME_Z_PRECISE CURRENT_XY=1 CLEAN=1` after
its own `G28` and move to the reference point. This uses the same bounded
sampling and managed cancellation as center homing, without travel to `home_xy`.
`PRTOUCH_HOME` and `PRTOUCH_HOME_Z` were removed; migrate callers to
`HOME_Z_PRECISE`, using `CURRENT_XY=1` for the former current-position command.
This command does not select or calibrate Cartographer; its scan calibration
remains a separate step.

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
nozzle contact to Z zero; it requires known XYZ. The K2 `G28 Z` sequence still
uses the probe for a single-contact home.

The legacy one-time PRTouch thermal compensation has been removed. If a local
configuration contains `thermal_expansion` in `[prtouch]`, remove that option
before restarting Klipper. Remove `PRINT_TEMP` from any custom
`HOME_Z_PRECISE` command. This does not enable or configure Klipper's native
`[z_thermal_adjust]`.

If native `[z_thermal_adjust]` is configured, precise homing records its
measured sensor temperature at the accepted final contact through
`SET_Z_THERMAL_ADJUST REF_TEMP`. The existing contact coordinate rewrite
and clearance move synchronize the motion transform. The adjustment
remains native Klipper behavior, including recalculating on XY motion.
A nonzero coefficient and correction limits require hardware qualification;
the supplied printer profiles do not enable unqualified compensation.
This is independent of Cartographer's probe-temperature compensation.
See the
[upstream thermal adjustment reference](https://www.klipper3d.org/Config_Reference.html#z_thermal_adjust).

During a bottom-referenced rise, `G28` and `HOME_FOR_PRINT` end bed
inspection immediately before moving the head to `home_xy`. Set
`rise_center_z` in `[k2_homing_sequence]` to adjust this height (default
30 mm). The move respects the configured clearance and rise endpoint.
The auxiliary fan starts independently at `[z_align]`'s `blow_bed_start_z`
(60 mm on K2 Plus and Pro).

On K2 profiles with bottom alignment, `HOME_FOR_PRINT` always establishes
Z from the bottom, even when Z was already referenced. This gives Print Watch
one full inspection window per print start. Known XY axes can be reused.
A manual repeat `G28 Z` keeps the existing reference for the approach and
uses physical endstop protection without opening a camera window. Precise
preparation, pad cleaning and pause/resume travel do not start a second
inspection. Missing Z still requires an initial home.

`G28` requests that include Z turn off nozzle heating when the measured
temperature or target exceeds `probe_max_temperature` (150 C by default).
Bottom preparation, XY homing and the safe bed rise proceed during cooldown;
the sequence waits before nozzle contact. It checks the measured temperature
and target again at each Z contact. `HOME_FOR_PRINT` uses the same contact
gate and always turns off nozzle heat at startup. XY-only homing leaves nozzle
heating unchanged. Precise Z preparation still uses its configured touch
temperature (140 C by default).

The precision mode defaults to three accepted contacts. Shared `PREPARE_Z`
clears the mesh, homes missing axes, and wipes the nozzle at the waste area
at the configured touch temperature (140 C by default). It holds that
temperature through the pause, Z motor alignment when present, and
`HOME_Z_PRECISE CLEAN=0`. Standalone preparation restores the original nozzle
target. Successful print preparation keeps the touch temperature through mesh
preparation until `START_PRINT` requests the printing temperature. A failed
preparation restores the original target. `CLEAN_TEMP` overrides the cleaning temperature
for a standalone command or `PREPARE_Z`. A hotter override gets a final
scraper pass after cooling back to the touch temperature. The wipe runs
without extrusion and with either filament sensor state, since residue may
remain on the tip.
`START_PRINT` and the K2 Plus `Z_TILT_ADJUST` use this same path.
Standalone `Z_TILT_ADJUST` starts heating the bed to its configured target
(40 C by default) before homing. It waits for the bed after the nozzle wipe
and before tilt probing. `START_PRINT` supplies its own bed temperature.
K2 Plus uses monitored bottom
alignment before its fast contact home; K2 Pro takes an initial contact to
establish safe Z travel. Failure invalidates homing state and runs coordinated
cleanup.

The driver retains pressure diagnostics and packed-frame decoding. Runtime
calibration, printer identity and measured values are not supplied by the port.

## Rear cleaning pad

The Plus and Pro profiles enable `auto_scrub` in `[prtouch]`.
Set `scrub_pad_side` to the pad's actual location as viewed from the
front of the printer. The default is `right`. For a pad on the left,
use this local override:

```ini
[prtouch]
scrub_pad_side: left
```

Set `auto_scrub: False` when using a plate without a rear cleaning pad.
`PRTOUCH_SCRUB` runs an explicit wipe on the configured pad.

Print startup, standalone Z tilt, standalone Cartographer scan preparation
and precise homing with cleaning enabled each run one automatic wipe when
`auto_scrub` is enabled. The driver cleans at the chute, finishes any requested
bed warmup, then scratches the pad before tilt probing or precise homing.
It travels directly from the waste area to the pad, then routes to `home_xy`
or the saved XY for `CURRENT_XY=1`. It does not return to the probe position
before scratching. Ordinary G28, `HOME_Z_PRECISE CLEAN=0` and scans that
already have a prepared reference skip this automatic wipe. Manual
`PRTOUCH_SCRUB` retains its return to the starting XY position.

The right pad uses the configured `scrub_x_start`, `scrub_x_end` and
the midpoint of `scrub_y_min` and `scrub_y_max`. The left pad uses the
same strip mirrored in X about `home_xy`. The toolhead taps once at the
center of the strip. At that XY it moves directly to the contact height
minus `scrub_depth` (0.05 mm by default), then scrubs back and forth three
times at `scrub_speed` (100 mm/s by default). Each stroke spans up to 30 mm,
15 mm on either side of the tap point. The pad and service corridor can
shorten the stroke. Standalone scrubbing restores the entry gap or the
configured clearance, whichever is larger. Automatic preparation clears
the pad at probe lift speed and lowers the bed to the centering height
before crossing the bed. Existing
`scrub_no_tab_depth` values supply the default when `scrub_depth` is omitted.

`test/k2/test_prtouch_pad.py` covers either side on both models, the
single-tap wipe, exit lift, disabled scrubbing and the route and contact guards
with simulated hardware. Set `K2_CONFIG_DIR` to the installed model
profile directory to run those checks against Config defaults.

## Validation

Run `python3 -m unittest discover -s test/k2` in the Klipper environment.
Simulations cover command formats, source-specific acknowledgments, rejected
arming, controller errors, timeout, shutdown, frame truncation, the upstream
probe session contract and rejection of assumed unknown-Z coordinates.

Before deployment, verify CS1237 settings, physical swap polarity, actual
pressure thresholds, both start acknowledgments, endstop termination, release,
loss of either controller, cancellation during arming, repeatability and scrub
behavior. Check the exact profile's existing primary probe and mixed workflow
after enabling the secondary driver.
## Cartographer reference command

Cartographer commissioning calls `HOME_Z_PRECISE CURRENT_XY=1 CLEAN=1` after
its own `G28` and move to the reference point. This uses the same bounded
sampling and managed cancellation as center homing, without travel to `home_xy`.
`PRTOUCH_HOME` and `PRTOUCH_HOME_Z` were removed; migrate callers to
`HOME_Z_PRECISE`, using `CURRENT_XY=1` for the former current-position command.
This command does not select or calibrate Cartographer; its scan calibration
remains a separate step.

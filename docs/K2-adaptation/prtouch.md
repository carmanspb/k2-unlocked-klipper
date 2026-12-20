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

The Plus and Pro profiles request automatic cleaning with `auto_scrub: True`.
Klipper defaults to false for older profiles. Print warmup and Cartographer
reference preparation share the same check after chute cleaning and any
tilt adjustment. The scanner macros pass `SCAN_REFERENCE=1` for standalone
scan preparation and current-XY commissioning. A prepared scan reuses the
print reference. Ordinary G28 and standalone tilt do not request this check.

An empty `prtouch_pad.QUALIFIED` table keeps both models on chute cleaning.
Each entry needs measured data for both faces. At three X positions per
candidate the probe repeats contacts on two bare rows and the proposed
stroke. The difference from the local plate slope must fit the qualified
recess range at every position, with a flat result on the opposite side.
Only then can one round trip run. No reading survives the operation.

### Hardware acceptance before adding a qualification

1. Verify the installed profile, Z travel floor and nozzle clearance on both
   models. Check both faces with the front edge fixed. Map supported metal,
   clips, the chute and the scan mount. Confirm bare support under **every**
   reference and candidate tap even on the opposite face and plain plates.
   If support is missing, leave the profile unqualified.
2. Measure interior strokes excluding overlap. Stay inside X132–230 on Plus
   and X123–210 on Pro. The nominal mirrored starts at X127 and X105 are
   outside. Plus ships with standard/extended Y355/400 while the example
   uses Y352/380. Pro uses Y302/331. Validate routed entry, lift and exit
   against the installed limits before authorizing contact.
3. Measure repeatability, local slope, drift and recess distributions after
   the chute wipe and cooling at the configured touch temperature. Include
   hot and cold beds, tilt, worn and plain sheets, residue and both faces.
   Reject overlapping distributions. Establish limits for repeat spread,
   drop, sample age, safe pressure, depth and speed from those measurements.
4. Verify zero strokes on ambiguous or raised surfaces and one on each
   qualified face. Check no-trigger, cancellation, pause and retry recovery.
   Confirm a fresh decision after a flip and no action during G28.
5. Compare chute-only and automatic cycles for residue, surface damage,
   cycle time, final Z repeatability and scan reference accuracy. Verify
   commissioning returns to its reference XY and print scans never repeat
   the stroke. Record results separately for each model before release.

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

# K2 motor control

`klippy/extras/motor_control.py`, `motor_map.json` and `motion_limits.py` were
ported from [Jacob10383/kalico at ae3c05e](https://github.com/Jacob10383/kalico/tree/ae3c05e7449bfa6343ae26e9a7fe59dafed14350).
The GPLv3 notices are retained. The bundled motor source is maintained in this
repository; importing a newer reference version requires reviewing its local
adaptations and dependencies.

## Hardware and configuration contract

The mainboard bus uses the named `[serial_485 serial485]` transport. The
extruder is reached through `[mcu nozzle_mcu]` using the controller's
`config_transparent`, `transparent_send` and `transparent_response` protocol.
This requires compatible Creality controller firmware. Upstream MCU firmware
does not supply these commands; this port does not flash controllers.

The `[motor_control]` section selects the closed-loop axes with `motor_axes`.
The Plus layout uses `x,y,z,z1`; the reference Pro layout uses `x,y` and has a
different Z driver. The extruder is managed separately. STEP/DIR straps come
from the corresponding `[stepper_*]` sections, including pin inversion.
Stall inputs default to the reference Plus layout and can be overridden with
`motor_<axis>_stall`. The profile must permit the intentional sharing of
stall inputs with homing endstops. Board pin mappings require qualification.

`mcu_temperature_sensors` selects managed axes to expose as temperature
objects, or `none`. Optional `<axis>_<parameter>` settings request live RAM
overrides. These are read back after application. The map contains parameter
definitions and reference values, not a reference printer's calibration.
Factory calibration IDs `0x09`, `0x0a` and `0x19` cannot be startup overrides.
Profiles, macros and tuning values belong in `k2-unlocked-config`.

## Startup and readiness

After `serial_485:ready`, startup straps the mainboard motor addresses,
broadcasts the wake command and probes the selected axes. It restores strap
outputs on failure, discovers the extruder's runtime address, sets normal
protection modes, clears and rechecks latched faults, applies explicit RAM
overrides and verifies calibration readbacks.

The `motor_control` status object's `motor_ready` remains false until these
steps succeed. Missing motors, persistent protection errors, failed overrides
or unreadable/invalid calibration prevent readiness. Report terminal failures
through `MOTOR_STATUS` and the console. Startup sends the no-acknowledgement
wake broadcast once, then probes each expected address once. A missing or
ambiguous response does not justify repeating the wake or restarting the
whole sequence. Existing verified protection-clear steps remain available
when a controller explicitly reports a fault. Resolve unverified outcomes
before starting another operation; an idle manual startup is not evidence
that a fenced response is safe to reuse.
Before startup XY motion, Klipper completes the scheduled standard-MCU enable
and stepper reset operations and rechecks the motion boundary. The Hardware Bus
service waits for verified enabled status using its versioned readiness policy.
It reports a device deadline or uncertainty explicitly; Klipper never repeats
that observation or adds a fixed enable dwell. The same condition applies when
homing must enable either XY motor. Neither loading the module nor ordinary
startup saves controller flash.
The reference's automatic extruder flash-default repair was excluded.
Discovery and startup retry require an idle motion queue and disabled motors;
printing, paused jobs, active homing and pending fault cleanup block them.
Position is invalidated before address strapping so subsequent motion must
establish a fresh reference. Calibration and parameter writes use the same
idle checks. Cutter calibration permits enabled motors while idle because
it performs its own controlled movement.

Temperature sampling and periodic protection queries begin after readiness.
Stall input events request immediate protection verification. Kinematic motor
faults stop the printer; extruder faults pause an active print and attempt a
verified clear. Warning codes are reported separately from error codes.
A shared-bus I/O failure clears readiness and requests printer shutdown.

## Upstream adaptations

- Transparent responses use upstream `register_serial_response()` and its
  subscription's `unregister()` method. Requests retain the reference's
  timestamp filter and single-send behavior while waiting for a response.
- Homing move events reject motion before motor readiness. On upstream
  Klipper without managed homing, a motor fault during homing uses shutdown
  rather than waiting for a cleanup that cannot abort the active move.
  Coordinated homing modes and abort are a separate integration layer.
- Klipper disconnect/shutdown stops motor timers and clears readiness.
- `serial_485:disconnect` conveys transport loss to dependent hardware drivers.

`MOTOR_STATUS`, `MOTOR_QUERY_FAULTS` and `MOTOR_READ_PARAM` provide diagnostics.
`MOTOR_FLASH_PARAM` without `COMMIT=1` changes RAM; `COMMIT=1` explicitly saves
nonvolatile settings. Motor calibration commands may also change saved
controller calibration. These are service operations, not startup or update
hooks, and need a separate supervised hardware procedure. Cutter calibration
additionally requires the CFS and service-motion integration.

## XY homing preflight

Before each X or Y homing contact, the host queries both CoreXY motor
controllers and logs one `xy homing preflight` line with the requested axis,
contact pass, host enable state, controller and driver enable states, and
protection status. If Klipper disabled either motor, it enables both and waits
250 ms before querying. An offline driver, active protection fault, or stale
stall aborts homing before the next step is sent. The second contact permits
stall flags from the first contact; the first X contact permits the Y stall
from the preceding Y home.

This is a motion guard and diagnostic, not a proven root-cause fix for the
intermittent wrong-direction movement. Review `klippy.log` preflight lines
alongside the existing step-direction and motor-protection logs after a
failure. A conservative stale-stall rejection can block an otherwise valid
home and needs printer qualification.

See the [XY homing direction investigation](xy-homing-direction-investigation.md)
for the intermittent wrong-motion history and unproven trials.

## Validation and remaining qualification

Run `python3 -m unittest discover -s test/k2 -v` in the Klipper environment.
The motor tests exercise the actual registry, startup sequence, configuration
parser, packet client and transparent adapter with simulated controllers.
They cover missing devices, malformed replies, mode acknowledgment, RAM-only
overrides, calibration rejection, transport loss and runtime fault policy.

No motor movement, calibration, heating or controller flashing was performed
for this port. Qualify the exact Plus model/board, MCU command dictionaries,
motor firmware, address straps, pin polarity and fault latency on hardware.
Do not treat `motor_ready` as proof of model-wide hardware compatibility.

Shared STEP and DIR outputs start at physical zero. Address discovery reads
the MCU's physical pin levels before strapping, then restores those measured
levels after motor wake. It also logs the step compressor's tracked DIR levels
for comparison. Discovery requires completed motion before reading the pins.
The address straps remain held for 0.7 seconds before the wake broadcast;
each wake broadcast settles for 2.2 seconds before controller queries.

The first Y and first X homing contacts each log one MCU pin and host DIR
snapshot before motion. Every homing contact still logs its step counts and
driver state; sent direction commands are reduced to the last eight compact
`(oid, level)` pairs. The snapshots do not measure motor rotation.

# Managed K2 homing

The session and abort logic in `k2_homing.py` was ported from
[Jacob10383/kalico at ae3c05e](https://github.com/Jacob10383/kalico/blob/ae3c05e7449bfa6343ae26e9a7fe59dafed14350/klippy/extras/homing.py).
The GPLv3 attribution is retained. Upstream `homing.py` keeps its current
probe-session and kinematics interfaces; a mixin supplies the K2 session
state, motor mode transitions and coordinated cleanup.

## Sessions and motor protection

When `motor_control` is configured, `G28` checks readiness and verifies motor
protection before moving. It enters X/Y stall-homing mode, runs upstream
kinematic homing, checks protection again and restores normal protection.
A failed mode transition or a failed home cannot be reported as success.
Failure to restore normal protection requests printer shutdown.

Without `motor_control`, normal upstream `G28` does not require K2 hardware.
Probe choice, cleaning, mesh setup and printer-specific travel sequences
remain outside this layer. The existing mixed Cartographer/PRTouch workflow
is not replaced.

`begin_homing_session()` returns whether the caller owns a new session.
Nested operations can join a session without ending the outer operation's
ownership. The state API includes `has_active_homing_session()`,
`is_homing_session_aborted()` and `is_homing_abort_in_progress()`.
The `homing` status object exposes axes, abort reason and pending cleanup.

## K2 Plus and K2 Pro sequence

`[k2_homing_sequence]` homes Y before X, including an explicit `G28 X`.
XY-only homing does not clean the nozzle. A Z home runs the wastebin scraper
and pad without heating the nozzle or extruding filament. On the K2 Plus,
unknown Z first runs monitored Z-alignment preparation to establish a
temporary position for service travel. On single-Z models without alignment,
unknown Z first requires a contact home to establish safe travel clearance,
then wipes and repeats the contact home. When Z is already known, the wipe
precedes the only contact home. A failed alignment or wipe stops before the
final contact home. The Config print workflow calls `Z_TILT_ADJUST` on K2 Plus
so each print performs one nozzle clean before side sampling and final precise
Z homing.

On profiles with Z alignment, the head stays at the rear during bed
inspection. Klipper closes inspection at `[k2_homing_sequence] rise_center_z`
(30 mm on K2 Plus and Pro) before moving the head. A larger configured
`clearance` takes precedence. A debris report accepted before closure still
blocks travel.

A bottom-referenced rise resumes at the slower speed after centering.
Leave `[z_align] rise_slow_start_z` unset to follow the centering height.
An explicit value still overrides it. Remove an older 25 mm override to
avoid a separate stop. Update Klipper before installing profiles that omit
this setting. Older Klipper versions default to 25 mm.

Print start homes missing axes. If Z is already homed, it preserves the
reference and skips bottom alignment; normal precise Z preparation follows.
An explicit repeat Z home requests inspection only when the bed starts below
the centering height (machine Z greater than that height). It keeps the Z
reference for the approach and retains physical endstop monitoring. With
blow-off enabled, repeat Z requests enough clearance
to cross `blow_bed_start_z` (Z60) on the way back up. The fan starts
when the monitored rise reaches that height without stopping. On both stock profiles, full and repeat homes keep blow-off
running through the Z30 head move and the slower rise to Z10. Klipper
restores the previous fan speed before contact probing or on abort.

## Bed motion by profile

Speeds are in mm/s. Ordinary travel follows the motion planner limits.
The MCU runs bottom switch alignment separately.

| Stage | Setting | Plus | Pro |
| --- | --- | ---: | ---: |
| Known-Z drops and chamber parking | `printer.max_z_velocity` | 30 | 10 |
| MCU bottom switch search | `z_align.quick_speed` | 30 | 15 |
| Bottom switch second approach | `z_align.slow_speed` | 10 | 6.2 |
| Monitored rise to center height | `z_align.rise_speed` | 20 | 10 |
| Slower rise and staged approach before probing | `z_align.rise_slow_speed` | 10 | 5 |
| Short homing clearance | `stepper_z.homing_speed` | 5 | 5 |

Before Z is trusted, XY homing and precise Z preparation request `rise_center_z` (Z30),
subject to the configured minimum `clearance`. A larger gap is preserved
until the head is in position. Chamber heating can park at half travel.
After automatic pad cleaning the bed clears the pad at probe lift speed,
then travels to center at Z30 before trust or Z5 after trust. The default probe hop does not
add to that height. An explicit `Z_HOP` overrides this behavior.

Set `rise_end_z` to the desired endpoint (Z10 on both models). Klipper
calculates the rise distance from the calibrated `zmax`. Older profiles
may specify `rise_distance` instead. Use only one of these settings.
An explicit `z_service_speed` overrides the short clearance speed.

## XY switch sequence

Each axis approaches at 120 mm/s, retracts 10 mm at 100 mm/s and approaches
again at 50 mm/s. After the second touch, `xy_backoff_speed` controls the
10 mm move away from the switch (60 mm/s). Set `xy_backoff` once for
both retreats on both axes. A per-axis `homing_retract_dist` still
overrides the first retreat. Z has its own independent retract distance.

Centering and precise XY travel inherit the lower X/Y `homing_speed`
(120 mm/s). Optional `xy_service_speed` overrides this travel speed.
Legacy `prtouch.home_travel_speed` overrides precise XY travel only.
Update Klipper before using profiles with `rise_end_z` and shared backoff.

## Retrying after debris

Remove the obstruction before choosing **Retry**. Klipper lowers the bed
to the bottom switches and repeats the full camera check. If the camera
alone stopped the rise, the XY motors can hold the head at the rear.
Retry reuses that position while XY remains referenced and energized.
It can also reuse the wipe if the extruder position has not changed and
the nozzle is cool with heating off. A lost reference, changed XY position
or a conflicting fault requires a full home. Cancel discards the parked
position. Retry during print setup replays the interrupted startup command.

## Standby travel

For idle XY-only homing with unknown Z, Klipper reads the current
bottom pin levels twice, 10 ms apart. It does not wait for a change.
The stock profiles use active-low inputs (`zes_untrig: 1`). Verify each
optical switch with its beam clear and blocked before commissioning.

| Stable switch state | Action before XY |
| --- | --- |
| Both Plus switches or the single Pro switch active | Leave the bed stationary. |
| One Plus switch active | Complete independent bottom alignment. |
| All clear | Lower by `rise_center_z` (30 mm), respecting the minimum `clearance` and normal Z speed limit. |

During this short move either input stops all Z motors through a shared
MCU trigger. Klipper reads the switches again at rest. A split result
requires alignment. A transient hit, inconsistent samples, incomplete
step counts or a protection error prevents XY travel. Step counts cannot
detect physical slip or a stuck sensor. The short move leaves Z unhomed.
Full Z homing from an unknown reference still requires bottom preparation.

When XY is already homed, filament service, cutter calibration and wastebin
travel check clearance even if the homing macro skips both axes. With known
Z but no verified correction they use the service minimum (normally Z10).

With homed Z, dual-Z printers require applied Z tilt correction. Single-Z
printers without tilt require a completed contact home since motor release.
Routine XY homing, probe positioning and idle service then use the configured
`clearance` (normally Z5) as an absolute machine minimum. Existing larger
gaps are preserved for travel. This supersedes `service_clearance` after
verification. Set `clearance` higher for machines needing a larger minimum.
After contact, `HOME_Z_PRECISE` retracts directly to the same configured
clearance as `G28` (default Z5). A trusted service move can then cross
the bed without another Z move.
Bottom alignment alone does not establish nozzle zero. Full print inspection,
blow-off, staged rises and standalone wipes retain their own protections.

With unknown Z, service and standby XY homing use the guarded drop.
Both check the switch samples again before reusing clearance. Reuse requires the same requested
gap and unchanged step counts on every Z motor. Motor release, failed
clearance checks and Z reference invalidation discard the saved gap.
Print and pause routines keep their own clearance rules. Nested cleaning
during homing uses the outer sequence.

## Returning from chamber warm-up

Automatic rear-pad cleaning first routes XY to the pad with the bed down.
If the bed is below the centering height, a monitored rise at
`z_align.rise_speed` ends at `rise_center_z` without starting blow-off.
The rest of the approach uses the probe lift speed. Verify the pad position,
contact interlock and abort behavior separately on each printer before use.

## Abort and failure cleanup

`request_homing_abort()` and `request_motor_fault_abort()` stop an active
drip move through its completion signal. The move releases its endstop
resources before deferred cleanup invalidates position and disables motors.
Partially armed endstop groups release the endstops already started.
Cleanup also attempts to stop active Z alignment and recheck motor faults.
Repeated abort requests report the same result instead of starting a second
cleanup operation.

The optional `[force_stop_homing]` extension exposes a `force_stop_homing`
Klipper webhook for shared API clients. An accepted request with
`cleanup_pending: true` is not a completed stop; clients can inspect homing
state until cleanup finishes. This endpoint is a coordinated software abort,
not a replacement for emergency stop.

## Validation

Run `python3 -m unittest discover -s test/k2 -v` in the Klipper environment.
The simulated homing tests cover readiness and persistent-fault rejection,
mode restoration, nested ownership, endstop arming failure, abort during drip
motion, postflight faults, webhook state and the ordinary non-K2 G28 path.

Hardware qualification must check the exact endstop polarity, motor firmware,
stall-mode acknowledgment, movement termination and subsequent rehoming.
No live homing or printer deployment was performed for this port.

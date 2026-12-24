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

On profiles with Z alignment, `G28` and `HOME_FOR_PRINT` share the same
plate crossing. The bed stops at `[z_align] blow_bed_start_z` (60 mm on
K2 Plus and K2 Pro). The auxiliary fan starts if enabled. After checking
for a debris block, the head moves from the rear service area to the probe
point. The monitored rise resumes only after XY travel finishes. The head
can obscure part of the camera view during the remaining rise.

With known Z, homing and precise nozzle preparation use the same minimum
travel height. A larger existing gap is preserved. The separate
`[k2_homing_sequence] clearance` still sets the pad approach and final
G28 lift, and takes precedence if configured higher than the blow-off height.

## Standby travel

On models with bottom alignment, standby XY homing waits for successful
alignment when Z is unknown. The controller reports the final switch result
without intermediate distance feedback. A failed alignment stops XY travel.
The bed stays down and Z stays unhomed. A subsequent Z home can use that
same alignment for its monitored rise. Disabling either Z motor, aborting
homing or restarting discards the reference.

When XY is already homed, filament service, cutter calibration and wastebin
travel check clearance even if the homing macro skips both axes. With known
Z they keep at least 10 mm of machine Z or the configured clearance if larger.
This is a minimum position, not a relative hop on every call. XY homing
retains its existing travel height. Print and pause routines keep their own
clearance rules. Nested cleaning during homing uses the outer sequence.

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

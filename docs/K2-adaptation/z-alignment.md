# K2 Plus Z alignment

`z_align.py` was ported from
[Jacob10383/kalico at ae3c05e](https://github.com/Jacob10383/kalico/blob/ae3c05e7449bfa6343ae26e9a7fe59dafed14350/klippy/extras/z_align.py).
Its GPLv3 attribution is retained. Grant's
[K2-OpenKlipper implementation](https://github.com/grant0013/K2-OpenKlipper/blob/main/klippy/extras/k2_z_align.py)
provided an additional reference for the upstream MCU command interface and
success/error flags.

## Ownership and sequence

The optional `[z_align]` module requires CoreXY kinematics, two Z motors with
matching step distance and pulse mode, and `motor_control` managing Z and Z1.
Both optical switches and both motors must be on the main MCU. STEP pins must
be non-inverted. The default switch pins are PA15 and PA8; the companion
printer profile must establish their physical polarity and direction.
`zd_up` describes the physical away-from-switch DIR level for `stepper_z`.
The secondary motor's level is adjusted for its relative `dir_pin` inversion,
so opposite DIR polarities do not make the two sides travel against each other.

When G28 requests an unknown Z position, a managed homing session starts the
MCU bottom-switch routine. Requested X/Y homing can run while it settles.
The host then waits for a verified alignment result, restores Z STEP/DIR pin
levels expected by Klipper, rises under the configured Z endstop's supervision,
and runs the upstream Z home. An already known Z position uses upstream
rehoming directly. XY travel, probe selection and nozzle cleaning remain with
the existing printer workflows; this module does not replace mixed
Cartographer/PRTouch behavior.

For an upstream virtual probe, the rise uses `start_endstop_monitoring()` to
activate and stow the physical probe around bounded travel. A third-party
probe can implement that interface. Alternatively, `safety_endstop_pin` selects
an independent physical monitor, such as `prtouch:z_virtual_endstop` when
PRTouch is configured separately from the primary probe. Unsupported virtual
probe combinations are rejected at startup before bottom alignment.

The MCU owns Z pulses during bottom alignment. Ordinary Z movement must not
run concurrently. `start_prepare()` requires an active managed session,
verified motor readiness and completed prior motion. It invalidates logical Z
before enabling the direct MCU routine. Successful preparation establishes a
bottom reference; it does not by itself establish the nozzle homing frame.
The monitored rise and final Z home must complete before relying on that frame.

## Protocol and failure handling

The main MCU firmware must implement `config_z_align`, `config_z_align_add`,
`query_z_align`, `z_align_status` and `z_align_force_stop`. These commands are
Creality extensions; unmodified upstream MCU firmware does not provide them.
The host uses upstream response subscriptions, without replacing the serial
reader's default handler.

Flag 1 with a complete delta is success; flag 2 is a switch error. Unexpected
flags and incomplete success data fail verification. Switch errors and
out-of-tolerance deltas have bounded retries. Timeout, cancellation or timer
failure sends force-stop and requests homing cleanup. Failure to send the stop
requests printer shutdown. A safety-endstop trigger during the rise fails the
operation and invalidates Z; temporary Z speed and acceleration limits are
restored on exit.

The firmware protocol has no host transaction identifier. Software simulation
cannot prove the absence of late status replies from an earlier attempt;
verify retry ordering and controller status timing on the qualified firmware.

## Learned tilt and reference frames

The upstream Z-tilt callback interface is used to learn a bounded two-motor
bias after successful tilt adjustment. A changed bias is saved as
`[z_align] tilt_bias` in Klipper's generated `SAVE_CONFIG` section using
`SAVE_CONFIG RESTART=0`, so calibration persists without a restart.
Invalid or excessive learned values are ignored.

The restored bias is a rough prealignment after bottom-switch homing. Every
print on a multi-Z model with Z tilt configured measures and corrects the
actual bed tilt after nozzle preparation, then establishes the precise Z
reference. A single-Z model skips the tilt measurement.

Reference-frame helpers validate motor count, finite positions, travel range
and the allowed differential before restoring a prior bottom reference.
Measured bottom anchors can adjust the Z limit within the bounded allowance.
They are invalidated when motors are disabled or alignment fails.

## Validation and hardware qualification

Run `python3 -m unittest discover -s test/k2` in the Klipper host environment.
Simulations cover MCU success, switch-error retries, invalid replies, timeout,
step-toggle units, subscriptions and reconnection, pin restoration, matching
motor geometry, G28 ordering, safety triggers and restoration of motion limits.

Before deployment, qualify switch polarity, Z direction, actual travel,
two-motor settling, single/both-edge pulse scaling, motor enable timing,
force-stop latency, direction restoration, probe-triggered rise termination,
repeated G28 and fault recovery on the exact controller firmware. Also verify
learned tilt and saved reference frames against independent measurements.
No live alignment, deployment or flashing was performed for this port.

# Integration verification

The K2 stack is opt-in through printer configuration. Python drivers belong in
this fork; profiles and required macros belong in `k2-unlocked-config`. The
existing Cartographer scan macros remain in `k2-unlocked-cartographer`.

## Software coverage

| Boundary | Regression evidence |
| --- | --- |
| UART to motors/CFS | Fragmented/noisy frames, CRC/address matching, timeouts, disconnect cancellation and caller sessions in `test_serial_485.py` |
| Motors to homing | Readiness gates, protection modes, coordinated cancellation and restoration failures in `test_motor_control.py` and `test_managed_homing.py` |
| Bed inspection to homing | Optional Moonraker start/end notifications, readiness, debris abort and retry in `test_bed_inspection.py` and `test_k2_homing_sequence.py` |
| Motor direction to MCU motion | Native step-compression direction tracking and reset harness in `test_stepper_direction.py` |
| Z alignment to probe | MCU reply validation, independent Z direction and monitored rise/probe deployment in `test_z_align.py` |
| PRTouch to upstream probing | Verified arming, native probe results, cancellation before frame rewrite and current-XY contact zero in `test_prtouch.py` |
| Service motion to temporary limits | Corridor checks, upstream coordinate helpers and restoration failure shutdown in `test_extended_zone.py` and `test_cfs_motion.py` |
| Thermal control to fan policies | RPM loss, stall timing, shutdown/pause, native fan controller and invalid power handling in `test_thermal_supervision.py` |
| CFS to print lifecycle | Native switch events, PrintStats and virtual-SD file lifecycle, reconnect generations and deferred runout in `test_cfs_lifecycle.py` |
| CFS to filament operations | Protocol/address validation and synthetic load/unload/cut, tracking, clog, retry checkpoints and retained offline ownership in `test_cfs_*.py` |
| Accelerometers to upstream helpers | Modern/legacy ADXL345, legacy K2 LIS2DW, queue registration, samples, timing and FIFO validation in accelerometer tests |

Run from the fork root in its Python environment:

```sh
python -m unittest discover -s test/k2
python klippy/klippy.py --import-test
./scripts/check_whitespace.sh
git diff --check
```

For automated verification and release preparation, follow the [shared K2 Unlocked release pipeline](https://github.com/carmanspb/k2-unlocked/blob/develop/docs/development/package-releases.md).

## Host CPU scheduling

The OpenRC service leaves Klipper unrestricted by default. Its Python reactor,
native step-generation workers, and communication threads can use the CPUs
available to the service. The existing nice level remains `-5`; this is a
scheduler preference, not a real-time guarantee or a reserved CPU.

An optional override in `/etc/conf.d/k2-klipper` retains explicit affinity:

```sh
klipper_cpu="1"
```

Set `klipper_cpu=""` or remove the override to restore unrestricted scheduling.
Explicit affinity requires `taskset` from `util-linux-misc`. A pre-existing
CPU override continues to take effect after an update. Apply service changes
only while the printer is idle; restarting Klipper interrupts its connection.

Compare scheduling policies with the same print workload, camera viewers,
and network traffic. Check Klipper buffer time, scheduling delays, MCU errors,
retransmissions, and per-thread CPU use. Lower average CPU use alone does not
prove better timing. Process affinity does not set USB or Wi-Fi IRQ affinity.

## Companion contracts

### Bed inspection agent

Both K2 profiles load `[bed_inspection]` with `enabled: False`. Enable it with
`SET_BED_INSPECTION ENABLE=1` for the current Klipper session. During an
unknown-Z `G28`, bottom-switch preparation runs while Y and X home. The nozzle
then wipes with the bed down and stays in the rear service area. Klipper calls
the Moonraker agent method `print_watch.bed_rise_start`, waits for the agent to
report ready, performs the monitored bottom-to-near-bed rise, and calls
`print_watch.bed_rise_end` when the rise ends or fails. When inspection is
disabled, the same moves run without the agent calls.

The agent registers both methods with Moonraker's remote-method API. After
receiving `bed_rise_start`, it sends `POST /printer/print_watch/ready` before
the configured `ready_timeout` (15 seconds by default). If it detects debris,
it sends `POST /printer/print_watch/debris` with `confidence` between 0 and 1.
The agent owns its detection threshold and must stop sending results when it
receives `bed_rise_end`. Klipper accepts debris only during the active window;
it acknowledges the report with `accepted` and `stop_requested`. There is one
active homing rise, so the contract has no scan identifier. Moonraker already
forwards agent methods and custom Klipper webhook endpoints; it needs no code
change for this contract.

Debris during the rise requests an immediate homing move stop, leaves Z motors
enabled, and blocks further homing. The operator clears the bed and runs
`RETRY_BED_INSPECTION`; that command starts a new `G28` and re-establishes the
bottom-switch reference. The result and block state are available in
`printer.objects.bed_inspection` and `/printer/print_watch/status`. This is a
homing stop, not a print pause. The ordinary idle timeout may eventually
release the motors, so the operator should not rely on the bed staying at its
stopped height indefinitely. A print start with Z already homed has no
bottom-referenced rise and does not open an inspection window.

[Companion configuration PR #3](https://github.com/carmanspb/k2-unlocked-config/pull/3)
provides the reference profile and required helper macros.

The companion profile must load the selected motor axes, correct bottom switches,
PRTouch, native sensor names, service-zone limits, fan policies and CFS UART.
CFS requires `HOME_IF_NEEDED` and `_RETRACT_WIPE`; their implementations belong in
the configuration project. Keep printhead runout under CFS ownership rather than
adding a second independent automatic pause handler. Set the actual CFS count and
qualify service geometry and cutter calibration locally.

Stock LIS2DW firmware uses `[lis2dw_k2]` and `accel_chip: lis2dw_k2`.
Modern firmware can use the upstream `[lis2dw]` driver.

For the existing Cartographer workflow, retain PRTouch as the registered probe and
load the existing scan macros with local scanner hardware/geometry. Use the
companion scan overlay instead of importing Grant's `[prtouch_mainline]` section
from the old common include. `HOME_Z_PRECISE CURRENT_XY=1` establishes contact zero at the
current reference point; it does not replace the scan workflow.

## Limits of the evidence

No printer deployment, flash, heater operation, motor actuation or live CFS test
was performed. Physical pins, firmware dictionaries, detector timing, cutter
geometry, electrical power, long-transaction fault latency and resonance signals
need the [hardware qualification procedure](hardware-qualification.md).

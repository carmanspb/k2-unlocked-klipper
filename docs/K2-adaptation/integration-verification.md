# Integration verification

The K2 stack is opt-in through printer configuration. Python drivers belong in
this fork; profiles and required macros belong in `k2-unlocked-config`. The
existing Cartographer scan macros remain in `k2-unlocked-cartographer`.

## Software coverage

| Boundary | Regression evidence |
| --- | --- |
| UART to motors/CFS | Fragmented/noisy frames, CRC/address matching, timeouts, disconnect cancellation, caller sessions and direct restart handoff in `test_serial_485.py` |
| Motors to homing | Readiness gates, protection modes, coordinated cancellation and restoration failures in `test_motor_control.py` and `test_managed_homing.py` |
| Print watch and homing | Moonraker bed-rise and print notifications, debris abort, failed-print pause, and retry in `test_print_watch.py` and `test_k2_homing_sequence.py` |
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
# Compile the native test peer in an adjacent Hardware Bus checkout.
make -C ../k2-unlocked-hardware-bus all build/recovery-v1.conf
export K2_BUS_BIN="$(realpath ../k2-unlocked-hardware-bus/build/k2-hardware-bus)"
export K2_BUS_POLICY="$(realpath ../k2-unlocked-hardware-bus/build/recovery-v1.conf)"
export K2_KLIPPY_SOURCE="$PWD/klippy"
python -m unittest discover -s test/k2
python test/hardware_bus/test_cfs_lifecycle_client.py
python test/hardware_bus/test_motor_client.py
python test/hardware_bus/test_motor_native_client.py
python klippy/klippy.py --import-test
./scripts/check_whitespace.sh
git diff --check
```

A direct idle `FIRMWARE_RESTART` or `RESTART` uses the existing Hardware Bus
IPC release acknowledgement before replacing Klipper's runtime. If the daemon
cannot verify the release, the command reports that failure instead of dropping
the connected owner. On success, the next Klipper runtime establishes a fresh
owner generation without restarting the daemon. Active or unproven owner loss
still follows the existing protective fault behavior.

For automated verification and release preparation, follow the [shared K2 Unlocked release pipeline](https://github.com/carmanspb/k2-unlocked/blob/develop/docs/development/package-releases.md).

## Printer status messages

Klipper owns printer-operation wording in `display_status.message`, shared by
the touchscreen, Fluidd, and Mainsail. Report detailed activities where the work
or blocking wait happens. Do not wrap a preparation sequence in another generic
activity: that parent would reappear after each nested operation. Bed and chamber
warmup run alongside nozzle preparation, but announce a wait only if preparation
actually has to wait for them. A partially completed bed soak reports only its
remaining duration; its temperature checks and cancellation behavior are unchanged.

PrintStats reports file start, pause, resume, completion, cancellation, and failure
with the filename. The start notice is replaced by the first preparation activity.
The shared `START_PRINT` macro calls `REPORT_PRINTING` after final nozzle heating
and `PRINT_WATCH_START`, so model printing is announced after preparation, even
though the compatible `print_stats.state` is already `printing` while reading
the file. The Config macro guards the command for older Klipper installations;
install both changes to receive the new preparation-complete message.

`test_print_status.py` and `test_print_warmup.py` cover these display transitions
without hardware. The touchscreen should record shared message changes without
inventing additional printer-operation success or print-state messages.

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

### Print-watch agent

Both K2 profiles load `[print_watch]`. During an unknown-Z `G28`, bottom-switch
preparation runs while Y and X home. The nozzle wipes with the bed down and
stays in the rear service area. Klipper calls the Moonraker agent method
`print_watch.bed_rise_start` immediately before the monitored rise, then
`print_watch.bed_rise_end` at the centering cutoff or on failure. The service may ignore
these events when bed inspection is disabled. There is no readiness handshake
or confidence value in Klipper's contract.

If the service detects debris, it sends `{}` to
`POST /printer/print_watch/debris`. Klipper accepts a report only while the
bed-rise window is active. It acknowledges with `accepted` and
`stop_requested`, aborts the active homing move, leaves Z enabled, and shows a
retry prompt. For a camera-only interruption with healthy motors, verify
that XY stays energized. `RETRY_BED_INSPECTION` repeats the bottom reference
and full inspection. Test both manual retry and replay of `START_PRINT`.
Confirm that releasing an XY motor, changing the parked XY position or
detecting a simultaneous switch or motor fault prevents the fast retry.
A hot nozzle or changed extrusion position must repeat the wipe.

Verify that a repeat `G28 Z` from Z5 or a larger gap emits no camera
events and retains physical endstop protection. Start a print with XYZ
already homed and again with Z unknown. In both cases verify one bottom
preparation and one inspection window ending before XY travel at Z30.
Check that debris blocks centering, late reports are ignored and no
additional window opens during warmup, pad cleaning or pause/resume.

For manual homing, the shared prompt also offers **Cancel homing** through
`CANCEL_BED_INSPECTION`. Once bed-rise cleanup finishes, it clears the warning
without moving or marking any axis homed. The next home starts normally.
During interrupted print setup, the prompt keeps **Cancel print** instead;
the homing cancel command refuses to release a suspended print startup.
Disabling debris detection controls future monitoring and does not retry a
blocked home or resume a print.

`START_PRINT` uses `HOME_FOR_PRINT` when available. It turns off nozzle heat
and refreshes Z on K2 profiles, allowing bottom-switch preparation and XY
homing to run during cooldown. Temperature waits gate every nozzle contact and
also run when all axes are already homed, before final Z preparation. Older
Klipper versions retain the macro's wait before Z homing. Regression coverage
is in `test_k2_homing_sequence.py` and Config's `test_macro_rendering.py`.

After `START_PRINT` finishes first-layer preparation, the shared macro calls
`PRINT_WATCH_START`, which sends `print_watch.print_start` if a print is active.
`END_PRINT` sends `print_watch.print_end` after `M400` and before parking.
Klipper also ends the window on print completion, cancellation, error, or
print-stat reset, so interrupted jobs cannot leave monitoring active. The
service may ignore print events when failed-print detection is disabled.

For a failed print, the service sends `{}` to
`POST /printer/print_watch/failed`. Klipper accepts one report only while the
print window is active and the print is running. A reactor callback rechecks
the print state under the G-code mutex, then runs the existing `PAUSE` command.
That command gates virtual SD motion. An operator can
resume or cancel normally. After the pause, Klipper sends a standard Moonraker
action prompt: "Something appears to have gone wrong with the print. Check it
before continuing." The buttons run `RESUME` or `CANCEL_PRINT`; Klipper closes
the prompt on resume, cancel, or print end. A later report can pause again
after a resume.
Removing or reinserting filament while inspecting a paused toolhead still
updates the physical sensor state and emits filament events. It does not start
another automatic runout action. Resume checks the filament path before
returning to the print. Filament changes after cancellation likewise cannot
pause an idle printer, even while service motion keeps `idle_timeout` in its
`Printing` state.
The bed and print states are available in `printer.objects.print_watch` and
`/printer/print_watch/status`. Moonraker forwards the agent methods and custom
Klipper webhooks without a Moonraker code change.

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

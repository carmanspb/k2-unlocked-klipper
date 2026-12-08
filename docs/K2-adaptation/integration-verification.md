# Integration verification

The K2 stack is opt-in through printer configuration. Python drivers belong in
this fork; profiles and required macros belong in `k2-unlocked-config`. The
existing Cartographer scan macros remain in `k2-unlocked-cartographer`.

## Software coverage

| Boundary | Regression evidence |
| --- | --- |
| UART to motors/CFS | Fragmented/noisy frames, CRC/address matching, timeouts, disconnect cancellation and caller sessions in `test_serial_485.py` |
| Motors to homing | Readiness gates, protection modes, coordinated cancellation and restoration failures in `test_motor_control.py` and `test_managed_homing.py` |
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

## GitHub Actions and required checks

The [Build test workflow](../../.github/workflows/build-test.yaml) runs for
all pull requests and pushes to `develop`, `main`, and `Upstream_Klipper`.
It also supports manual runs from Actions. Superseded runs for the same PR are cancelled. The job uses a
GitHub-hosted Ubuntu 22.04 runner; no printer or self-hosted runner is needed.

`build` runs whitespace checks, compiles every MCU test configuration,
checks all Klipper module imports, runs `test/k2`, and runs all upstream
host test cases. It creates the MCU dictionaries from the tested source
and uploads them as the `data-dict` artifact after a successful run.

CI uses Python 3.10, supplied by Ubuntu 22.04. The K2 extensions require
Python 3.10 or newer, so the former Python 2 environment and import/host
runs are not part of this fork's CI. Python 3 host coverage and the full MCU
configuration set remain enabled.

The repository's PR rules require `build` from the GitHub Actions app and
an up-to-date target branch. The configuration is recorded in
[pr-and-ci-protection.json](../../.github/rulesets/pr-and-ci-protection.json).
This rule supplements the separate owner-only merge rule. Passing tests do
not grant permission to merge or establish hardware qualification.

Forks must activate Actions before events can produce runs. If a workflow
is listed as active but no run appears, explicitly enable repository Actions
and the build workflow, then generate a fresh PR event. Verify a real run;
the enabled setting alone does not establish that CI executed. New forks
must also apply their own required-check rules.

For a full local reproduction, use a disposable Ubuntu 22.04 environment:

```sh
./scripts/ci-install.sh
./scripts/ci-build.sh
```

The install script uses `sudo apt-get` and downloads compiler toolchains.
The build script replaces local MCU build output. Run it in a dedicated
checkout, not a deployed printer installation. Inspect the Actions logs
for the exact test counts and tested commit. Automated tests use simulated
hardware and do not establish full printer startup or vendor firmware
compatibility.

## Companion contracts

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
from the old common include. `PRTOUCH_HOME_Z` establishes contact zero at the
current reference point; it does not replace the scan workflow.

## Limits of the evidence

No printer deployment, flash, heater operation, motor actuation or live CFS test
was performed. Physical pins, firmware dictionaries, detector timing, cutter
geometry, electrical power, long-transaction fault latency and resonance signals
need the [hardware qualification procedure](hardware-qualification.md).

# K2 Plus hardware qualification

These steps describe future operator-supervised qualification. They have not
been performed by this integration. Software regressions use synthetic devices;
passing them does not establish pin mappings, mechanical clearance, electrical
power limits or compatibility with installed controller firmware.

Record the Klipper commit, companion configuration commit, controller firmware
versions and dictionaries, printer hardware revision, calibration files and test
logs. Keep machine addresses, calibration and user state out of shipped profiles.
Stop on an unexpected direction, contact, temperature rise or stale status.

## Before motion

1. Verify each MCU connection and dictionary against the selected driver protocol.
   Check nozzle transport, controller identity, CFS identity and reconnect state.
2. Check physical endstops, printhead filament sensor and fan tachometers by hand.
   Confirm reported transitions and polarity with actuators idle.
3. Verify emergency stop and independent hardware heater protection. Host polling
   cannot guarantee immediate interruption of a long controller transaction.
4. Confirm axis directions, step distances, independent Z outputs, travel limits,
   service-zone clearances, probe offsets and cutter geometry against the machine.

## Motor control and homing

Use short, supervised moves before full travel. Verify controller initialization,
normal/protection mode changes and physical DIR restoration. Exercise cancellation
and transport loss without a running print; readiness must be invalidated and
motion must stop. Restore communication and verify explicit recovery before reuse.

Qualify X/Y separately, then bottom alignment with both Z switches. Confirm both
Z directions, measured delta and position reconciliation. Test timeout, one absent
switch and aborted alignment under controlled conditions. Verify the monitored
rise stops at nozzle contact, including the independent PRTouch safety endstop
when Cartographer is the primary probe.

## Nozzle contact and Cartographer

With a clean nozzle and safe temperatures, verify PRTouch arming and repeated
contact spread. An unarmed detector, malformed acknowledgment or aborted sample
must prevent a Z frame update. Test `HOME_Z_PRECISE` at configured home coordinates
and `HOME_Z_PRECISE CURRENT_XY=1` at the existing mesh reference point. Confirm the existing
Cartographer macro establishes the scan reference without an unexpected X/Y move.
Do not accept meshes until the independently measured reference is repeatable.

## Thermal supervision

Test tachometer loss and fan stall separately. Verify configured pause versus
shutdown policy, including paused prints and idle heaters. Confirm chamber heater
power actually drops on an interlock. Measure combined bed/chamber electrical load;
the software's normalized PWM budget is not an instantaneous electrical guarantee.
Check circulation preheat/printing transitions and automatic cooling priority over
manual fan requests. Log temperatures, power, RPM and response latency.

## CFS

Qualify each slot and each attached box. Record discovery identity, RFID, slot
presence, printhead sensor, downstream mask, encoder and tracking transitions.
Test load, unload, cut, steady feed and tool changes with and without flushing.
Confirm physical extruder release precedes path pull and cutter return is verified.

Exercise missing replies after an acknowledged unload, lost loaded-controller
status, sensor failure, runout, clog, a snapped tail and power-cycle reconnect.
Verify pause, retained ownership, recovery instructions and successful resume.
Retry failures before and after extruder release to confirm completed phases are
not confused with pre-cut preparation. Check that stale replies cannot prove an
empty path or restore readiness. Measure fault-detection latency during long UART
sessions; independent controller stall protection remains a qualification gap.

## Accelerometer and acceptance

Verify sensor identity, negotiated protocol, axis map and stationary noise. Check
sample timing, effective rate and overflow/error counters before a supervised
resonance sweep. Repeat start/stop and connection recovery before accepting data.

Only after individual systems pass, run supervised single-material and CFS prints
covering pause/resume, cancellation, completion and repeated tool changes. Attach
observed results, failures and repeatability measurements to the qualification
record. Unperformed checks remain explicitly unverified.

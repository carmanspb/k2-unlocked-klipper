# Printer status messages

Klipper publishes the live text in `display_status.message`. Moonraker
delivers that field to Fluidd, Mainsail, and the touchscreen. The touchscreen
also records changes to the text in its Status log. An activity takes
precedence while it is running. When it ends, Klipper restores any saved
`M117` or `SET_DISPLAY_TEXT` message. G-code can still set or clear its
own display text.

## Built-in messages

The table lists the built-in text and the section below gives the variants
with values. A status is shown only when its operation is running, so a print
may skip steps. The CFS statuses apply during print preparation, standalone
filament service, and active-print tool changes.

| Operation | Status messages |
| --- | --- |
| Print and movement | Preparing to print<br>Homing<br>Checking bed<br>Preparing Z<br>Probing Z<br>Parking toolhead<br>Moving to purge chute<br>Pausing print<br>Resuming print<br>Returning to the print<br>Moving away from the print<br>Finishing print<br>Canceling print<br>Cancelling, finishing this step<br>Cancelling. The bed is still moving, up to about 20 seconds |
| Temperature | Heating bed<br>Cooling bed<br>Stabilizing bed temperature<br>Heat soaking the bed<br>Heating chamber<br>Heating chamber with the bed<br>Heating nozzle<br>Cooling nozzle<br>Cooling nozzle before probing<br>Reheating nozzle to resume<br>Stabilizing nozzle temperature<br>Waiting for temperature<br>Nozzle heater off |
| Filament | Changing filament<br>Unloading filament<br>Cutting filament<br>Remove filament<br>Insert filament<br>Loading filament<br>Feeding filament into nozzle<br>Purging filament<br>Flushing leftover filament<br>Priming nozzle |
| Calibration and cleaning | Cleaning nozzle<br>Leveling the bed<br>Measuring bed mesh<br>Measuring bed screw positions<br>Calibrating Cartographer<br>Calibrating filament cutter<br>Calibrating heater<br>Calibrating bed heater<br>Calibrating nozzle heater<br>Measuring printer vibrations<br>Adjusting belt tension |
| Idle | Idle timeout<br>Idle timeout. Nozzle heater off.<br>Idle timeout. Motors and heaters off. |

### Messages with values

- **Heating nozzle to 240 °C** and **Cooling nozzle to 215 °C** use the
  requested target. They apply to blocking waits and nonblocking nozzle
  setpoint changes, including those sent by a running print.
- **Cooling nozzle to 150 °C or below** and **Heating nozzle to 200 °C or
  above** use the configured G-code wait limit. Probe cooling uses the
  profile's probe limit.
- **Heating bed to 80 °C** and **Cooling bed to 60 °C** use the target of a
  blocking bed heater command.
- **Heat soaking the bed for 90 seconds** or **Heat soaking the bed for
  5 minutes** uses the configured soak duration. Exact multiples of one
  minute are shown in minutes. If nozzle preparation takes the first
  12 seconds of a 90-second soak, the next status reads **Heat soaking
  the bed — 78 seconds remaining**. This value reflects the time left
  when the bed status appears.
- **Flushing 42.5 mm of filament** uses the planned extrusion length at
  the chute. The length reflects the slicer request or flush matrix, the
  fallback policy, and the configured multiplier. Feed and prime are
  separate stages. Leftover filament with an unknown length has its own
  message, **Flushing leftover filament**.

## Cancelling during print preparation

`CANCEL_PRINT` cannot run until the current command from the file ends, and
`START_PRINT` is one command. When the cancel endpoint (`printer.print.cancel`
in Moonraker) is called, Klipper shows **Cancelling, finishing this step** at
once and stops `START_PRINT` at its next safe point:

- before and between homing, nozzle cleaning, Z tilt, final Z and bed mesh;
- between bed mesh or Z tilt points and between final Z touches, with the
  nozzle lifted;
- within about a second of a heater, temperature, chamber or soak wait.

During the long bed rise after homing X and Y, the message is **Cancelling. The
bed is still moving, up to about 20 seconds** instead. The time is for the whole
rise at the configured speeds, rounded up. On a K2 Pro it is up to about 35
seconds.

A contact probe, an axis being homed, the bed drop and rise without a Z
reference and a nozzle wipe always finish first. `CANCEL_PRINT` then runs as
usual and turns the heaters off. A cancel during homing releases the motors,
so the next print homes again.

A cancelled bed mesh is discarded. No mesh is active afterwards, and saved
profiles keep their values. Typing `CANCEL_PRINT` in a console does not send
this signal: it still waits for the whole command. A CFS tool change shows the
message but always finishes.

## Profile and macro coverage

- Start, pause, resume, cancel, finish, and parking macros get their activity
  from the Klipper command dispatcher. Their heating, cooling, bed mesh,
  homing, and probing subcommands publish their own activity while running.
  The enclosing activity returns when the subcommand finishes.
- K2 Pro and K2 Plus homing, monitored bed rise, precise Z, Z tilt,
  Cartographer mesh and calibration, input shaping, cutter calibration,
  belt tension,
  bed screw measurement, and PID calibration use their operation status.
- CFS and external-spool load, unload, runout, tool changes, and manual
  purge use their filament stages and measured request values.
- `M104`, `M109`, `M190`, `TEMPERATURE_WAIT`, and the K2 bed and chamber
  warmup helpers publish temperature activity. Heater-off notices and the
  idle timeout use their own short text.

### G-code activity entry points

| G-code | Status |
| --- | --- |
| `START_PRINT`, `PREPARE_Z`, `PREPARE_PRINT_Z` | Preparing to print, Preparing Z |
| `G28`, `HOME_IF_NEEDED`, `HOME_Z_PRECISE` | Homing, Checking bed during monitored rise, Probing Z |
| `PAUSE`, `RESUME`, `FILAMENT_RETURN_FROM_PAUSE` | Pausing print, Resuming print, Returning to the print |
| `END_PRINT`, `CANCEL_PRINT`, `PARK`, `BOX_GO_TO_WASTEBIN` | Finishing print, Canceling print, Parking toolhead, Moving to purge chute |
| `_SEPARATE_FINISHED_PRINT`, `_PARK_FINISHED_PRINT` | Moving away from the print, Parking toolhead |
| `NOZZLE_CLEAN`, `PRTOUCH_SCRUB`, `BOX_CUT`, `CALIBRATE_CUT_POS` | Cleaning nozzle, Cutting filament, Calibrating filament cutter |
| `Z_TILT_ADJUST`, `Z_TILT_ADJUST_BASE`, `BED_MESH_CALIBRATE`, `SCREWS_TILT_CALCULATE` | Leveling the bed, Measuring bed mesh, Measuring bed screw positions |
| `CARTOGRAPHER_NOZZLE_CALIBRATE`, `SHAPER_CALIBRATE`, `INPUT_SHAPING`, `BELT_TENSION` | Calibrating Cartographer, Measuring printer vibrations, Adjusting belt tension |
| `PID_CALIBRATE`, `BEDPID`, `NOZZLE_PID` | Calibrating heater, Calibrating bed heater, Calibrating nozzle heater |
| `LOAD_FILAMENT`, `UNLOAD_FILAMENT`, `PURGE_FILAMENT`, `CFS_PURGE_AT_CHUTE`, `_RUNOUT_REFILL`, slicer tool selection | The filament stages listed above |
| `M104`, `M109`, `M140`, `M190`, `TEMPERATURE_WAIT`, `PRINT_WARMUP`, `M141`, `M191`, `WAIT_FOR_CHAMBER`, `TURN_OFF_HEATERS` | The applicable temperature stages above. `M140` and `M141` set targets used by subsequent bed and chamber waits. |
| Idle timeout and model-specific cleanup macros | Idle timeout notices, or the temperature or movement stage performed by the command |

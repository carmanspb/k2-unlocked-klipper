# K2 CFS integration

The CFS stack was ported from
[Jacob10383/kalico at ae3c05e](https://github.com/Jacob10383/kalico/tree/ae3c05e7449bfa6343ae26e9a7fe59dafed14350/klippy/extras),
retaining GPLv3 attribution. `box_protocol` handles wire formats, `box_addr`
handles stable identity/address assignment, `box` owns live state and physical
operations, and `box_change` coordinates tool changes and recovery.
`box_gcode` parses slicer metadata.

Klipper ships the filament catalog in
[`klippy/extras/filament_catalog.json`](../../klippy/extras/filament_catalog.json).
Klipper loads it when `[box]` starts. Clients read presets through Moonraker's
`printer.objects.query` or `printer.objects.subscribe` using the
`filament_catalog` object. The same file maps RFID codes to presets.
Restart Klipper to apply catalog changes.

The [shared CFS API](cfs-api.md) exposes versioned requests and bounded
results for Moonraker clients without duplicating native execution.

## External spool without a CFS

The printhead switch reports filament at the sensor before the gears feed
it. Use `box.filament_detected` for presence and `box.external_primed` for
confirmed nozzle preparation. The latter is null when a CFS is fitted or
status is unavailable. Removal clears confirmation.

Load uses the usual external feed and purge steps even when the switch
is already active. A completed load does not feed again on another tap.
After a restart, filament still at the switch is unconfirmed. Print start
keeps the existing purge policy for that case. A new insertion after an
empty sensor also receives the external feed step.

With no CFS fitted, manual Load and Unload start heating, establish
clearance and home XY if needed, then park at the purge chute while the
nozzle heats. Load finishes at the rear. On Unload, after retraction,
the head clears the scraper and moves to the configured center
(`prtouch.home_xy`) before asking you to pull out the filament.
Print changes, pauses and recovery keep their own positioning.

## Side-panel RFID reader

The K2 Plus and K2 Pro profiles enable the side-panel reader. Both use the
main MCU's active-low PA5 notification and the existing RS-485 transport.
A CFS unit is optional. To disable the reader, set `enabled: False` in an
`[external_rfid_reader]` section in `printer-overrides.cfg`.

Hold a tagged spool against the marked area on the side panel to scan it.
The reader fetches on the notification and briefly retries a delayed cache
record. A new scan can update the external profile while idle, during an
ordinary settled pause, or when the external spool is unrelated to known CFS
loading, unloading or printing. It does not remap print tools, change the
recorded filament in the hotend, or interrupt a CFS bus transaction. The
reader waits for the bus to be free within its bounded scan window.

The reader returns cached records without a freshness identifier. An identical
cached record is not applied again automatically unless the cache reports empty
and then returns a record within the scan window. `RFID_READER_READ` can fetch
and intentionally reapply a cached record for diagnostics when eligible.
An external spool involved in active printing or filament movement cannot
be changed by a scan, except in the existing settled service pause. If a notification during startup, ineligible activity
or a busy bus remains asserted, a bounded cache drain can rearm the reader
when eligible. The side reader waits for CFS discovery and initial RFID setup
and for the motor startup sequence to settle, without waiting for the CFS
print-admission stability interval. A transport reconnect or motor retry
invalidates the previous scan context. Bus contention before a drain request
is admitted leaves the stale notification pending for the next eligibility
event; an admitted reader failure still has a bounded retry window. This
never applies the stale record. Present the tag again if a scan could not
complete.
If no notification has been observed, use the diagnostic command while idle.
A successful scan uses the CFS material mapping, even when filament is unloaded.
The base K2 has no side-panel reader.

A fresh physical scan emits an internal `external_rfid_reader:applied`
event only after its profile is successfully applied, including asynchronous
Spoolman resolution. Cached diagnostic reads, deferred drains, duplicate
records and unresolved or failed scans do not emit this event.

The optional `[beeper]` module uses the native Linux input beeper for a short
confirmation cue on this event. It is independent of the touchscreen and
remains silent on kernels without the supported beeper. Set `enabled: False`
in a `[beeper]` section in `printer-overrides.cfg` to mute the cue.

## Controller and profile contract

`[box]` requires the shared `serial_485 serial485` transport and compatible
Creality CFS firmware. Up to four boxes supply four slots each. Persisted box
identities reserve preferred addresses but do not define the online topology.
Discovery verifies identity after assignment and refuses to reassign an
already online identity returned again by discovery. A wedged controller that
reports ID 0 requires supervised physical recovery; the host does not flash it.

The printhead sensor is `filament_switch_sensor filament_sensor`. Cutter
feedback defaults to the source's nozzle-MCU PB9 input. Cutting requires the
printer's qualified `cut_pos_x`; no machine-specific cutter calibration is
supplied. The extended-zone service helper is loaded during configuration so
cutter, wastebin and cleaning travel share its bounded corridor.

Printer profiles must provide the corresponding fan, heater, sensor and MCU
configuration. Macros such as HOME_IF_NEEDED and _RETRACT_WIPE remain in
k2-unlocked-config. The driver supplies NOZZLE_CLEAN and the BOX commands;
profiles that wrap an existing command must use deliberate command renaming.
The existing mixed Cartographer/PRTouch workflow remains the profile's
responsibility.

`NOZZLE_CLEAN` requires known XYZ and lowers the bed by `service_park_lift`
before crossing the plate. It rejects insufficient remaining Z travel. A head
already at the chute needs no extra lift. `RETURN=1` returns in XY at clearance
height before restoring the original Z. During managed homing, cleaning with
unknown Z is allowed only after bottom preparation has confirmed the switches;
that operation must use `RETURN=0`.

`clean_shake: True` in `[box]` adds an optional side-to-side shake over the
chute after the final purge chunk only. It is off by default. After the
first scraper pass the nozzle swings five times between
the purge position and a point 7 mm to its right to drop a loose strand
into the chute before the remaining wipes. The stroke is shortened when
needed to stay within the existing scraper geometry. It uses the printer's
configured `max_accel` and a velocity capped at the lower of 400 mm/s and
the configured `max_velocity`. Normal cleaning motion limits return
immediately after the shake. Intermediate purge chunks, homing, probing,
standalone cleaning, and end-of-print cleaning are unchanged. With XYZ
homed, `NOZZLE_CLEAN SHAKE=1` enables the extra shake for that one clean
for comparison; `SHAKE=0` or omitting the argument leaves a regular
standalone clean. The existing scraper passes and final purge chute exit
remain unchanged.

## Persistence and readiness

`state_path` defaults to `filament_box.json` beside the active printer
configuration. An explicit path can retain an existing store during migration;
do not replace it with another printer's runtime file. Profiles follow box
identity rather than transient address. The external spool has a stable stored
identity even when its displayed slot changes with online topology.

Clients can display verified CFS addresses during discovery and fill in
slots as inlet readings arrive. `driver_ready` means enumeration and RFID
initialization finished. `topology_ready` means the native service
completed verified inventory and initial device facts without topology
errors. Its `topology_phase` distinguishes `discovering`, `ready`,
`expired` and `error`. Expiration is a bounded native service failure,
not completion; no new driver mapping is published from it.
`data_ready` describes the current sensor snapshot. Topology readiness
does not establish safe shared filament path or completion of stock
automatic preload. Use `box.cfs_ready` to decide when to offer printing
and filament operations.
The `startup_phase` field reports `discovering`, `initializing`, `ready` or
`error`. Show `startup_error` when present.

A planned external-spool change between print tools uses the native
filament dialog and waiting operation, not a duplicate CFS error alert.
When the current status is ready, `box.recovery` is neutral for this
attendance. The internal resume guard still requires completion of the
filament change. Actual failures, incomplete retries and unavailable
status retain the blocking recovery report.

A successful discovery with no controllers permits external spool use
immediately. A connected controller can report idle before automatic
preloading begins. Klipper checks for consistent, verified paths and spool
presence across two idle polling intervals. A conflict, missing response
or change in the readings restarts this check. A persistent conflict
reports an error and can recover when the path stabilizes. Print admission
and manual filament operations share this check. Homing, heating and
cancellation remain independent.

The sole exception is an idle, recoverable CFS overtravel fault with one
verified partial loaded lane and no filament detected by the printhead.
`box.partial_unload_available` lets clients offer the ordinary Unload for
that loaded slot while `cfs_ready` is false. It does not admit load,
printing, or RFID operations. Unload clears the controller fault and retracts
using only the CFS transport, rechecking the inlet and printhead sensor before
retraction. The normal startup check still confirms readiness afterwards.

During a settled pause, the `paused_profile_editable_slots` status lists present
untagged CFS slots whose assigned metadata can be edited. It also lists the
current or replacement External slot when the settled service capability
permits motion. The ordinary `print_locked_slots` assignment list is unchanged,
and clearing an assigned slot remains blocked. A stale or unavailable snapshot
returns an empty editable list. This is not permission to remap tools or move filament.

During a print with a verified CFS runout, the particular source inlet may be
refilled before the old filament has left the nozzle. The
`runout_profile_editable_slots` status identifies that reinserted slot when a
manual metadata save is available. A queued insertion RFID read can be
superseded by that explicit save; an active or forced RFID read remains
locked. The current target, tool assignments and all other filament
operations remain guarded. The consumed source keeps its original profile
for runout matching.

Disconnect invalidates operations, stops polling and cancels deferred runout. A new
connection refreshes identity reservations from the persisted store. Results
from an earlier connection cannot restore readiness after disconnect.

Between five-second idle snapshots, Klipper checks online CFS inlet masks
once per second. A change triggers a full snapshot immediately. Tracking
retains its own polling schedule. Exclusive operations such as a forced RFID
read suspend polling until the shared transport is available again.

RFID startup and insertion reads are optional persisted settings. Forced reads
can move filament and occupy the shared transport for a long time; qualify
these operations and controller response times before enabling automatic reads.
Each physical slot reports `rfid_reading` while a forced read selects it or
the controller reports a busy tag. Unit-wide preload counts only when
exactly one insertion is pending on that unit. Several
slots can read at once. During startup, `boxes` can appear before `data_ready`
so clients can display those slots. The readiness checks still apply.

Optional Spoolman integration uses Moonraker; it is not required for motion.

## Loading, feeding and unloading

Loading performs the firmware stage sequence with no automatic write retry.
Printhead arrival and buffer completion are verified before the final nudge and
steady-feed tracking. A missing sensor, timeout, buffer failure or transport
loss prevents successful completion. The firmware owns steady feeding once
tracking is enabled; the host monitors its state, encoder and printhead sensor.

Unloading disables tracking, retracts the buffer/path and verifies that both
CFS ownership and the printhead sensor are clear. A returned command response
alone does not establish an empty path. Operations require fresh, usable
state from every known online controller; absent or wire-error state is
published as unverified and cannot confirm unload. Extruder retraction, cutting, hotend
feed, purge and final-temperature handling are coordinated by the change
executor, with checkpoints retained for retry and paused-print recovery.
For a print change without a transition purge, the 15 mm prime runs after the
nozzle reaches the target filament temperature. A hotter transition purge is
followed by a prime at print temperature after cooling. The final snap retract
is restored when motion returns to the print; a paused print restores it after
`RESUME_BASE`.

The `[box]` purge lengths are millimetres of filament sent into the chute,
separate from `hotend_feed_length`. A continuously loaded CFS slot gets
`purge_loaded` at the next print start, including after a restart. A newly fed
path uses `purge_same`, `purge_color`, or `purge_unknown` according to the
persisted `hotend_filament` identity and the target slot profile. A valid
slicer flush matrix or explicit `CFS_SELECT_TOOL FLUSH_VOLUME` takes precedence
for a print transition; both specify volume in mm³. `flush_multiplier` scales
the selected chute purge. G-code metadata normalizes Creality Print's raw
matrix with the file's slicer multiplier. OrcaSlicer exports the matrix with its
multiplier already applied. If a file names both slicers, the first recognized
`generated by` header determines the matrix and tower rules. This keeps a
second Creality Print header in an OrcaSlicer file from scaling the matrix
again. `LOAD_FILAMENT SLOT=... PURGE=<mm>` overrides the chute length for a
manual load.

Matrix, multiplier, and tower fields present in a complete slicer
configuration block following the executable section take precedence over
conflicting comments outside it. If those settings are still ambiguous, or an explicit
Creality Print multiplier is invalid or overflows, the existing fallback
purge applies. Conflicting tower settings only disable tower eligibility when
the actual configuration cannot be determined. Valid explicit settings,
including zero volumes, retain their existing semantics. The parser does not
rewrite executable G-code or impose a slicer profile.

When an OrcaSlicer or Creality Print file enables tower purging, the change
engine checks the generated purge moves around each mapped tool change.
A transition with its own tower purge skips the additional chute flush.
The chute policy still applies at print start and when the file has no tower
purge for the transition. Hotend feeding and priming follow the usual CFS
routine.

An external spool can be changed by hand while Klipper is stopped. After a
restart its identity is unconfirmed, so its first print uses `purge_unknown`.
If the same spool stayed loaded and still matches its configured profile,
`BOX_CONFIRM_EXTERNAL` marks it confirmed for this Klipper session. A completed
external load and purge also confirms it. Unloading clears that confirmation.

A likely clog during printing pauses the print and blocks ordinary resume
until recovery is addressed. Ambiguous simultaneous hub paths publish a
conflict and reject operations. Successful final state is required before
committing the active slot or clearing a recovery checkpoint. A cutter that
fails to return to standby after its bounded retries fails the operation; a
failed Z return is also propagated.

## Slicer compatibility

The CFS uses standard `T0`, `T1` and subsequent tool commands. The print's
tool-to-slot map determines which spool each command selects. OrcaSlicer's
generic Moonraker agent reads the K2-compatible `T1`–`T4` tray fields in
`/printer/objects/query?box` for inventory. Pick the physical slots in the
printer's print dialog when starting an uploaded file through Moonraker.

K2 Unlocked handles the unload, load and chute purge when the file
selects a tool. Set the slicer to use numbered `T` commands. The default
purge routine uses the file's flush matrix where available.

Creality Print's stock custom multicolor path interleaves `M8200` with
motion, cutting, retraction and extrusion. Use a profile with standard
`T` commands for K2 Unlocked. When `M8200` appears in the metadata samples
or executes without a locally configured handler, Klipper reports that
the file must be resliced.

## Upstream lifecycle adaptations

The upstream filament sensor emits insert/runout events after its existing
startup, debounce and enable guards. Print completion, error, cancellation and
reset emit lifecycle events that clear stale CFS recovery state. Virtual-SD
file loading emits its event after file and print-stat initialization, allowing
a validated tool map to be installed before print execution.

Temperature waits use the upstream reactor and reject unverified temperature
or cancelled heating. Part-fan overrides use the upstream speed status and
restore the prior command. Failed service-motion state restoration requests
shutdown rather than reporting a successful operation with temporary limits.

`runout_defer_distance` defaults to zero, dispatching CFS recovery immediately
without the stock sensor's preemptive pause. A positive qualified distance lets
the next infill marker trigger recovery first, with executed net extrusion
bounding the delay. Retraction does not consume that distance budget. The
sensor callback, infill marker and distance fallback share one recovery claim.
A failed recovery still pauses the print; external spool runout retains the
stock pause behavior. Deferral is cancelled on print reset or disconnect;
missing extrusion-position data falls back to immediate recovery.

An empty CFS inlet does not stop the active print while the remaining tail
can still be used. If a tool change needs to eject it, the original lane
temporarily cooperates with the extruder after a fresh read verifies that
its inlet is empty. The incoming lane is not selected until the printhead
sensor has cleared and the old controller has acknowledged idle. An already
refilled inlet is not reselected for tail ejection.

During tail ejection for a CFS change, the printhead sensor controls when
extrusion ends; each ejection has a 3 m limit, independent of the measured
load path and the net extrusion since runout. After the sensor clears,
another 80 mm passes the remaining filament through the hotend.
If the sensor remains asserted at the limit, the change stops and the
remaining filament is handled as external for manual removal. Another
filament cannot feed until the path is verified clear.

## Validation and hardware qualification

Run `python3 -m unittest discover -s test/k2` in the Klipper environment.
Synthetic controllers and upstream helper classes exercise protocol envelopes,
address verification, reconnects, stale enumeration, load stages, buffer and
sensor failures, unload verification, coherent live state, hub conflicts,
steady-feed clog response, retry checkpoints, hotend preparation, lifecycle
events and bounded runout deferral.

Before deployment, qualify each controller revision, addressing and hot-plug
recovery, filament-path lengths, sensor polarity, cutter position/return,
extended-zone geometry, hotend feed and purge, buffer behavior, runout distance,
clog thresholds, broken filament, external-spool attendance and resume position.
Verify fan/heater/G-code state after every failure and retry.

Some firmware commands are long transactions. An active transaction or CFS
session delays other requests on the shared UART, including motor diagnostics.
Measure that latency and verify independent stall/stop behavior during loading,
unloading and RFID reads. Loss of UART communication alone cannot prove an
already running CFS motor stopped; qualify the firmware watchdog and recovery.
No CFS hardware, cutter, heater or printer was operated for this port.

Service feed, purge and external-spool extrusion are divided at the active
extruder's `max_extrude_only_distance`; the upstream 50 mm default is supported.
Saved service states normalize `M221` to 100 percent so physical filament lengths
and purge volumes do not inherit a print's flow override. The original multiplier
is restored with the saved state. Tests use upstream G-code coordinate handling
and the native extruder move validator for this boundary.

A transport-only disconnect invalidates live state and operations, pauses an
active print and retains its logical tool map, path ownership and recovery
context. It preserves Klipper's ready state so a later transport-ready event can
restart enumeration and polling. A full Klipper shutdown/disconnect clears the
terminal session instead. The shared motor-bus driver may also request shutdown
on reader/writer errors; a CFS pause does not override that shutdown policy.

Reconnect enumeration retains a job's controller identities and slot topology,
including missing controllers, so a physical target cannot become External.
Missing controllers remain eligible for reclaim; unverified state blocks resume.
New controllers are deferred while a job or loaded path owns the topology.
Reconnect after that session ends to adopt them. A different UID at a retained
address requests shutdown rather than silently rebinding the job.

Exceptional exits after load feed starts attempt a stage-6 stop inside the
reserved transport session, including sensor failure and host cancellation.
Stop delivery is best effort: an unreachable controller is reported, the original
failure is retained and the hotend-feed checkpoint remains pending. This does
not replace independent controller protection when communication is lost.

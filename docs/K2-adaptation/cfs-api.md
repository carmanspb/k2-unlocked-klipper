# Shared CFS API, version 1

Loading `[box]` registers five native Klipper webhooks and the `box_api`
status object. `box_api.py` supplies the client contract; Jacob-derived
`box` and `box_change` code owns device communication, heating, motion,
cutting, purge, recovery and persistence. No bridge or Creality Cloud
protocol is implemented here. Existing G-code and `printer.box` status
remain available. The shared interface version is independent of the
existing `box` status schema version and revision.

Touchscreen, Mainsail and Fluidd filament controls use this same interface and
the same change executor. Manual G-code controls (`BOX_SELECT_SLOT`, `BOX_LOAD`
and `BOX_UNLOAD`, including their load/unload macros) share its readiness
checks: pause a running print before using them, and wait for homing or another
filament operation to finish. Slicer tool changes and deferred completion unload
use the print-aware executor directly. `BOX_LOAD` remains a feed-only command;
use full slot selection for heating, hotend feed and purge.

## Discovery and Moonraker

| Klipper webhook | Moonraker HTTP path | Moonraker JSON-RPC method |
| --- | --- | --- |
| `box/api/info` | `/printer/box/api/info` | `printer.box.api.info` |
| `box/api/profile` | `/printer/box/api/profile` | `printer.box.api.profile` |
| `box/api/submit` | `/printer/box/api/submit` | `printer.box.api.submit` |
| `box/api/result` | `/printer/box/api/result` | `printer.box.api.result` |
| `box/api/cancel` | `/printer/box/api/cancel` | `printer.box.api.cancel` |

Moonraker discovers these through Klipper's `list_endpoints`. Its remote
endpoint registration maps slashes to dots for JSON-RPC and prepends
`/printer/` for HTTP. Normal Moonraker authentication applies. Reconnect
Moonraker to Klipper after installing the new backend so discovery runs.
The endpoints exist only when `[box]` loads successfully. The Moonraker
[source discovery](https://github.com/carmanspb/k2-unlocked-moonraker/blob/master/moonraker/components/klippy_connection.py)
and [remote API mapping](https://github.com/carmanspb/k2-unlocked-moonraker/blob/master/moonraker/common.py)
already implement this forwarding; no CFS-specific Moonraker route is needed.

Use JSON-RPC or HTTP POST with a JSON body for structured requests.
All arguments go inside `request`, with `api_version: 1`. An info request
may omit `request` to discover the supported version:

```json
{"jsonrpc":"2.0","id":1,"method":"printer.box.api.info","params":{}}
```

The native response is `{ "ok": true, "api_version": 1, ... }`.
API validation failures return `{ "ok": false, "api_version": 1,
"error": { "code": "...", "message": "..." } }` inside the normal
transport result. Clients must inspect `ok`; HTTP success alone is not
operation success. Malformed outer webhook parameters use Klipper's usual
transport error response.

Info also exposes API revision, session ID, next request ID, topology,
backend readiness, supported operations, profile field policies, active
request ID and bounded results. Capability support is separate from
availability: an operation can be supported while offline, printing,
homing or another backend operation prevents execution. Rejections include
`not_ready`, `printing`, `busy`, `unknown_slot` and `stale_topology`.

Subscribe through Moonraker's standard object subscription:

```json
{"jsonrpc":"2.0","id":2,"method":"printer.objects.subscribe","params":{"objects":{"box_api":null}}}
```

`printer.objects.query` accepts the same `objects` selection. The API adds
no polling timer. Native CFS polling and Moonraker's existing subscription
machinery continue to own status delivery; clients should not busy-poll
`result`. Use the existing `box` object for general device/slot status.
This interface does not add frontend controls to Fluidd, Mainsail or a
bridge; those consumers must explicitly use the contract.

## Request lifecycle and retry rules

1. Read info or subscribed status. Copy `next_request_id` and `topology`.
2. Submit one operation using that ID. `accepted` means queued, not started
   or completed. A busy rejection does not consume the ID.
3. Track the operation in `box_api.results` or request it through `result`.
   States are `accepted`, `running`, `resolving_metadata`, and terminal
   `succeeded`, `failed`, `cancelled` or `waiting_for_user`.
4. After a lost response, query the original ID or resubmit the identical
   payload with that same ID. An existing ID returns its recorded state;
   a different payload returns `id_conflict`. Never assign a fresh ID just
   to retry an operation whose physical result is unknown.

IDs are session-scoped sequence numbers issued by the backend. Competing
clients may receive the same next ID; only one payload can claim it.
Arbitrary future IDs are rejected. History retains at most 32 accepted
requests, including the active request. An evicted ID returns
`result_expired` and cannot execute again. After a Klipper restart, an old
ID returns `unknown_session`. History is deliberately not persisted:
neither error establishes whether the earlier physical action completed.
Inspect native state and recovery before requesting another action.

Each operation includes `terminal`, `started`, `cancel_requested`,
`uncertain`, `progress`, `result` and `error`. Native operation progress is
correlated for load/unload while that operation is active. RFID progress
remains null, including while metadata resolves and unrelated native
G-code operations can run. Terminal records retain the
last available progress; a successful native operation can already have
cleared its progress object. `waiting_for_user` ends this API request but
may leave native recovery pending. Resume/recovery remains a native user
workflow, rather than a replay of the API request.

A transport loss fails the active request. If execution started,
`uncertain` is true: neither a failure nor a cancellation proves that
already-issued firmware commands stopped or that their effects were
undone. A cancelled queued request is retained until its callback drains,
so repeated cancellation cannot create an unbounded callback queue.
A cancelled or disconnected metadata request likewise retains ownership
until its native worker callback drains, bounding concurrent workers.

## Print assignments and slot edits

`box.print_locked_slots` lists the slots the current print has mapped,
loaded, or reserved for filament recovery, including while paused. It is
`null` when assignment status is unavailable or when the active job uses
implicit slot selection. Clients can make assigned slots read-only and include
`GUARD_PRINT=1` on `_BOX_SLOT_SET` and `_BOX_SLOT_CLEAR`. The commands
recheck the assignment and reject a conflicting filament operation when
they execute. Clients can detect support by checking for the list in fresh
`box` status.

The external slot reports `rfid_identified` when its saved profile came from
the side-panel reader. Show that profile even while filament is unloaded.
Use the print assignments for editability. The CFS profile endpoint enforces
the external slot lock again when saving. Changing a scanned profile's
filament details manually clears its RFID indicator.

## Load and unload

Example submission, with values copied from current info:

```json
{"request":{"api_version":1,"request_id":"<session>:1","topology":"<topology>","operation":"load","slot":0,"temperature":220}}
```

Operations are `load`, `unload` and `rfid_refresh`. Physical slot indices
are zero-based, 0–15, and require an identified online controller. Use
`"external"` for the external spool; never cache its numeric index, which
can change with controller topology. For unload only, `"loaded"` resolves
the current loaded source at execution. An explicitly selected unload
source must still match the fresh native loaded-slot read before motion.

All mutations require the current topology token. It covers controller
UID/address assignments and connection generation, and is revalidated
before execution. A topology change invalidates queued work rather than
reinterpreting a physical index as an external spool.

Optional `temperature` is a **minimum service temperature**, not an exact
heater setpoint or a stored profile edit. It must be finite, at least the
extruder's `min_extrude_temp`, and round up within its `max_temp`. Native
source/target and purge policy may choose a higher temperature. The floor
applies only during this native service request and is restored on every
exit. Omitting it preserves native temperature policy.

Load calls the native slot-selection workflow with flushing enabled;
unload calls native unload. Active printing is rejected; paused and idle
operations still pass native interlocks and recovery checks. External
filament handling may require a manual user step.

`result` and `cancel` take only version and the issued ID:

```json
{"request":{"api_version":1,"request_id":"<session>:1"}}
```

Cancellation is cooperative. Native abort checkpoints perform their usual
cleanup. It does not send a new firmware emergency-stop command or
interrupt an in-flight UART request. In particular, the existing native
forced-RFID timeout can be 190 seconds per slot. A late cancel may arrive
after a physical effect; clients must inspect native state before another
action. Cancelling asynchronous metadata invalidates its native slot token
so a late Spoolman response cannot overwrite the slot.

## Explicit RFID refresh

Submit `rfid_refresh` for a physical slot without `temperature`. It reads
fresh controller state, requires the selected CFS to be idle, performs the
native forced read, queries the record and runs native metadata handling.
This explicit action is independent of automatic startup/insertion policy;
it neither enables nor changes those policies.

The result contains `outcome` and authoritative profile readback:

| Outcome | Terminal state | Meaning |
| --- | --- | --- |
| `applied` | `succeeded` | Native RFID or Spoolman profile applied |
| `no_tag` | `succeeded` | Controller explicitly returned `none` |
| `unmapped` | `waiting_for_user` | Native material mapping is needed |
| `invalid`, `stale`, `failed` | `failed` | No reliable usable update |

Empty or malformed data is not evidence of an absent tag. No-tag reads
retain the stored profile. A completed forced read is not sufficient to
claim that asynchronous Spoolman metadata finished: the request remains
`resolving_metadata` until the native callback resolves. Native fallback to
usable RFID data can still produce `applied` when Spoolman is unavailable.

## Profile read and atomic update

Read `profile` with `{ "api_version": 1, "slot": 0 }`. It returns slot,
controller-based profile identity, topology, revision, source (`stored`)
and the authoritative stored profile. This does not force an RFID read.

Write using the returned revision and topology:

```json
{"request":{"api_version":1,"slot":0,"topology":"<topology>","if_revision":"<revision>","changes":{"material":"PETG","color":"#12ABEF","brand":"Example","name":"Spool"}}}
```

Supported fields are material (64 characters), color (6 hex digits, with
optional `#`), brand and name (128 characters each). Empty strings clear a
field. Values are stripped; material and color are normalized uppercase.
Control characters and unknown fields are rejected. Updates merge only
these fields and preserve native spool linkage/RFID provenance. A stale
revision returns `profile_conflict`; backend ownership returns `busy`.

During a print, only the verified reinserted inlet listed in
`box.runout_profile_editable_slots` may use a refill-scoped profile update.
Use `refill: true` and the slot's `runout_profile_revision` and
`runout_profile_topology` as `if_revision` and `topology`. The same
revision and topology are available from a refill-scoped profile read.
Reinsertion invalidates the revision even if the previous profile was empty.
The save runs without entering the G-code motion queue. It rechecks eligibility,
preserves the consumed filament identity and does not change the active tool map
or permit any other filament operation. A queued RFID insertion read may
be superseded by an explicit manual save; a busy or forced read remains
locked. The save retires the insertion's reader watch and ignores its late
results until the inlet is removed and reinserted. A closed refill window returns
`print_slot_locked`; reload the slot details before retrying.

The native store stages the entire slot map, including any linkage
changes, then atomically replaces the JSON file. Persistence failure rolls
back memory and returns `persistence_failed`. Successful writes invalidate
pending metadata for that slot and return saved readback and revision.

| Metadata | Version 1 policy |
| --- | --- |
| `spoolman_id`, `rfid_reserve` | Read-only; native RFID/Spoolman owns them |
| `target_temperature` | Read-only effective service temperature, possibly null |
| `changes.target_temp` | Optional whole-degree service temperature for this slot. Send null to use the material family default. |
| `temperature_min`, `temperature_max` | Unsupported, returned as null |
| `pressure_advance` | Unsupported, returned as null |

The backend does not infer temperature ranges from a single material
target or invent pressure-advance metadata. Write attempts for unsupported
fields return `unsupported_field`; other nonwritable fields return
`read_only_field`.

## Portability and validation

For adoption by [Jacob10383/kalico](https://github.com/Jacob10383/kalico),
keep `box_api.py` as a separate generic layer. Backend adaptation points are
constructor registration, native abort checkpoints, atomic profile save,
forced-RFID outcome callbacks (including asynchronous Spoolman), an
optional unload source precondition, and a scoped service-temperature
floor. They add no Creality protocol dependency to the API layer. Verify
the receiving backend's equivalent hooks before cherry-picking.

PC tests cover real Klipper webhook registration/discovery, mocked native
execution, ID replay/expiry, topology/fault changes, cooperative feed
cleanup, RFID outcomes, metadata callbacks and atomic persistence failure.
They do not qualify printer firmware, thermal behavior, real RFID timing,
Moonraker network forwarding or third-party consumers on hardware.

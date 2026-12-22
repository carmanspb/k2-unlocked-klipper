# K2 host extensions

K2 Unlocked keeps Klipper hardware protocols and operation state in this
repository. Printer profiles, calibration defaults and reusable G-code macros
belong in [k2-unlocked-config](https://github.com/carmanspb/k2-unlocked-config).
The K2 extensions require Python 3.10 or newer. OS services, UART
permissions and runtime dependencies belong in the platform package. Interfaces consume Klipper status through Moonraker.

## SAVE_CONFIG backup retention

Use a separate section to set the number of timestamped
`printer-YYYYMMDD_HHMMSS.cfg` backups to retain:

```ini
[save_config]
backup_count: 2
```

The default is `2` and the minimum is `1`. On images that provide a writable
`config/backups/` directory, Klipper writes new copies there. After each
successful `SAVE_CONFIG`, including `SAVE_CONFIG RESTART=0`, it counts
timestamped printer backups in both the new location and the legacy config
directory. It prunes only regular files with the generated backup names.

## Components

- [Motor control](motor-control.md): startup, parameters, faults and upstream
  controller compatibility.
- [XY homing direction investigation](xy-homing-direction-investigation.md):
  intermittent wrong motion, trials, and evidence to capture.
- [Managed homing](homing.md): motor protection modes, coordinated abort and
  endstop cleanup.
- [Z alignment](z-alignment.md): bottom alignment and monitored rise.
- [Print watch](integration-verification.md#print-watch-agent): bed-rise and
  print monitoring through Moonraker, with homing abort or print pause.
- [PRTouch](prtouch.md): upstream probe API and existing macro compatibility.
- [Thermal supervision](thermal-supervision.md): fan and chamber interlocks.
- [CFS](cfs.md): filament operations, runout and recovery.
- [Accelerometer](accelerometer.md): modern and legacy sampling protocols.
- [Cartographer V3](cartographer.md): optional native-USB scanning with a PRTouch Z reference.
- [Hardware qualification](hardware-qualification.md): operator checks and
  acceptance evidence required before hardware claims.

## Source references

The primary reference is
[Jacob10383/kalico](https://github.com/Jacob10383/kalico/tree/ae3c05e7449bfa6343ae26e9a7fe59dafed14350)
at commit `ae3c05e7449bfa6343ae26e9a7fe59dafed14350`.
`klippy/extras/serial_485.py` was ported from that commit under GPLv3, with its
copyright notice retained. Local changes cover parser recovery, request
validation, worker lifecycle, caller sessions and status exposure.

[K2-OpenKlipper](https://github.com/grant0013/K2-OpenKlipper/tree/312bfb9c77aaaba9506e52efb537242a7a254158)
at commit `312bfb9c77aaaba9506e52efb537242a7a254158` is a secondary reference
for upstream Klipper adaptation. No code from that snapshot is included in
the transport port.

## Shared RS-485 transport

The Python 3 host module loads from a named `[serial_485 <name>]` section.
It opens the configured UART at `klippy:connect`. Loading it does not perform
device discovery, wake motors, arm feed or send an initialization frame.
Configuration installation and hardware enablement are separate operations.
Only one transport may own a physical UART. The diagnostic command
`SERIAL_STATUS` is global, so configure one transport instance per Klippy.

| Option | Default | Constraint |
| --- | --- | --- |
| `serial` | `/dev/ttyS5` | Platform-owned UART device path |
| `baud` | `230400` | Positive integer |
| `default_timeout` | `1.0` | Positive seconds; used when a caller passes `None` |
| `read_timeout` | `0.05` | Positive seconds |
| `frame_timeout` | At least `0.1` | Positive seconds; twice the maximum frame wire time if longer |
| `write_timeout` | `1.0` | Positive seconds |
| `connect_settle` | `0.05` | Nonnegative seconds |
| `read_chunk` | `4096` | Positive maximum read size |
| `max_queued_frames` | `64` | Positive receive-queue capacity |

The module uses Klipper's existing pyserial and greenlet dependencies.
`serial_485:ready` is emitted on the reactor after connection. It means that
the transport opened, not that motors or CFS boxes have been identified or
are ready to actuate. Connection errors leave the transport unavailable.

### Driver contract

- `build_485_body()` builds an address, length, header and function body.
  `build_485_frame()` adds the preamble and CRC for wire-level diagnostics.
- `cmd_send_data_with_response()` accepts a body without preamble or CRC.
  It returns a complete validated wire frame, or `None` on timeout.
  Transport failures raise an exception. The default is one attempt.
- Address and function must match a unicast request. Broadcast requests
  accept the first matching-function reply from any address. Multi-device
  enumeration must be implemented by the discovery driver; this method does
  not return every responder.
- The receive path handles fragmented frames, concatenated frames, noise and
  CRC failures. The CRC covers length and payload, as the K2 protocol requires.
  Device status bytes remain in the response for the calling driver to decode.
  Incomplete candidates expire after `frame_timeout`, checked on each read,
  including empty reads. This lets valid buffered replies pass a corrupt
  length without waiting for another packet. The serial read timeout bounds
  the interval between expiration checks. Expiration increments the
  `incomplete_expired` status counter.
- `request_session()` reserves consecutive transactions for its caller.
  Requests through the wrapper inherit that caller's session. Always use the
  context manager so an exception releases ownership. Nested sessions are
  rejected. Other callers wait until the session ends.
- `priority_requests()` moves queued requests ahead of ordinary traffic.
  It does not interrupt an active transaction or another caller's session.
- `get_status()` exposes connection state, queue sizes and transport counters.
  `SERIAL_STATUS` reports the same information to the console.

Drivers must choose retries according to the operation. A timed-out write may
already have actuated hardware; the transport cannot decide whether repeating
it is safe. Frames have no transaction ID, so a late response with the same
address and function cannot always be distinguished from the current reply.
Do not infer successful actuation solely from a transport match.

Shutdown, disconnect, firmware restart and serial I/O failures close the port
and cancel pending requests. They prevent automatic reopening. A subsequent
Klipper connection must reestablish device readiness through the owning
drivers before actuation. Motor/CFS interlocks must handle loss of transport;
closing a UART alone does not stop an already running device.

## Validation

Run the transport regression tests from the repository root:

```sh
python3 -m unittest discover -s test/k2 -v
```

They use a simulated UART and test protocol framing, corruption recovery,
reply matching, request ordering, sessions and cancellation. They do not
establish compatibility with any printer model or controller firmware.
Hardware qualification must record the model, board, controller versions and
the operations exercised. The existing mixed Cartographer/PRTouch workflow
is outside this port.

See [K2 Plus Z alignment](z-alignment.md) for bottom-switch preparation,
reference frames and controller requirements.

See [PRTouch compatibility](prtouch.md) for nozzle-controller arming,
upstream probe sessions and secondary-probe ownership.

See [Thermal and fan supervision](thermal-supervision.md) for tachometer
policies, circulation, manual ventilation and PTC power limits.

See [CFS integration](cfs.md) for discovery, filament operations, tool changes,
runout, recovery and required companion profiles.

See [K2 Plus belt tension recovery](belt-tension.md) for manual adjustment
and Creality calibration firmware.

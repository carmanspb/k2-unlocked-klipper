# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2027 Simon P. <219259732+carmanspb@users.noreply.github.com>
#
# This file may be distributed under the terms of the GNU General Public
# License version 3 or later.
#
# Part of K2 Unlocked Hardware Bus client.
# Source: https://github.com/carmanspb/k2-unlocked-klipper
(
    'Klippy reactor client for the local K2 hardware-bus daemon.\n'
    '\n'
    'This module never opens a UART. The independent daemon enforces '
    'typed wire\n'
    'operation admission. The client uses the same typed protocol in '
    'normal service mode and isolated\n'
    'software integration tests.\n'
)
import errno
import logging
import math
import socket
import struct
import threading
from collections import deque
from contextlib import contextmanager

import greenlet

from .k2_hardware_bus_codec import (
    PACK_HEAD, PACK_LEN_MIN, PACK_LEN_MAX, CFS_DISCOVERY_ADDR,
    CFS_DISCOVERY_FUNC, CFS_DISCOVERY_WINDOW, crc8,
    build_485_body, build_485_frame, check_485_frame_crc,
    get_address_desc, get_func_desc,
)
from .k2_hardware_bus_context import (
    CTX_IDLE, CTX_PRINTING, CTX_HOMING, CTX_CFS_PATH,
    CTX_MOTOR_STARTUP, CTX_STRAP_HELD, CTX_STRAP_RESTORED,
    CTX_SIDE_ELIGIBLE, CTX_STARTUP_TERMINAL, CTX_SHUTDOWN,
    CTX_PAUSED, CTX_RECLAIM_SAFE, CTX_MOTOR_READY, capture_context,
)

DEFAULT_SOCKET = "/run/k2-hardware-bus/control.sock"
HEADER = struct.Struct("<2sBBBBHQ")
IPC_VERSION = 4
HELLO_STATE = struct.Struct("<QQ")
HELLO_SNAPSHOT = struct.Struct("<QQQBBBB")
CONTEXT = struct.Struct("<QQIQQQQQ")
TRANSACTION = struct.Struct("<QQIBBBB12sB")
SESSION = struct.Struct("<QQQB")
MAX_PACKET = 2048

(HELLO, INVENTORY, CANCEL, PING, QUERY_STATE, REQUEST, SESSION_BEGIN,
 SESSION_END, SET_CONTEXT) = range(1, 10)
QUIESCE = 12
COMPLETE = 128
CFS_PROGRESS = 129
FAULT_EVENT = 130
FAULT_EVENT_DATA = struct.Struct("<QQQQB")
FAULT_REASONS = ("", "uart_rx", "uart_tx", "tx_deadline", "unclosed_wire",
                 "control", "owner_lost", "internal", "critical_deadline",
                 "cfs_motion_uncertain",
                 "cfs_topology_uncertain", "unverified_trailing_event")
CFS_PROGRESS_HEADER = struct.Struct("<QQQQB")
(OK, BUSY, INVALID, TIMEOUT, AMBIGUOUS, CANCELLED, FAULT, BLOCKED_LOADER,
 DEFERRED, FENCED, LEASE_CONFLICT, NOT_READY) = range(12)
STATUS_NAMES = ("ok", "busy", "invalid", "timeout", "ambiguous", "cancelled",
                "fault", "blocked_loader", "deferred", "fenced",
                "lease_conflict", "not_ready")

(REQ_IDLE_ONLY, REQ_PRIORITY_HINT, REQ_COLLECTION, REQ_PERIODIC,
 REQ_EVENT_VERIFY, REQ_DRIVER_READY) = 1, 2, 4, 8, 16, 32


class BusProtectionLeaseConflict(RuntimeError):
    """Event verification was never transmitted: unresolved extended lease."""


class BusDriverNotReady(RuntimeError):
    ('The native readiness deadline expired without a verified enabled '
     'driver.')


class BusDeferred(RuntimeError):
    """No wire transaction was admitted."""


class BusReadAmbiguous(RuntimeError):
    """An admitted read did not produce independently valid evidence."""


class BusReadTimeout(BusReadAmbiguous):
    """An admitted state observation timed out and its identity is fenced."""


class BusReadFenced(RuntimeError):
    """Prior unresolved response identity prevents a fresh read."""

# Bounded local ingress. The daemon must also reserve its own independent
# critical admission/completion capacity; this limit does not confer priority.
MAX_ORDINARY_PENDING = 24
MAX_PENDING = 32
MAX_IO_PER_TURN = 16
# Control liveness budgets derived from existing 1s motor command and 50ms
# no-ack policies. Queue ceilings are not physical motor deadlines.
CONTROL_BUDGET = 1.0
HEARTBEAT_INTERVAL = CONTROL_BUDGET / 2.
# One longest legal legacy force-RFID lease: 4 slots at 190s each.
MAX_LEGACY_LEASE = 4 * 190.
# Native scheduler queue ceiling, not a physical motor deadline.
LAB_CRITICAL_QUEUE_LIMIT = 60.
# IPC liveness ceiling, not device readiness authority. The versioned service
# policy owns the earlier immutable operation deadline and all observations.
DRIVER_READY_POLICY_MAX = 5.


def _encode(kind, ident, payload=b""):
    if len(payload) > MAX_PACKET - HEADER.size or ident <= 0:
        raise ValueError("invalid hardware-bus packet size or id")
    return HEADER.pack(b"K2", IPC_VERSION, kind, 0, 0,
                       len(payload), ident) + payload


def _decode(data):
    if not HEADER.size <= len(data) <= MAX_PACKET:
        raise ValueError("invalid hardware-bus packet size")
    (magic, version, kind, status, reserved, length, ident) = (
        HEADER.unpack_from(data))
    if (magic != b"K2" or version != IPC_VERSION
            or kind not in (COMPLETE, CFS_PROGRESS, FAULT_EVENT) or reserved
            or status >= len(STATUS_NAMES)
            or length != len(data) - HEADER.size or not ident):
        raise ValueError("invalid hardware-bus completion header")
    payload = data[HEADER.size:]
    if kind == FAULT_EVENT:
        if status != FAULT or len(payload) != FAULT_EVENT_DATA.size:
            raise ValueError("invalid hardware-bus fatal event payload")
    elif ((status != OK and payload) or
          (kind == CFS_PROGRESS and status != OK)):
        raise ValueError("invalid hardware-bus event/failure payload")
    return kind, ident, status, payload


class _Pending:
    def __init__(self, ident, kind, deadline, completion, handler,
                 progress_cb, submitted=None):
        self.ident = ident
        self.kind = kind
        self.deadline = deadline
        self.submitted = submitted
        self.completion = completion
        self.handler = handler
        self.progress_cb = progress_cb
        self.progress_seq = 0
        self.inventory_generation = None
        self.progress_mask = None
        self.progress_uidmap = None


class _BusSession:
    def __init__(self, owner):
        self.owner = owner
        self.token = None
        self.generation = None
        self.authority = None

    def __enter__(self):
        caller = self.owner._caller()
        if caller in self.owner._session_callers:
            raise RuntimeError("serial485 nested sessions are not supported")
        self.token = self.owner._new_token()
        self.owner._session_callers[caller] = self.token
        try:
            self.generation, self.authority = self.owner._session_control(
                self.token, SESSION_BEGIN)
            self.owner._session_authorities[self.token] = (
                self.generation,self.authority)
        except Exception:
            del self.owner._session_callers[caller]
            self.token = None
            self.owner._notify_quiesce()
            raise
        return self

    def __exit__(self, _exc_type, _exc, _tb):
        if self.token is None:
            return
        try:
            if (self.owner._connected
                    and self.owner._generation == self.generation):
                self.owner._session_control(self.token, SESSION_END)
        finally:
            self.owner._session_callers.pop(self.owner._caller(), None)
            self.owner._session_authorities.pop(self.token,None)
            self.token = None
            self.owner._notify_quiesce()

    def cmd_send_data_with_response(self, data, timeout=1.0, attempts=1):
        if (self.token is None
                or self.owner._generation != self.generation):
            raise RuntimeError("serial485 session is not active")
        return self.owner._send_data_with_response(
            data, timeout, attempts, session=self.token)


class K2HardwareBusClient:
    """One local IPC owner attached to Klippy's existing reactor."""

    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.section_name = config.get_name()
        self.name = self.section_name.split()[-1]
        # These old options are consumed for config compatibility; only
        # daemon configuration owns the physical tty and baud.
        self.serial_port = config.get("serial", "/dev/ttyS5")
        self.baud = config.getint("baud", 230400, minval=1)
        if self.baud != 230400:
            raise config.error("K2 Hardware Bus requires 230400-baud UART")
        self.default_timeout = config.getfloat("default_timeout", 1., above=0.)
        config.getfloat("read_timeout", .05, above=0.)
        config.getfloat("frame_timeout", .1, above=0.)
        config.getfloat("connect_settle", .05, minval=0.)
        config.getfloat("write_timeout", 1., above=0.)
        config.getint("read_chunk", 4096, minval=1)
        config.getint("max_queued_frames", 64, minval=1)
        self.socket_path = config.get("socket", DEFAULT_SOCKET)
        self._thread_ident = threading.get_ident()
        self._fd_handler = None
        self._sock = None
        self._connecting = False
        self._connected = False
        self._accept_requests = False
        self._connection_attempt = 0
        self._quiesced = False
        self._quiescing = False
        self._quiesce_waiter = None
        self._restart_registered = False
        self._instance = self._generation = 0
        self._snapshot_sequence = 0
        self._expected_motors = 0
        self._expected_belts = 0
        self._declared_capabilities = None
        self._context_epochs = dict(operation=1,path=1,identity=1)
        self._revoked_authority = {}
        self._next_id = 0
        self._token_lock = threading.Lock()
        self._token_seq = 0
        self._session_callers = {}
        self._session_authorities = {}
        self._priority_callers = {}
        self._pending = {}
        self._out = deque()
        self._next_heartbeat = self.reactor.NEVER
        self._ping_pending = False
        self._context_lock = self.reactor.mutex()
        self._context_revision = 0
        self._context_facts = None
        self._context_dirty = False
        self._context_callback = False
        # Actual measured GPIO proof, furnished by Klipper motor pin manager.
        # Never infer restored state from a boolean default.
        self._strap_proof = None
        self._strap_epoch = None
        self._strap_waiters = []
        self._print_pending = False
        self._home_moves = set()
        self._external_ordinary = threading.BoundedSemaphore(
            MAX_ORDINARY_PENDING)
        self._external_critical = threading.BoundedSemaphore(
            MAX_PENDING - MAX_ORDINARY_PENDING)
        self._timer = self.reactor.register_timer(self._watchdog)
        self._stats = dict(connects=0, disconnects=0, completions=0,
                           ipc_requests=0, ipc_errors=0,
                           admission_busy=0, admitted_timeouts=0,
                           pre_tx_deferred=0, read_fenced=0, read_ambiguous=0,
                           max_wire_pending_age_ms=0.)
        for event, callback in (
                ("klippy:connect", self._handle_connect),
                ("klippy:disconnect", self._handle_disconnect),
                ("klippy:shutdown", self._handle_shutdown),
                ("klippy:firmware_restart", self._handle_firmware_restart),
                ("virtual_sdcard:before_start", self._preprint),
                ("pause_resume:cancel_requested", self._pre_cancel),
                ("virtual_sdcard:reset_file", self._clear_print_pending),
                ("print_stats:complete_printing", self._clear_print_pending),
                ("print_stats:cancelled_printing", self._clear_print_pending),
                ("print_stats:error_printing", self._clear_print_pending),
                ("print_stats:reset", self._clear_print_pending),
                ("homing:homing_move_begin", self._home_begin),
                ("homing:homing_move_end", self._home_end),
                ("motor_control:bus_strap_state", self._strap_changed)):
            self.printer.register_event_handler(event, callback)
        for event in ("klippy:ready", "motor_control:startup_settled",
                      "motor_control:startup_started",
                      "box:ready", "box:operation_started",
                      "box:operation_ended", "box:poll_sample",
                      "box:telemetry_disconnected", "idle_timeout:idle",
                      "idle_timeout:ready", "idle_timeout:printing",
                      "pause_resume:resumed", "pause_resume:cancelled",
                      "print_stats:paused",
                      "print_stats:complete_printing",
                      "print_stats:cancelled_printing",
                      "print_stats:error_printing", "print_stats:reset",
                      "virtual_sdcard:reset_file"):
            self.printer.register_event_handler(event, self._state_changed)
        self.gcode.register_command("SERIAL_STATUS", self.cmd_SERIAL_STATUS,
                                    desc="Show K2 bus IPC status")

    @staticmethod
    def _caller():
        return greenlet.getcurrent()

    def _new_token(self):
        with self._token_lock:
            self._token_seq += 1
            return self._token_seq

    @contextmanager
    def priority_requests(self):
        caller = self._caller()
        self._priority_callers[caller] = (
            self._priority_callers.get(caller, 0) + 1)
        try:
            yield
        finally:
            depth = self._priority_callers.pop(caller) - 1
            if depth:
                self._priority_callers[caller] = depth

    def request_session(self):
        return _BusSession(self)

    def _handle_connect(self):
        if self._sock is not None or self.printer.is_shutdown():
            return
        if not self._restart_registered:
            # All extras have already registered their restart handlers.
            # Motor cleanup precedes this transport handoff.
            self.printer.register_event_handler(
                "gcode:request_restart", self._prepare_restart)
            self._restart_registered = True
        self._accept_requests = True
        self._connection_attempt += 1
        attempt = self._connection_attempt
        try:
            sock = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            sock.setblocking(False)
            self._sock = sock
            status = sock.connect_ex(self.socket_path)
            if status not in (0, errno.EINPROGRESS, errno.EALREADY):
                raise OSError(status, "K2 Hardware Bus connect")
            self._fd_handler = self.reactor.register_fd(
                sock.fileno(),
                lambda now: self._read_ready(now)
                if attempt == self._connection_attempt else None,
                lambda now: self._write_ready(now)
                if attempt == self._connection_attempt else None)
            self._connecting = status != 0
            if self._connecting:
                self._next_heartbeat = self.reactor.monotonic() + CONTROL_BUDGET
                self._update_wake()
                self._schedule_watchdog()
            else:
                self._start_hello()
        except Exception as exc:
            self._transport_failure("connect_error", exc)

    @staticmethod
    def _capability_mask(addresses, base, width, label):
        mask = 0
        for address in addresses:
            if type(address) is not int or not base <= address < base + width:
                raise RuntimeError("unsupported %s bus address: %r" % (label,
                    address))
            bit = 1 << (address - base)
            if mask & bit:
                raise RuntimeError("duplicate %s bus address: 0x%02x" % (label,
                    address))
            mask |= bit
        return mask

    def _configured_capabilities(self):
        # All configured extras have completed construction by klippy:connect.
        # Use their actual address contracts; model names do not confer device
        # presence or authority. Native admission still requires verified
        # replies.
        motor = self.printer.lookup_object("motor_control", None)
        if motor is None:
            raise RuntimeError("hardware bus requires configured motor_control")
        motors = self._capability_mask(motor.axes.serial_target_addrs(),
                                       0x81, 4, "motor")
        if motors & 0x03 != 0x03:
            raise RuntimeError(
                "hardware bus requires configured XY motor addresses")
        belt = self.printer.lookup_object("k2_belt_tension", None)
        belts = 0
        if belt is not None:
            belts = self._capability_mask(belt.addresses.values(),
                                          0x21, 2, "belt")
            if not belts:
                raise RuntimeError(
                    "configured belt object has no bus addresses")
        return motors, belts

    def _start_hello(self):
        self._connecting = False
        self._next_heartbeat = self.reactor.NEVER
        self._declared_capabilities = self._configured_capabilities()
        self._queue(HELLO, b"K" + bytes(self._declared_capabilities),
                    CONTROL_BUDGET, control=True,
                    handler=self._hello_completed)

    def _hello_completed(self, status, payload):
        if status != OK or len(payload) != HELLO_SNAPSHOT.size:
            raise RuntimeError("hardware-bus principal handshake refused")
        instance, generation, sequence, motors, cfs, expected, belts = (
            HELLO_SNAPSHOT.unpack(payload))
        if (not instance or not generation or not sequence or self._connected
                or motors or cfs or expected & ~0x0f or belts & ~0x03
                or (expected, belts) != self._declared_capabilities):
            raise RuntimeError(
                "invalid hardware-bus initial authority snapshot")
        self._instance, self._generation = instance, generation
        self._snapshot_sequence = sequence
        self._expected_motors, self._expected_belts = expected, belts
        self._connected = True
        self._stats["connects"] += 1
        logging.info("K2 Hardware Bus connected epoch=%s gen=%s ABI=%s",
                     instance, generation, IPC_VERSION)
        self._context_revision = 0
        self._context_facts = None
        self._next_heartbeat = self.reactor.monotonic() + HEARTBEAT_INTERVAL
        self._schedule_watchdog()
        # Do not dispatch potentially yielding consumers in an fd callback.
        epoch = (self._instance,self._generation)
        self.reactor.register_callback(lambda now: self._emit_ready(now,epoch))
        self._schedule_context_update()

    def _emit_ready(self, eventtime, epoch):
        if (self._connected and epoch == (self._instance,self._generation)
                and not self.printer.is_shutdown()):
            self.printer.send_event("serial_485:ready")
        return self.reactor.NEVER

    def _update_wake(self):
        if self._fd_handler is not None:
            self.reactor.set_fd_wake(
                self._fd_handler, True, self._connecting or bool(self._out))

    def _queue(self, kind, payload, budget, *, control=False,
               critical=False, handler=None, progress_cb=None):
        if self._sock is None or not self._accept_requests:
            raise RuntimeError("serial485 transport is unavailable")
        limit = MAX_PENDING if control or critical else MAX_ORDINARY_PENDING
        if len(self._pending) >= limit:
            raise RuntimeError("hardware-bus client ingress full")
        self._next_id += 1
        data = _encode(kind, self._next_id, payload)
        submitted = self.reactor.monotonic()
        pending = _Pending(
            self._next_id, kind, submitted + budget,
            self.reactor.completion(), handler, progress_cb, submitted)
        self._pending[pending.ident] = pending
        # Request ordering is significant: context and session controls
        # precede their work. Priority changes only at daemon arbitration.
        self._out.append(data)
        self._stats["ipc_requests"] += 1
        self._update_wake()
        self._schedule_watchdog()
        return pending

    def _write_ready(self, eventtime):
        if self._sock is None:
            return
        try:
            if self._connecting:
                error = self._sock.getsockopt(socket.SOL_SOCKET,
                                              socket.SO_ERROR)
                if error:
                    raise OSError(error, "K2 Hardware Bus connect")
                self._start_hello()
            for _ in range(MAX_IO_PER_TURN):
                if not self._out:
                    break
                data = self._out[0]
                try:
                    sent = self._sock.send(data)
                except (BlockingIOError, InterruptedError):
                    break
                # SOCK_SEQPACKET must retain one complete message per send.
                if sent != len(data):
                    raise RuntimeError("partial hardware-bus seqpacket send")
                self._out.popleft()
            self._update_wake()
        except Exception as exc:
            self._transport_failure("send_error", exc)

    def _read_ready(self, eventtime):
        if self._sock is None:
            return
        try:
            for _ in range(MAX_IO_PER_TURN):
                try:
                    data, _, flags, _ = self._sock.recvmsg(MAX_PACKET)
                except (BlockingIOError, InterruptedError):
                    return
                if not data:
                    raise RuntimeError("hardware-bus IPC disconnected")
                if flags & socket.MSG_TRUNC:
                    raise ValueError("truncated hardware-bus seqpacket")
                kind, ident, status, payload = _decode(data)
                if kind == FAULT_EVENT:
                    self._deliver_fault(ident,payload)
                    return
                pending = self._pending.get(ident)
                if (pending is None
                        or self.reactor.monotonic() >= pending.deadline):
                    raise ValueError("unknown/expired hardware-bus completion")
                if kind == CFS_PROGRESS:
                    self._deliver_cfs_progress(pending, payload)
                    continue
                if pending.kind in (11, 13) and status == OK:
                    self._validate_cfs_terminal(pending,payload)
                # Validate completion before releasing pending ownership; if
                # validation raises, disconnect and fail every waiter.
                if pending.handler is not None:
                    pending.handler(status, payload)
                self._pending.pop(ident, None)
                if pending.kind == REQUEST:
                    age_ms = 1000. * (
                        self.reactor.monotonic() - pending.submitted)
                    self._stats["max_wire_pending_age_ms"] = max(
                        self._stats["max_wire_pending_age_ms"], age_ms)
                self._stats["completions"] += 1
                pending.completion.complete((status, payload, None))
                self._notify_quiesce()
                self._schedule_watchdog()
        except Exception as exc:
            self._transport_failure("reader_error", exc)

    def _deliver_fault(self, sequence, payload):
        epoch, generation, request, token, reason = (
            FAULT_EVENT_DATA.unpack(payload))
        if (not self._connected or epoch != self._instance or
                generation != self._generation or
                sequence != self._snapshot_sequence + 1 or
                not 0 < reason < len(FAULT_REASONS)):
            raise ValueError(
                "invalid hardware-bus fatal event generation/reason")
        # The authentic daemon reports loss before closing where possible.
        # Release all client readiness/waiters immediately; no heartbeat wait.
        self._snapshot_sequence = sequence
        detail = RuntimeError("daemon fault %s request=%d session=%d" %
                              (FAULT_REASONS[reason], request, token))
        self._transport_failure(
            "send_error" if reason in (2, 3) else "reader_error", detail)

    def _validate_cfs_terminal(self, pending, payload):
        if pending.kind == 11:
            from .k2_hardware_bus_cfs import CFS_SETTLED, HEAD, decode_snapshot
            if len(payload) < HEAD.size:
                raise ValueError("truncated terminal CFS evidence")
            phase, epoch, inventory, _ = HEAD.unpack_from(payload)
            if (epoch != self._instance or not inventory or
                    pending.inventory_generation not in (None,inventory)):
                raise ValueError("terminal CFS evidence generation mismatch")
            result = decode_snapshot(payload,{})
            # A failed/identity-changed snapshot cannot introduce readiness.
            # Settled facts must exactly match the final published scope.
            if (phase == CFS_SETTLED and
                    (not pending.progress_seq or
                     result.online != pending.progress_uidmap)):
                raise ValueError(
                    "terminal CFS mapping differs from current evidence")
        elif pending.kind == 13:
            # Reclaim terminal ABI is a recovered mask, not a second
            # snapshot. Even an empty success requires current progress.
            if (len(payload) != 1 or not pending.progress_seq or
                    payload[0] & ~(pending.progress_mask or 0)):
                raise ValueError(
                    "terminal CFS reclaim mask lacks current evidence")

    def _deliver_cfs_progress(self, pending, payload):
        if (pending.kind not in (11, 13)
                or len(payload) != CFS_PROGRESS_HEADER.size + 4 * 12):
            raise ValueError("progress for non-lifecycle request")
        epoch, inventory, generation, seq, mask = (
            CFS_PROGRESS_HEADER.unpack_from(payload))
        if (epoch != self._instance or generation != self._generation
                or not inventory or seq != pending.progress_seq + 1
                or mask & ~0x0f):
            raise ValueError("invalid lifecycle progress generation/sequence")
        previous = pending.inventory_generation
        if previous is not None and previous != inventory:
            # A global loader transition revokes all old topology evidence,
            # then opens exactly the next inventory scope with no UID claims.
            # Both zero-mask events are required before new identities appear.
            if (inventory != previous + 1 or pending.progress_mask != 0
                    or mask != 0):
                raise ValueError("invalid lifecycle inventory scope transition")
        uidmap = {}
        for index in range(4):
            pos = CFS_PROGRESS_HEADER.size + index * 12
            uid = bytes(payload[pos:pos + 12])
            if mask & (1 << index):
                if not any(uid) or uid in uidmap.values():
                    raise ValueError("invalid lifecycle progress UID")
                uidmap[index + 1] = uid
            elif any(uid):
                raise ValueError("unverified lifecycle progress UID")
        pending.progress_seq = seq
        pending.inventory_generation = inventory
        pending.progress_mask = mask
        pending.progress_uidmap = dict(uidmap)
        if pending.progress_cb is not None:
            # Must not yield or submit work. Terminal completion remains
            # the authoritative mapping; progress is display-only evidence.
            pending.progress_cb(mask, uidmap, inventory)

    def _schedule_watchdog(self):
        if self._sock is None:
            self.reactor.update_timer(self._timer, self.reactor.NEVER)
            return
        deadline = min((p.deadline for p in self._pending.values()),
                       default=self.reactor.NEVER)
        self.reactor.update_timer(self._timer,
                                  min(deadline, self._next_heartbeat))

    def _ping_completed(self, status, payload):
        if (status != OK or len(payload) != HELLO_STATE.size
                or HELLO_STATE.unpack(payload)
                   != (self._instance, self._generation)):
            raise RuntimeError("hardware-bus IPC liveness/epoch mismatch")
        self._ping_pending = False
        self._next_heartbeat = self.reactor.monotonic() + HEARTBEAT_INTERVAL

    def _watchdog(self, eventtime):
        if self._sock is None:
            return self.reactor.NEVER
        try:
            if any(p.deadline <= eventtime for p in self._pending.values()):
                raise RuntimeError("hardware-bus IPC deadline expired")
            if self._connecting and self._next_heartbeat <= eventtime:
                raise RuntimeError("hardware-bus IPC connect deadline expired")
            if (self._connected and not self._ping_pending
                    and self._next_heartbeat <= eventtime):
                self._ping_pending = True
                self._next_heartbeat = self.reactor.NEVER
                self._queue(PING, b"", CONTROL_BUDGET, control=True,
                            handler=self._ping_completed)
            deadline = min((p.deadline for p in self._pending.values()),
                           default=self.reactor.NEVER)
            return min(deadline, self._next_heartbeat)
        except Exception as exc:
            self._transport_failure("reader_error", exc)
            return self.reactor.NEVER

    def _transport_failure(self, reason, exc):
        self._stats["ipc_errors"] += 1
        logging.warning("K2 Hardware Bus %s epoch=%s gen=%s: %s",
                        reason, self._instance, self._generation, exc)
        self._disconnect(reason)

    def _handle_disconnect(self):
        self._disconnect("klippy:disconnect")

    def _handle_shutdown(self):
        self._disconnect("klippy:shutdown")

    def _prepare_restart(self, _print_time):
        if not self._connected or self.printer.is_shutdown():
            return
        toolhead = self.printer.lookup_object("toolhead", None)
        if toolhead is None:
            return
        # Existing gcode restart waits for queued motion anyway. Never
        # transfer ownership while the actual device path is active.
        toolhead.wait_moves()
        if not self._facts()[0] & CTX_IDLE:
            # An active/unknown-state restart retains existing protection;
            # never treat it as a clean owner release.
            return
        try:
            released = self._quiesce_if_safe()
        except RuntimeError as exc:
            raise self.printer.command_error(
                "Hardware Bus owner release failed: %s" % exc)
        if not released:
            raise self.printer.command_error(
                "Hardware Bus owner release is not verified. Retry restart "
                "when the bus is idle.")

    def _notify_quiesce(self):
        waiter = self._quiesce_waiter
        if waiter is None:
            return
        if threading.get_ident() == self._thread_ident:
            waiter.complete(True)
        else:
            self.reactor.async_complete(waiter, True)

    def _safe_handoff_facts(self):
        flags = self._facts()[0]
        return ((flags & (CTX_IDLE | CTX_STRAP_RESTORED)) ==
                (CTX_IDLE | CTX_STRAP_RESTORED) and
                not flags & (CTX_PRINTING | CTX_HOMING | CTX_CFS_PATH))

    def _quiesce_if_safe(self):
        if (not self._connected or self._quiescing
                or not self._safe_handoff_facts()):
            return False
        # Stop admitting new application work; existing lease/session ends,
        # context and heartbeat continue. Wait only on actual completions
        # and use the same source-derived lab maximum lease bound.
        self._quiescing = True
        deadline = self.reactor.monotonic() + MAX_LEGACY_LEASE + CONTROL_BUDGET
        try:
            while self._connected:
                if not self._safe_handoff_facts():
                    return False
                waiter = self.reactor.completion()
                self._quiesce_waiter = waiter
                busy = bool(self._session_callers or any(
                    p.kind in (REQUEST, SESSION_BEGIN, SESSION_END, 11, 13)
                    for p in self._pending.values()))
                if not busy:
                    break
                if not waiter.wait(deadline, False):
                    return False
            if not self._connected or not self._safe_handoff_facts():
                return False
            revision = self._ensure_context()
            status, reply = self._rpc(
                QUIESCE, HELLO_STATE.pack(self._generation, revision),
                CONTROL_BUDGET, control=True)
            if status != OK or reply:
                return False
            self._quiesced = True
            self._disconnect("klippy:quiesced")
            return True
        finally:
            self._quiesce_waiter = None
            self._quiescing = False

    def _handle_firmware_restart(self):
        self._disconnect("klippy:firmware_restart")

    def _disconnect(self, reason):
        was_connected = self._connected or self._accept_requests
        # Revoke readiness and admission before any waiting caller resumes.
        self._connected = False
        self._accept_requests = False
        self._connecting = False
        self._snapshot_sequence = 0
        self._expected_motors = self._expected_belts = 0
        self._declared_capabilities = None
        self._context_facts = None
        self._revoked_authority.clear()
        self._strap_proof = None
        self._strap_epoch = None
        self._context_dirty = False
        self._context_callback = False
        self._next_heartbeat = self.reactor.NEVER
        self._ping_pending = False
        if self._fd_handler is not None:
            self.reactor.unregister_fd(self._fd_handler)
            self._fd_handler = None
        if self._sock is not None:
            self._sock.close()
            self._sock = None
        self._out.clear()
        pending = list(self._pending.values())
        self._pending.clear()
        # Wake waiters only after state invalidation; no operation replay.
        for waiter in self._strap_waiters:
            waiter.complete(False)
        self._strap_waiters.clear()
        error = RuntimeError("serial485 transport disconnected: %s" % reason)
        for call in pending:
            call.completion.complete((FAULT, b"", error))
        self._notify_quiesce()
        self._schedule_watchdog()
        if was_connected:
            self._stats["disconnects"] += 1
            attempt = self._connection_attempt
            def publish_disconnect(_now):
                if (attempt == self._connection_attempt and
                        not self._connected):
                    self.printer.send_event("serial_485:disconnect",reason)
            self.reactor.register_callback(publish_disconnect)

    def _wait(self, pending):
        result = pending.completion.wait(pending.deadline)
        if result is None:
            self._transport_failure("reader_error",
                                    RuntimeError("IPC completion timeout"))
            raise RuntimeError("serial485 IPC completion timeout")
        status, payload, error = result
        if error is not None:
            raise error
        return status, payload

    def _rpc(self, kind, payload, budget, *, control=False, critical=False,
             progress_cb=None):
        if not self._connected:
            raise RuntimeError("serial485 transport is unavailable")
        if self._quiescing and kind in (REQUEST, SESSION_BEGIN, 11, 13):
            raise RuntimeError("hardware-bus transport quiescing")
        return self._wait(self._queue(kind, payload, budget, control=control,
                                      critical=critical,
                                      progress_cb=progress_cb))

    def _preprint(self, *args):
        self._print_pending = True
        self._context_epochs["path"] += 1
        # The before-start event precedes print dispatch. Publish the new
        # authority before returning, yielding only the reactor coroutine.
        if self._connected:
            self._ensure_context()

    def _pre_cancel(self, *args):
        # Web cancellation publishes this event before serialized file and
        # physical cleanup. Stop old operation/session authority first.
        self._context_epochs["path"] += 1
        if self._connected:
            self._ensure_context()

    def _clear_print_pending(self, *args):
        self._print_pending = False
        self._context_epochs["path"] += 1
        self._schedule_context_update()

    def _home_begin(self, move, *args):
        self._home_moves.add(id(move))
        self._context_epochs["path"] += 1
        if self._connected:
            self._ensure_context()

    def _home_end(self, move, *args):
        self._home_moves.discard(id(move))
        self._context_epochs["path"] += 1
        self._schedule_context_update()

    def _state_changed(self, *args):
        self._schedule_context_update()

    def _strap_changed(self, state, *args):
        # This event is emitted only after MCU pin readback, or to explicitly
        # revoke proof before another queued physical sequence.
        motor = self.printer.lookup_object("motor_control", None)
        self._strap_proof = state if state in ("held", "restored") else None
        self._strap_epoch = (
            getattr(motor, "_startup_generation", None)
            if self._strap_proof else None)
        if self._strap_proof == "restored":
            for waiter in self._strap_waiters:
                waiter.complete(True)
            self._strap_waiters.clear()
        if state == "unknown" and self._connected:
            # Revoke before pin writes, not after a deferred callback.
            self._ensure_context()
        else:
            self._schedule_context_update()

    def _schedule_context_update(self):
        self._context_dirty = True
        if not self._connected or self._context_callback:
            return
        self._context_callback = True
        epoch = (self._instance,self._generation)
        self.reactor.register_callback(lambda now: self._refresh_context(now,
            epoch))

    def _refresh_context(self, eventtime, epoch):
        if epoch != (self._instance,self._generation):
            return
        self._context_callback = False
        if not self._connected or self.printer.is_shutdown():
            return
        try:
            self._ensure_context()
        except Exception as exc:
            if self._connected:
                self._transport_failure("send_error", exc)

    def _facts(self):
        flags, motor, cfs = capture_context(self)
        if self._revoked_authority:
            # During transition no scoped CFS work may borrow the old
            # operation/path/UID authority. Motor safety stays independent.
            flags &= ~(CTX_IDLE | CTX_CFS_PATH | CTX_RECLAIM_SAFE |
                       CTX_SIDE_ELIGIBLE | (0x0f << 12))
        return (flags,motor,cfs,self._context_epochs["operation"],
                self._context_epochs["path"],self._context_epochs["identity"])

    def authority_transition(self, kind, scope=None):
        if kind not in self._context_epochs:
            raise ValueError("unknown hardware bus authority kind")
        caller = self._caller()
        if kind in self._revoked_authority:
            raise RuntimeError(
                "hardware-bus authority transition already active")
        self._revoked_authority[kind] = caller
        self._context_epochs[kind] += 1
        if self._connected:
            self._ensure_context()

    def authority_commit(self, kind, scope=None):
        if kind not in self._context_epochs:
            raise ValueError("unknown hardware bus authority kind")
        owner = self._revoked_authority.get(kind)
        if not self._connected and owner is None:
            # Disconnect has revoked every remote token. Let local finally
            # blocks finish; no stale commit can authorize a new connection.
            return
        if owner is not self._caller():
            raise RuntimeError(
                "hardware-bus authority transition owner mismatch")
        del self._revoked_authority[kind]
        if self._connected:
            self._ensure_context()

    def authority_observed(self, kind):
        """Invalidate an already-observed external fact without yielding."""
        if kind not in self._context_epochs:
            raise ValueError("unknown hardware bus authority kind")
        self._context_epochs[kind] += 1
        self._schedule_context_update()

    def cfs_global_reclaim_available(self):
        if not self._connected or self._revoked_authority:
            return False
        flags, _, cfs, *_ = self._facts()
        return bool(cfs and flags & CTX_IDLE and flags & CTX_STRAP_RESTORED
                    and not flags & (CTX_PRINTING | CTX_HOMING | CTX_CFS_PATH))

    def _ensure_context(self):
        # Reactor mutex only protects context publication, not the wire. It is
        # held for the short IPC acknowledgement, never device-response time.
        try:
            with self._context_lock:
                for _ in range(3):
                    facts = self._facts()
                    if facts == self._context_facts:
                        self._context_dirty = False
                        return self._context_revision
                    self._context_revision += 1
                    revision = self._context_revision
                    status, payload = self._rpc(
                        SET_CONTEXT,
                        CONTEXT.pack(self._generation, revision, *facts),
                        CONTROL_BUDGET, control=True)
                    if status != OK or payload:
                        raise RuntimeError("hardware-bus context rejected")
                    self._context_facts = facts
                    if self._facts() == facts:
                        self._context_dirty = False
                        return revision
                raise RuntimeError(
                    "hardware-bus safety context changed repeatedly")

        except Exception as exc:
            # A rejected/unacknowledged revoke leaves remote authority
            # uncertain. Sever it before permitting further local work.
            if self._connected:
                self._transport_failure("send_error",exc)
            raise

    @staticmethod
    def _prepare_body(data):
        body = bytes(data)
        if (len(body) < 4 or len(body) > PACK_LEN_MAX + 1
                or body[0] == PACK_HEAD or body[1] < PACK_LEN_MIN
                or len(body) != body[1] + 1):
            raise ValueError("invalid serial485 request body")
        return body

    def _waiting_context(self, body, deadline):
        # Addressed A2 may observe identity before MCU startup. Only broadcast
        # topology mutations/collection need actual restoration proof; wait on
        # completion event, not a fixed settle/retry timer.
        guarded = (body[0] == 0xfe and body[3] in (0xa0, 0xa1)
                   or body[0] == 0xff and body[3] != 0x0e)
        if guarded and not self._facts()[0] & CTX_STRAP_RESTORED:
            if len(self._strap_waiters) >= MAX_ORDINARY_PENDING:
                raise RuntimeError("hardware-bus strap waiter queue full")
            waiter = self.reactor.completion()
            self._strap_waiters.append(waiter)
            try:
                if not waiter.wait(deadline, False):
                    raise RuntimeError("motor strap restoration not verified")
            finally:
                if waiter in self._strap_waiters:
                    self._strap_waiters.remove(waiter)
        if self.printer.is_shutdown():
            raise RuntimeError("serial485 transport shut down")
        return self._ensure_context()

    @staticmethod
    def _decode_wire_reply(body, payload, collection):
        def frame_ok(frame):
            ok, _, _ = check_485_frame_crc(frame)
            return (ok and frame[4] == body[3] and
                    (body[0] in (0xfe, 0xff) or frame[1] == body[0]))

        if not collection:
            if not payload:
                addr, func, data = body[0], body[3], body[4:]
                silent = (addr == 0xff and func == 0x0e and data == b"\x01"
                          or 0x81 <= addr <= 0x84 and (func, data) in
                          ((0x0c, b"\x05"), (0x05, b"\x01"))
                          or addr == 0xff and func == 0x0b and data == b"\x01")
                if not silent:
                    raise ValueError("missing required hardware-bus response")
                return None
            if not frame_ok(payload):
                raise ValueError("uncorrelated hardware-bus reply")
            return bytes(payload)
        if len(payload) < 2:
            raise ValueError("invalid hardware-bus collection")
        count = int.from_bytes(payload[:2], "little")
        if count > 4:
            raise ValueError("hardware-bus discovery overflow")
        pos, frames = 2, []
        for _ in range(count):
            if pos + 2 > len(payload):
                raise ValueError("truncated hardware-bus collection length")
            length = int.from_bytes(payload[pos:pos + 2], "little")
            pos += 2
            frame = payload[pos:pos + length]
            if len(frame) != length or not frame_ok(frame):
                raise ValueError("invalid hardware-bus collection response")
            frames.append(bytes(frame))
            pos += length
        if pos != len(payload) or len(set(frames)) != len(frames):
            raise ValueError("invalid hardware-bus collection closure")
        return tuple(frames)

    @staticmethod
    def _timeout_is_legacy_none(body):
        # Result translation, not permission. If the daemon erroneously
        # reports a safe read timeout for a mutation, fail closed rather than
        # returning the old retryable None to an application-layer writer.
        addr, header, func, data = body[0], body[2], body[3], body[4:]
        if addr == 0x11:
            return header == 0xff and func == 2 and not data
        if addr in (0x21, 0x22):
            return header == 0 and func in (0, 2, 6)
        if 0x81 <= addr <= 0x84 and header == 0:
            return (func in (8, 0x0e) or
                    (func == 0x0c and data == b"\x0b") or
                    (func == 5 and data == b"\x04") or
                    (func == 6 and data[:1] == b"\x02") or
                    (func == 7 and data[:1] == b"\x06") or
                    (func == 0x11 and data == b"\x04"))
        if header == 0 and 1 <= addr <= 4:
            return func == 0xa2
        if header == 0xff and 1 <= addr <= 4:
            return func in (2, 3, 5, 8, 0xa, 0xe)
        return False

    @staticmethod
    def _critical_wire_budget(body):
        # Reserve transport client liveness/capacity for the exact
        # motor-protection and known-address startup requests even when a
        # legacy caller did not use priority_requests(). The daemon still
        # independently derives actual scheduler class/authority.
        addr, header, func, data = body[0], body[2], body[3], body[4:]
        if header != 0:
            return False
        if addr == 0xff:
            return func == 0x0e and data == b"\x01"
        return (0x81 <= addr <= 0x84 and
                ((func == 0x0e and data == b"\x02") or
                 (func == 0x0c and data in (b"\x05", b"\x0b"))))

    def _scope_for_wire(self, body):
        address, header, function = body[0], body[2], body[3]
        if not (1 <= address <= 4 and header == 0xff and
                function in (0x04,0x0d,0x10,0x11)):
            return (0,bytes(12),0), None
        box = self.printer.lookup_object("box",None)
        getter = getattr(box,"native_wire_scope",None)
        scope = getter() if callable(getter) else None
        if scope is None:
            raise RuntimeError("CFS mutation has no owning operation scope")
        scoped_addr, uid, mask = scope
        uid = bytes(uid)
        if (scoped_addr != address or len(uid) != 12 or not any(uid)
                or not isinstance(mask,int) or not 0 <= mask <= 15
                or getattr(box,"box_ids",{}).get(address) != uid):
            raise RuntimeError(
                "CFS mutation scope does not match current identity")
        epochs = tuple(self._context_epochs[k]
                       for k in ("operation","path","identity"))
        return (address,uid,mask),epochs

    def _do_wire(self, body, response_ms, attempts, session, priority,
                 only_if_idle, collection, scope, scope_epochs, periodic,
                     event_verify=False,
                 driver_ready=False):
        timeout = response_ms / 1000.
        # Post-TX response budget is not an admission deadline. Preserve
        # source-derived maximum protected lease in the isolated emulator
        # rather than invent a new motor queue limit from response timeout.
        # Critical work still reserves ingress and runs at the next legal
        # daemon arbitration boundary. Physical queue/fault latency must be
        # measured before selecting production bounds.
        budget = timeout * attempts + CONTROL_BUDGET
        critical = driver_ready or priority or self._critical_wire_budget(body)
        if driver_ready:
            # Context publication is separate from the native readiness
            # operation. The control helper bounds its own acknowledgements.
            budget = 3 * CONTROL_BUDGET
        elif not only_if_idle:
            budget += (LAB_CRITICAL_QUEUE_LIMIT if self._critical_wire_budget(
                body)
                       else MAX_LEGACY_LEASE)
        deadline = self.reactor.monotonic() + budget
        revision = self._waiting_context(body, deadline)
        if driver_ready:
            # The native operation begins at submission, not during local
            # context publication. This is solely a bounded IPC watchdog.
            deadline = (self.reactor.monotonic() + DRIVER_READY_POLICY_MAX
                        + CONTROL_BUDGET)
        if session and self._session_authorities.get(session) != (
                self._generation,self._session_authority()):
            raise RuntimeError("serial485 session authority changed")
        if scope_epochs is not None:
            current = tuple(self._context_epochs[k]
                            for k in ("operation","path","identity"))
            if current != scope_epochs or self._revoked_authority:
                raise RuntimeError(
                    "CFS mutation authority changed before admission")
        flags = (REQ_IDLE_ONLY if only_if_idle else 0)
        flags |= (REQ_PRIORITY_HINT if priority else 0)
        flags |= (REQ_COLLECTION if collection else 0)
        flags |= (REQ_PERIODIC if periodic else 0)
        flags |= (REQ_EVENT_VERIFY if event_verify else 0)
        flags |= (REQ_DRIVER_READY if driver_ready else 0)
        payload = TRANSACTION.pack(session, revision, response_ms,
                                   attempts, flags, 0, *scope) + body
        remaining = deadline - self.reactor.monotonic()
        if remaining <= 0:
            raise RuntimeError("serial485 local admission deadline expired")
        status, reply = self._rpc(
            REQUEST, payload, remaining, critical=critical)
        if status == NOT_READY:
            if not driver_ready or reply:
                error = RuntimeError("unexpected driver readiness result")
                self._transport_failure("reader_error", error)
                raise error
            raise BusDriverNotReady(
                "XY driver did not enable within the service "
                "readiness deadline")
        if status == LEASE_CONFLICT:
            if not event_verify or reply:
                error = RuntimeError(
                    "unexpected protection lease-conflict result")
                self._transport_failure("reader_error", error)
                raise error
            raise BusProtectionLeaseConflict(
                "Motor protection signal could not be verified: "
                "an extended transaction still owns the bus (no request sent)")
        if status == DEFERRED:
            self._stats["pre_tx_deferred"] += 1
        if status in (BUSY, DEFERRED) and only_if_idle:
            self._stats["admission_busy"] += 1
            return False, None
        if status == DEFERRED:
            raise BusDeferred("serial485 request deferred before transmission")
        if status == AMBIGUOUS and self._timeout_is_legacy_none(body):
            self._stats["read_ambiguous"] += 1
            raise BusReadAmbiguous(
                "serial485 admitted read has ambiguous response")
        if status == FENCED:
            self._stats["read_fenced"] += 1
            raise BusReadFenced(
                "serial485 read fenced by unresolved response identity")
        if status == TIMEOUT:
            self._stats["admitted_timeouts"] += 1
            if not self._timeout_is_legacy_none(body):
                # This status is reserved for proven-safe admitted reads
                # only. Never let
                # any other uncertain mutation/collection look like an
                # empty successful result.
                error = RuntimeError(
                    "invalid safe-timeout status for hardware-bus operation")
                self._transport_failure("reader_error", error)
                raise error
            # Exact side cache and ordinary CFS state observations must
            # notify consumers immediately about the native identity fence.
            # Do not allow stale source/path metadata between an admitted
            # timeout and a subsequent (already fenced) probe.
            addr, header, func, data = body[0], body[2], body[3], body[4:]
            cfs_observation = (
                1 <= addr <= 4 and header == 0xff and
                ((func == 0x0a and not data) or
                 (func == 0x08 and len(data) == 1 and data[0] <= 1) or
                 (func in (0x02, 0x03) and len(data) == 1 and data[0] <= 15)))
            if (driver_ready or addr == 0x11 and body[2:] == b"\xff\x02"
                    or cfs_observation):
                raise BusReadTimeout(
                    "hardware-bus observation timed out after admission")
            return True, None
        if status != OK:
            raise RuntimeError("serial485 hardware-bus request %s" %
                               STATUS_NAMES[status])
        try:
            response = self._decode_wire_reply(body, reply, collection)
            if driver_ready and (not response or len(response) != 9
                                 or response[3] != 0
                                 or response[5:-1] != b"\x00\x01\x01"):
                raise ValueError("unverified XY driver readiness completion")
            return True, response
        except ValueError as exc:
            self._transport_failure("reader_error", exc)
            raise RuntimeError("serial485 invalid IPC wire reply") from exc

    def _invoke(self, function, *, critical=False):
        if threading.get_ident() == self._thread_ident:
            if not hasattr(self._caller(), "timer"):
                raise RuntimeError("serial485 cannot block Klippy dispatch")
            return function()
        # Preserve synchronous return semantics for legacy non-reactor
        # callers, with all socket operations/callbacks on the reactor.
        slots = self._external_critical if critical else self._external_ordinary
        if not slots.acquire(blocking=False):
            raise RuntimeError("hardware-bus external caller queue full")
        done = threading.Event()
        local_lock = threading.Lock()
        state = {"cancelled": False, "started": False}
        result = []

        def call(_now):
            try:
                with local_lock:
                    if state["cancelled"]:
                        return
                    state["started"] = True
                result.append((function(), None))
            except Exception as exc:
                result.append((None, exc))
            finally:
                slots.release()
                done.set()

        try:
            self.reactor.register_async_callback(call)
        except Exception:
            slots.release()
            raise
        if not done.wait(timeout=2 * MAX_LEGACY_LEASE + CONTROL_BUDGET):
            with local_lock:
                state["cancelled"] = True
                started = state["started"]
            if started:
                self.reactor.register_async_callback(
                    lambda _now: self._transport_failure(
                        "reader_error", RuntimeError(
                            "external caller expired")))
            raise RuntimeError("serial485 external completion expired")
        value, error = result[0]
        if error is not None:
            raise error
        return value

    def _submit_wire(self, data, timeout, attempts, session=None,
                     only_if_idle=False, collection=False, periodic=False,
                     event_verify=False,
                     driver_ready=False):
        body = self._prepare_body(data)
        if periodic and (len(body) != 5 or not 0x81 <= body[0] <= 0x84
                         or body[2:] != b"\x00\x0c\x0b" or attempts != 1
                         or session or only_if_idle or collection):
            raise ValueError(
                "periodic protection requires exact singleton read")
        if event_verify and (len(body)!=5 or not 0x81<=body[0]<=0x84
                             or body[2:]!=b"\x00\x0c\x0b" or attempts!=1
                             or session or only_if_idle or collection
                             or periodic):
            raise ValueError("event protection requires exact singleton read")
        if driver_ready and (len(body) != 5 or body[0] not in (0x81, 0x82)
                             or body[2:] != b"\x00\x05\x04" or attempts != 1
                             or session or only_if_idle or collection
                             or periodic
                             or event_verify):
            raise ValueError(
                "driver readiness requires exact XY singleton read")
        if self._quiescing and only_if_idle:
            return False, None
        timeout = float(timeout if timeout is not None
                        else self.default_timeout)
        if (not math.isfinite(timeout) or timeout <= 0.
                or timeout > MAX_LEGACY_LEASE):
            raise ValueError(
                "serial485 response timeout outside protocol bounds")
        if (isinstance(attempts, bool) or not isinstance(attempts, int)
                or not 1 <= attempts <= 3):
            raise ValueError("serial485 attempts must be 1..3")
        response_ms = max(1, math.ceil(timeout * 1000.))
        if driver_ready and response_ms > 1000:
            raise ValueError(
                "driver readiness observation timeout outside bounds")
        scope, scope_epochs = self._scope_for_wire(body)
        caller = self._caller()
        priority = caller in self._priority_callers
        session = (self._session_callers.get(caller, 0)
                   if session is None else session)
        if (periodic or event_verify or driver_ready) and session:
            raise RuntimeError(
                "scoped motor observation cannot borrow a session")
        return self._invoke(
            lambda: self._do_wire(body, response_ms, attempts, session,
                                  priority, only_if_idle, collection,
                                  scope, scope_epochs, periodic, event_verify,
                                      driver_ready),
            critical=driver_ready or priority or self._critical_wire_budget(
                body))

    def _send_data_with_response(self, data, timeout=1.0, attempts=1,
                                 session=None):
        return self._submit_wire(data, timeout, attempts, session)[1]

    def cmd_send_data_with_response(self, data, timeout=1.0, attempts=1):
        return self._send_data_with_response(data, timeout, attempts)

    def send_periodic_protection(self, data, timeout):
        """One routine kinematic observation, not a stall/motion query."""
        return self._submit_wire(data, timeout, 1, periodic=True)[1]

    def send_event_protection(self, data, timeout):
        ('Unexpected kinematic signal: do not queue behind a long owned '
         'lease.')
        return self._submit_wire(data, timeout, 1, session=0,
                                 event_verify=True)[1]

    def wait_motor_driver_ready(self, data, timeout):
        """Delegate readiness observations to the service; never retry here."""
        return self._submit_wire(data, timeout, 1, session=0,
                                 driver_ready=True)[1]

    def try_send_data_with_response(self, data, timeout):
        return self._submit_wire(data, timeout, 1, session=0, only_if_idle=True)

    def cfs_startup(self, target, known, policy, metadata):
        from .k2_hardware_bus_cfs import initialize
        return initialize(self, target, known, policy, metadata)

    def collect_cfs_discovery(self):
        body = build_485_body(CFS_DISCOVERY_ADDR, CFS_DISCOVERY_FUNC,
                              (CFS_DISCOVERY_ADDR, CFS_DISCOVERY_ADDR))
        return self._submit_wire(body, CFS_DISCOVERY_WINDOW, 1,
                                 collection=True)[1]

    def _session_authority(self):
        facts = self._context_facts
        if facts is None:
            return None
        flags, motor, cfs, operation, path, identity = facts
        scoped_flags = (CTX_PRINTING | CTX_HOMING | CTX_CFS_PATH |
                        CTX_MOTOR_STARTUP | CTX_STRAP_HELD |
                        CTX_STRAP_RESTORED | CTX_SHUTDOWN | CTX_PAUSED)
        return (motor,cfs,operation,path,identity,flags & scoped_flags)

    def _session_control(self, token, kind):
        priority = self._caller() in self._priority_callers

        def perform():
            revision = self._ensure_context()
            generation = self._generation
            authority = self._session_authority()
            if (kind == SESSION_END and
                    self._session_authorities.get(token)
                    != (generation, authority)):
                # Native context ACK has already revoked the old token.
                # Do not send a stale SESSION_END or mask the actual failure.
                return generation,authority
            status, reply = self._rpc(
                kind, SESSION.pack(token, revision, generation,
                                   int(priority)),
                LAB_CRITICAL_QUEUE_LIMIT + CONTROL_BUDGET,
                control=True, critical=priority)
            if status != OK or reply:
                raise RuntimeError("hardware-bus session %s" %
                                   STATUS_NAMES[status])
            return generation,authority

        return self._invoke(perform, critical=priority)

    def _status_fields(self):
        # Actual wire counters belong to the daemon. Until typed telemetry
        # arrives, unavailable wire values are explicitly None, never fake 0.
        now = self.reactor.monotonic()
        pending_ages = (1000. * (now - p.submitted)
                        for p in tuple(self._pending.values())
                        if p.kind == REQUEST)
        return {
            "name": self.name, "port": self.serial_port, "baud": self.baud,
            "connected": self._connected, "queued_frames": None,
            "queued_requests": len(self._pending), "active_request_id": None,
            "request_worker_alive": self._connected,
            "buffered_bytes": None,
            "tx_frames": None, "tx_bytes": None, "rx_frames": None,
            "rx_bytes": None, "crc_errors": None, "invalid_len": None,
            "incomplete_expired": None, "unmatched": None,
            "stale_dropped": None, "timeouts": None, "send_errors": None,
            "reader_errors": None, "instance": self._instance,
            "client_generation": self._generation,
            "current_wire_pending_age_ms": max(pending_ages, default=0.),
            **self._stats,
        }

    def get_status(self, eventtime):
        return self._status_fields()

    def stats(self, _eventtime=None):
        fields = self._status_fields()
        return False, "hardware_bus: " + " ".join(
            "%s=%s" % (key, fields[key])
            for key in ("connected", "ipc_requests", "completions",
                        "admission_busy", "pre_tx_deferred",
                        "admitted_timeouts",
                        "read_fenced", "read_ambiguous", "ipc_errors",
                        "max_wire_pending_age_ms"))

    def cmd_SERIAL_STATUS(self, gcmd):
        fields = self._status_fields()
        gcmd.respond_info("hardware_bus " + " ".join(
            "%s=%s" % (key, value) for key, value in fields.items()))


# Compatibility alias for existing Config and extras lookup.
# The former in-process UART transport is no longer used.
Serial_485_Wrapper = K2HardwareBusClient


def load_config_prefix(config):
    return K2HardwareBusClient(config)

# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2027 Simon P. <219259732+carmanspb@users.noreply.github.com>
#
# This file may be distributed under the terms of the GNU General Public
# License version 3 or later.
#
# Part of K2 Unlocked Hardware Bus client.
# Source: https://github.com/carmanspb/k2-unlocked-klipper
"""Typed native CFS lifecycle request and evidence decoding."""

from dataclasses import dataclass
import struct

from .k2_hardware_bus_codec import build_485_body, check_485_frame_crc

CFS_INIT, CFS_RECLAIM = 11, 13
CFS_SETTLED, CFS_FAILED, CFS_IDENTITY_CHANGED, CFS_EXPIRED = 4, 5, 6, 9
IPC_NOT_READY = 11
IDENTITY_CHANGED = "CFS identity changed during an active job"
TOPOLOGY_EXPIRED = "CFS topology initialization expired; topology not verified"
LOADER_BLOCKED = ("CFS is in loader mode; end the active job and reconnect "
                  "when the printer is idle")
FACT_UNKNOWN, FACT_PENDING, FACT_OBSERVED, FACT_FAILED, FACT_SKIPPED = range(5)
UID_BYTES = 12
MAX_DEVICES = 4
HEAD = struct.Struct("<BQQB")
DEVICE = struct.Struct("<8B12s")
FRAME_SIZE = struct.Struct("<H")
# The service owns the actual absolute cutoff (policy max 60s). An
# already admitted request must close legally even when that cutoff is
# reached. Client liveness covers the max single remaining wire lease
# (1s TX + .05 drain + 2s discovery + .05 closing) and 1s control margin.
# This is not a sleep or a second readiness decision.
CFS_BUDGET = 60. + 1. + .05 + 2. + .05 + 1.


@dataclass(frozen=True)
class DeviceEvidence:
    policy: int
    presence: int
    hub: int
    cache: int
    slot_mask: int
    hub_mask: int
    cache_frame: bytes


@dataclass(frozen=True)
class LifecycleResult:
    online: dict
    known: dict
    errors: tuple
    evidence: dict
    generation: int


def validate_known(known):
    """Reject malformed or ambiguous persisted topology before any wire TX."""
    normalized = {}
    for address, uid in known.items():
        if type(address) is not int or not 1 <= address <= MAX_DEVICES:
            raise ValueError("invalid persisted CFS address")
        if not isinstance(uid, (bytes, bytearray, memoryview)):
            raise ValueError("invalid persisted CFS identity type")
        uid = bytes(uid)
        if len(uid) != UID_BYTES or not any(uid) or uid in normalized.values():
            raise ValueError("invalid or duplicate persisted CFS identity")
        normalized[address] = uid
    return normalized


def _validate_cache_frame(frame, address):
    # The startup cache is an exact on-wire RFID record response, not an
    # arbitrary string supplied by the daemon's IPC peer. The higher-level
    # Box parser still interprets material fields after this envelope check.
    if (not check_485_frame_crc(frame)[0] or frame[1] != address
            or frame[3] != 0 or frame[4] != 0x02):
        raise ValueError("invalid native CFS RFID cache frame")
    records = frame[5:-1]
    if any(byte > 0x7f for byte in records):
        raise ValueError("invalid native CFS RFID cache encoding")
    seen = set()
    for record in records.split(b";"):
        if not record:
            continue
        if (len(record) < 2 or record[:1] not in (b"A", b"B", b"C", b"D")
                or record[1:2] != b":" or record[:1] in seen):
            raise ValueError("invalid native CFS RFID cache record")
        seen.add(record[:1])


def encode_init(revision, target, known, policy, metadata, retained_only=False):
    if not 1 <= target <= MAX_DEVICES or revision <= 0:
        raise ValueError("invalid native CFS initialization context")
    known = validate_known(known)
    flags = int(bool(metadata)) | (2 if retained_only else 0)
    data = struct.pack("<QBBB", revision, target, bool(policy), flags)
    for address in range(1, MAX_DEVICES + 1):
        uid = known.get(address)
        if uid is None:
            data += struct.pack("<B12s", 0, b"")
        else:
            uid = bytes(uid)
            if len(uid) != UID_BYTES or not any(uid):
                raise ValueError("invalid persisted CFS identity")
            data += struct.pack("<B12s", 1, uid)
    return data


def decode_snapshot(payload, known):
    if len(payload) < HEAD.size:
        raise ValueError("truncated native CFS snapshot")
    phase, epoch, generation, count = HEAD.unpack_from(payload)
    if (phase not in (CFS_SETTLED, CFS_FAILED, CFS_IDENTITY_CHANGED,
                      CFS_EXPIRED) or not epoch or not generation):
        raise ValueError("invalid native CFS terminal snapshot")
    online, evidence, reservations = {}, {}, validate_known(known)
    pos = HEAD.size
    for address in range(1, MAX_DEVICES + 1):
        if len(payload) - pos < DEVICE.size + FRAME_SIZE.size:
            raise ValueError("truncated native CFS device")
        verified, policy, presence, hub, cache, slots, hubs, mode, uid = (
            DEVICE.unpack_from(payload, pos))
        pos += DEVICE.size
        size, = FRAME_SIZE.unpack_from(payload, pos)
        pos += FRAME_SIZE.size
        if size > len(payload) - pos:
            raise ValueError("truncated native CFS cache")
        frame = bytes(payload[pos:pos + size])
        pos += size
        facts = (policy, presence, hub, cache)
        if (verified not in (0, 1) or any(x > FACT_SKIPPED for x in facts)
                or slots > 15 or hubs > 15 or
                bool(size) != (cache == FACT_OBSERVED)):
            raise ValueError("invalid native CFS device evidence")
        if not verified:
            if any(facts) or slots or hubs or size or mode or any(uid):
                raise ValueError("unverified CFS contains published facts")
            continue
        if mode or not any(uid) or uid in online.values():
            raise ValueError("invalid native CFS identity")
        if cache == FACT_OBSERVED:
            if presence != FACT_OBSERVED or hub != FACT_OBSERVED or not slots:
                raise ValueError("native CFS cache lacks prerequisite evidence")
            _validate_cache_frame(frame, address)
        if phase == CFS_SETTLED and any(x in (FACT_UNKNOWN, FACT_PENDING)
                                        for x in facts):
            raise ValueError("native CFS settled with unfinished stage")
        online[address] = uid
        evidence[address] = DeviceEvidence(*facts, slots, hubs, frame)
    if pos != len(payload) or len(online) != count:
        raise ValueError("invalid native CFS snapshot cardinality")
    if phase == CFS_EXPIRED:
        if online or evidence:
            raise ValueError("expired native CFS contains stale topology")
        return LifecycleResult({}, reservations, (TOPOLOGY_EXPIRED,), {},
                               generation)
    if phase != CFS_SETTLED:
        # Partial identities remain diagnostics only; they cannot authorize
        # a new driver mapping or change a saved identity reservation.
        error = (IDENTITY_CHANGED if phase == CFS_IDENTITY_CHANGED else
                 "native CFS initialization failed; topology not verified")
        return LifecycleResult({}, reservations, (error,), {}, generation)
    for address, uid in online.items():
        reservations = {a: u for a, u in reservations.items()
                        if a == address or u != uid}
        reservations[address] = uid
    return LifecycleResult(online, reservations, (), evidence, generation)


def initialize(client, target, known, policy, metadata, on_verified=None,
               retained_only=False):
    """Run the native lifecycle without sending duplicate wire commands."""
    def progress(_mask, identities, _inventory_generation):
        if on_verified is not None:
            on_verified(identities)

    def perform():
        revision = client._ensure_context()
        status, payload = client._rpc(
            CFS_INIT, encode_init(revision, target, known, policy, metadata,
                                  retained_only),
            CFS_BUDGET, control=True, progress_cb=progress)
        if status == 4 and retained_only:
            # The daemon's prior verified map disagrees with the retained
            # job before a new observation can even be admitted.
            return LifecycleResult({}, dict(known), (IDENTITY_CHANGED,), {}, 0)
        if status != 0:
            raise RuntimeError("native CFS initialization rejected (%d)"
                               % status)
        try:
            return decode_snapshot(payload, known)
        except ValueError as exc:
            client._transport_failure("reader_error", exc)
            raise RuntimeError("invalid native CFS snapshot") from exc
    return client._invoke(perform)

def reclaim(client, lost):
    """Request exact retained-identity recovery; no raw discovery or assign."""
    if not lost:
        return (), ()
    lost = validate_known(lost)
    def perform():
        revision = client._ensure_context()
        payload = struct.pack("<Q", revision)
        for address in range(1, MAX_DEVICES + 1):
            uid = lost.get(address)
            if uid is not None and (len(uid) != UID_BYTES or not any(uid)):
                raise ValueError("invalid lost CFS identity")
            payload += struct.pack("<B12s", uid is not None, uid or b"")
        status, reply = client._rpc(
            CFS_RECLAIM, payload, CFS_BUDGET, control=True)
        if status == 7:
            return (), (LOADER_BLOCKED,)
        if status == IPC_NOT_READY:
            if reply:
                exc = ValueError("expired native CFS reclaim contains evidence")
                client._transport_failure("reader_error", exc)
                raise RuntimeError(str(exc)) from exc
            return (), (TOPOLOGY_EXPIRED,)
        if status == 5:
            # Recovery authority disappeared before the next safe action.
            # The target remains lost; ordinary polling can retry when the
            # printer reaches a legal state again.
            return (), ()
        if status != 0:
            return (), ("native CFS reclaim rejected (%d)" % status,)
        if len(reply) != 1 or reply[0] & ~sum(1 << (a - 1) for a in lost):
            exc = ValueError("invalid native CFS reclaim response")
            client._transport_failure("reader_error", exc)
            raise RuntimeError(str(exc))
        return tuple(a for a in sorted(lost) if reply[0] & (1 << (a - 1))), ()
    return client._invoke(perform)

def revalidate(client, retained):
    """Exact addressed A2 observations after Klipper generation revocation.

    No discovery or assignment, and no adoption of a replacement UID.
    Native peer independently checks the retained identity before restoring
    its address-specific capability.
    """
    retained = validate_known(retained)
    verified, changed, errors = {}, [], []
    for address, expected in sorted(retained.items()):
        try:
            reply = client.cmd_send_data_with_response(
                build_485_body(address, 0xa2), .5)
            if not reply:
                errors.append("CFS %d did not answer identity verification"
                              % address)
                continue
            reply = bytes(reply)
            if (not check_485_frame_crc(reply)[0] or len(reply) != 20
                    or reply[1] != address or reply[3:6] != b"\0\xa2\x01"
                    or reply[6] not in (0, 1) or not any(reply[7:-1])):
                errors.append("CFS %d returned invalid identity evidence"
                              % address)
                continue
            if reply[7:-1] != expected:
                changed.append(address)
            elif reply[6]:
                errors.append("CFS %d is still in loader mode" % address)
            else:
                verified[address] = expected
        except Exception as exc:
            errors.append("CFS %d identity verification failed: %s"
                          % (address, exc))
    return verified, tuple(changed), tuple(errors)

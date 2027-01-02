# SPDX-License-Identifier: GPL-3.0-or-later
"""Native lifecycle client decoder, synthetic IPC payloads only."""
from pathlib import Path
import struct
import sys

import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "klippy"))
from extras import k2_hardware_bus_cfs as cfs
from extras.k2_hardware_bus_codec import build_485_frame

CACHE = build_485_frame(1, 0x02, b"A:busy;B:none;C:unknown")


def device(uid=b"", *, cache=b"", policy=2, presence=2, hub=2):
    if not uid:
        return cfs.DEVICE.pack(0, 0, 0, 0, 0, 0, 0, 0, uid) + b"\0\0"
    state = 2 if cache else 4
    return (cfs.DEVICE.pack(1, policy, presence, hub, state, 3, 0, 0, uid)
            + struct.pack("<H", len(cache)) + cache)


def snapshot(phase=4, count=1, first=None, second=None):
    uid = b"a" * 12
    return (cfs.HEAD.pack(phase, 17, 21, count)
            + (device(uid, cache=CACHE) if first is None else first)
            + (device() if second is None else second)
            + device() + device())


def test_init_payload_and_snapshot():
    known = {2: b"a" * 12, 3: b"c" * 12}
    packet = cfs.encode_init(1, 4, known, True, False)
    assert len(packet) == 63
    assert struct.unpack_from("<QBBB", packet) == (1, 4, 1, 0)
    retained = cfs.encode_init(1, 1, known, True, False, retained_only=True)
    assert struct.unpack_from("<QBBB", retained) == (1, 1, 1, 2)
    result = cfs.decode_snapshot(snapshot(), known)
    assert result.online == {1:b"a"*12}
    assert result.known == {1:b"a"*12, 3:b"c"*12}
    assert result.evidence[1].cache_frame == CACHE
    assert result.evidence[1].policy == cfs.FACT_OBSERVED
    assert result.generation == 21 and not result.errors


def test_failed_snapshot_does_not_publish_partial_topology():
    known = {3:b"c"*12}
    result = cfs.decode_snapshot(snapshot(phase=5), known)
    assert not result.online and not result.evidence
    assert result.known == known and result.errors
    changed = cfs.decode_snapshot(snapshot(phase=6), known)
    assert changed.errors == (cfs.IDENTITY_CHANGED,) and not changed.online


def test_expired_snapshot_and_reclaim_never_publish_topology():
    known = {3:b"c"*12}
    result = cfs.decode_snapshot(snapshot(phase=cfs.CFS_EXPIRED,
                                          count=0, first=device()), known)
    assert not result.online and not result.evidence
    assert result.known == known and result.errors == (cfs.TOPOLOGY_EXPIRED,)
    with unittest.TestCase().assertRaises(ValueError):
        cfs.decode_snapshot(snapshot(phase=cfs.CFS_EXPIRED), known)
    class Client:
        def _invoke(self, fn):
            return fn()
        def _ensure_context(self):
            return 1
        def _rpc(self, kind, payload, budget, **kwargs):
            assert kind == cfs.CFS_RECLAIM and budget == cfs.CFS_BUDGET
            return cfs.IPC_NOT_READY, b""
    assert cfs.reclaim(Client(), known) == ((), (cfs.TOPOLOGY_EXPIRED,))


INVALID_PAYLOADS = [
    b"",
    snapshot()[:-1],
    snapshot() + b"x",
    snapshot(count=2),
    snapshot(first=device(b"a"*12, policy=1)),
    snapshot(count=2, second=device(b"a"*12)),
    snapshot(first=device(b"a"*12, cache=b"raw cache frame")),
    snapshot(first=device(b"a"*12, cache=CACHE[:-1] + bytes([CACHE[-1]^1]))),
    snapshot(first=device(b"a"*12, cache=build_485_frame(2, 0x02, b"A:busy"))),
    snapshot(first=device(b"a"*12, cache=build_485_frame(1, 0x03, b"A:busy"))),
    snapshot(first=device(b"a"*12,
                          cache=build_485_frame(1, 0x02, b"A:busy", 1))),
    snapshot(first=device(b"a"*12, cache=build_485_frame(
        1, 0x02, b"A:busy;A:none"))),
    snapshot(first=device(b"a"*12, cache=build_485_frame(1, 0x02, b"E:none"))),
    snapshot(first=device(b"a"*12, cache=build_485_frame(1, 0x02, b"A:\xff"))),
    snapshot(first=device(b"a"*12, cache=CACHE, presence=4)),
]
def test_invalid_snapshot():
    for payload in INVALID_PAYLOADS:
        with unittest.TestCase().assertRaises(ValueError):
            cfs.decode_snapshot(payload, {})


def test_invalid_persisted_identity():
    for known in ({1:b""}, {2:b"short"}, {3:b"\0"*12},
                  {1:b"a"*12,2:b"a"*12}, {0:b"a"*12},
                  {5:b"a"*12}, {True:b"a"*12}, {1:12},
                  {1:"not bytes"}):
        with unittest.TestCase().assertRaises(ValueError):
            cfs.encode_init(1, 4, known, True, True)


def test_exact_revalidation():
    uid = b"a" * 12
    other = b"b" * 12
    retained = {1:uid, 2:other, 3:b"c"*12, 4:b"d"*12}

    class Client:
        def __init__(self):
            self.calls = []
        def cmd_send_data_with_response(self, body, timeout):
            self.calls.append((body, timeout))
            address = body[0]
            if address == 1:
                return build_485_frame(1, 0xa2, b"\x01\0" + uid)
            if address == 2:
                return build_485_frame(2, 0xa2, b"\x01\0" + uid) # wrong UID
            if address == 3:
                return build_485_frame(3, 0xa2, b"\x01\x01" + retained[3])
            return b"invalid"
    client = Client()
    verified, changed, errors = cfs.revalidate(client, retained)
    assert verified == {1:uid} and changed == (2,) and len(errors) == 2
    assert [body[0] for body, _ in client.calls] == [1,2,3,4]
    assert all(body[3] == 0xa2 and timeout == .5
               for body, timeout in client.calls)


if __name__ == "__main__":
    test_init_payload_and_snapshot()
    test_failed_snapshot_does_not_publish_partial_topology()
    test_expired_snapshot_and_reclaim_never_publish_topology()
    test_invalid_snapshot()
    test_invalid_persisted_identity()
    test_exact_revalidation()
    print("CFS client lifecycle decoder tests passed")

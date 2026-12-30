# CFS address assignment tests; all controller identities are synthetic.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
from extras.box_addr import AutoAddressManager

A = bytes(range(1, 13))
B = bytes(range(13, 25))


def reply(identity):
    return SimpleNamespace(uniid=identity, mode=0)


class CFSAddressTests(unittest.TestCase):
    def test_persisted_identity_recovers_its_preferred_address(self):
        online = {}
        client = mock.Mock()
        client.query.side_effect = lambda address: online.get(address)
        client.discover_round.return_value = [reply(A)]

        def assign(identity, address):
            online[address] = reply(identity)
            return reply(identity)

        client.assign.side_effect = assign
        manager = AutoAddressManager(1, {2: A})
        manager.set_known_addresses({3: A})
        result = manager.enumerate(client)
        self.assertEqual(result.online, {3: A})
        self.assertEqual(result.known, {3: A})
        client.assign.assert_called_once_with(A, 3)

    def test_wrong_identity_after_assignment_is_not_online(self):
        online = {}
        client = mock.Mock()
        client.query.side_effect = lambda address: online.get(address)
        client.discover_round.return_value = [reply(A)]

        def assign(identity, address):
            online[address] = reply(B)
            return reply(identity)

        client.assign.side_effect = assign
        result = AutoAddressManager(1).enumerate(client)
        self.assertEqual(result.online, {})
        self.assertTrue(any('wrong box identity' in item
                            for item in result.errors))

    def test_repeated_discovery_is_bounded_without_reassignment(self):
        online = {}
        client = mock.Mock()
        client.query.side_effect = lambda address: online.get(address)
        client.discover_round.return_value = [reply(A)]

        def assign(identity, address):
            online[address] = reply(identity)
            return reply(identity)

        client.assign.side_effect = assign
        result = AutoAddressManager(4).enumerate(client)
        self.assertEqual(result.online, {1: A})
        self.assertEqual(client.discover_round.call_count, 3)
        client.assign.assert_called_once_with(A, 1)

    def test_discovery_rounds_collect_before_assigning_and_deduplicate(self):
        for count in range(5):
            with self.subTest(count=count):
                online = {}
                ids = [bytes([i]) * 12 for i in range(1, count + 1)]
                client = mock.Mock()
                client.query.side_effect = lambda addr: online.get(addr)
                rounds = [ids[:2], ids[1:3], ids[2:]]
                if count == 4:
                    rounds[0] = ids
                seen_rounds = []

                def collect():
                    self.assertEqual(client.assign.call_count, 0)
                    batch = rounds[len(seen_rounds)]
                    seen_rounds.append(batch)
                    return [reply(uid) for uid in batch]

                def assign(uid, addr):
                    online[addr] = reply(uid)
                    return reply(uid)

                client.discover_round.side_effect = collect
                client.assign.side_effect = assign
                result = AutoAddressManager(4).enumerate(client)
                self.assertEqual(result.online, dict(enumerate(ids, 1)))
                self.assertEqual(result.errors, ())
                self.assertEqual(len(seen_rounds), 1 if count == 4 else 3)
                self.assertEqual(client.assign.call_count, count)

    def test_mixed_preaddressed_units_preserve_address_and_arrival_order(self):
        online = {2: reply(A)}
        C, D = bytes([30]) * 12, bytes([31]) * 12
        client = mock.Mock()
        client.query.side_effect = lambda address: online.get(address)
        client.discover_round.side_effect = [
            [reply(D), reply(B), reply(D)], [reply(C)], []]

        def assign(uid, addr):
            online[addr] = reply(uid)
            return reply(uid)

        client.assign.side_effect = assign
        result = AutoAddressManager(4, {4: B}).enumerate(client)
        self.assertEqual(result.online, {1: D, 2: A, 3: C, 4: B})
        self.assertEqual(result.errors, ())
        self.assertEqual(client.discover_round.call_count, 2)
        self.assertEqual(client.assign.call_args_list,
                         [mock.call(D, 1), mock.call(B, 4), mock.call(C, 3)])

    def test_failed_collection_discards_unassigned_identities(self):
        client = mock.Mock()
        client.query.side_effect = (
            lambda addr: reply(A) if addr == 2 else None)
        client.discover_round.side_effect = [
            [reply(B)], RuntimeError("transport disconnected")]
        result = AutoAddressManager(4).enumerate(client)
        self.assertEqual(result.online, {2: A})
        self.assertTrue(any("transport disconnected" in error
                            for error in result.errors))
        self.assertEqual(client.discover_round.call_count, 2)
        client.assign.assert_not_called()

    def test_assignment_timeout_stops_without_reassigning(self):
        client = mock.Mock()
        client.query.return_value = None
        client.discover_round.return_value = [reply(A), reply(B)]
        client.assign.return_value = None
        result = AutoAddressManager(4).enumerate(client)
        self.assertEqual(result.online, {})
        self.assertTrue(result.errors)
        client.assign.assert_called_once_with(A, 1)

    def test_reclaim_retains_single_discovery(self):
        client = mock.Mock()
        client.discover.return_value = reply(A)
        client.assign.return_value = reply(A)
        client.query.return_value = reply(A)
        self.assertEqual(AutoAddressManager(4).reclaim(client, {3: A}), (3, []))
        client.discover.assert_called_once_with()
        client.discover_round.assert_not_called()

    def test_already_addressed_identity_is_not_moved_by_discovery(self):
        client = mock.Mock()
        client.query.side_effect = (
            lambda address: reply(A) if address == 1 else None)
        client.discover_round.return_value = [reply(A)]
        result = AutoAddressManager(2).enumerate(client)
        self.assertEqual(result.online, {1: A})
        client.assign.assert_not_called()
        self.assertTrue(any('already online' in item for item in result.errors))

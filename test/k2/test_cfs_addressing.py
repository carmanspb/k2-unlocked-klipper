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
        client.discover.side_effect = [reply(A), None]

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

    def test_startup_discovery_requests_bounded_retry_until_capacity(self):
        for count in (0, 1, 2, 3, 4):
            with self.subTest(count=count):
                online = {}
                identities = [bytes([index]) * 12
                              for index in range(1, count + 1)]
                client = mock.Mock()
                client.query.side_effect = lambda address: online.get(address)
                client.discover.side_effect = (
                    [reply(uid) for uid in identities] + [None])

                def assign(identity, address):
                    online[address] = reply(identity)
                    return reply(identity)

                client.assign.side_effect = assign
                verified = []
                result = AutoAddressManager(4).enumerate(
                    client, on_verified=verified.append)
                self.assertEqual(result.online, dict(enumerate(identities, 1)))
                self.assertEqual(result.errors, ())
                self.assertEqual(verified, list(range(1, count + 1)))
                expected = count if count == 4 else count + 1
                self.assertEqual(client.discover.call_args_list,
                                 [mock.call(attempts=2)] * expected)

    def test_known_lost_unit_reclaim_retains_single_discovery(self):
        manager = AutoAddressManager(4)
        client = mock.Mock()
        client.discover.side_effect = [None, reply(B), reply(A)]
        client.assign.return_value = reply(A)
        client.query.return_value = reply(A)
        self.assertEqual(manager.reclaim(client, {3: A}), (None, []))
        address, errors = manager.reclaim(client, {3: A})
        self.assertIsNone(address)
        self.assertTrue(errors)
        self.assertEqual(manager.reclaim(client, {3: A}), (3, []))
        self.assertEqual(client.discover.call_args_list, [mock.call()] * 3)
        client.assign.assert_called_once_with(A, 3)

    def test_assignment_timeout_is_not_retried(self):
        client = mock.Mock()
        client.query.return_value = None
        client.discover.return_value = reply(A)
        client.assign.return_value = None
        result = AutoAddressManager(4).enumerate(client)
        self.assertEqual(result.online, {})
        self.assertTrue(any("no valid response" in item
                            for item in result.errors))
        client.assign.assert_called_once_with(A, 1)
        client.discover.assert_called_once_with(attempts=2)

    def test_wrong_identity_after_assignment_is_not_online(self):
        online = {}
        client = mock.Mock()
        client.query.side_effect = lambda address: online.get(address)
        client.discover.return_value = reply(A)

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
        client.discover.return_value = reply(A)

        def assign(identity, address):
            online[address] = reply(identity)
            return reply(identity)

        client.assign.side_effect = assign
        result = AutoAddressManager(4).enumerate(client)
        self.assertEqual(result.online, {1: A})
        self.assertEqual(client.discover.call_count, 2)
        client.assign.assert_called_once_with(A, 1)

    def test_already_addressed_identity_is_not_moved_by_discovery(self):
        client = mock.Mock()
        client.query.side_effect = (
            lambda address: reply(A) if address == 1 else None)
        client.discover.return_value = reply(A)
        result = AutoAddressManager(2).enumerate(client)
        self.assertEqual(result.online, {1: A})
        client.assign.assert_not_called()
        self.assertTrue(any('already online' in item for item in result.errors))

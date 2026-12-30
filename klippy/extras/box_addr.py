# Copyright (C) 2026  36573259+Jacob10383@users.noreply.github.com
# Ported from Jacob10383/kalico at
# ae3c05e7449bfa6343ae26e9a7fe59dafed14350, klippy/extras/box_addr.py.
# Modified for K2 Unlocked Klipper on 2026-11-27.
# Source for these modifications:
# https://github.com/carmanspb/k2-unlocked-klipper
# This file may be distributed under the terms of the GNU GPLv3 license.
"""CFS discovery and stable, capacity-aware address assignment."""

import logging
from dataclasses import dataclass

ADDRESS_WEDGE_WARNING = (
    "If a CFS shows ID '0' after address assignment, it is wedged and requires"
    " a power cycle."
)
MAX_ADDRESSES = 4
LOADER_TO_APP_SETTLE = 2.0
STARTUP_DISCOVERY_ROUNDS = 3


def _klog(msg, *args, level=logging.info):
    level("box_addr: " + msg, *args)


@dataclass(frozen=True)
class AutoAddressResult:
    """Reachable and persisted identities plus nonfatal enumeration errors."""

    online: dict
    known: dict
    errors: tuple


class AutoAddressManager:
    """Discover boxes while treating offline identities as soft reservations."""

    def __init__(self, target_count, known_ids=None):
        self.target_count = target_count
        self.set_known_addresses(known_ids or {})

    def set_known_addresses(self, known_ids):
        self._known_input = dict(known_ids)

    def enumerate(self, client, pause=None, on_verified=None):
        """Find boxes without deriving topology from the requested count."""
        errors = []
        known = dict(self._known_input)
        _klog(
            "enumeration start target=%d known=%s",
            self.target_count,
            {address: uniid.hex() for address, uniid in sorted(known.items())},
            level=logging.info,
        )
        for uniid, addresses in self._known_addresses_by_id(known).items():
            if len(addresses) > 1:
                errors.append(
                    "box %s has multiple persisted addresses: %s"
                    % (uniid.hex(), ",".join(str(item) for item in addresses))
                )
        online = {}
        occupied = set()

        for address in range(1, MAX_ADDRESSES + 1):
            if len(online) >= self.target_count:
                break
            reply = self._call(
                errors, "query address %d" % address, client.query, address
            )
            if reply is None:
                _klog(
                    "A2 query address=%d response=none",
                    address,
                    level=logging.info,
                )
                continue
            uniid = reply.uniid
            _klog(
                "A2 query address=%d uid=%s",
                address,
                uniid.hex(),
                level=logging.info,
            )
            if reply.mode:
                _klog(
                    "A2 address=%d uid=%s is in loader mode; starting app",
                    address,
                    uniid.hex(),
                    level=logging.info,
                )
                self._remember(known, address, uniid)
                self._call(
                    errors,
                    "start app for box %s" % uniid.hex(),
                    client.start_app,
                )
                if pause is not None:
                    pause(LOADER_TO_APP_SETTLE)
                reply = self._call(
                    errors,
                    "verify app address %d" % address,
                    client.query,
                    address,
                )
                if reply is None:
                    continue
                if reply.uniid != uniid:
                    errors.append(
                        "address %d verification returned the wrong box"
                        " identity" % address
                    )
                    continue
                if reply.mode:
                    errors.append(
                        "address %d remained in loader mode" % address
                    )
                    continue
            occupied.add(address)
            self._remember(known, address, uniid)
            online[address] = uniid
            if on_verified is not None:
                on_verified(address)

        # Like the stock discovery phase, collect all unaddressed identities
        # across bounded rounds before assigning any of them. Repeated
        # responses to successive broadcasts are normal.
        discovered = {}
        capacity = self.target_count - len(online)
        for _ in range(STARTUP_DISCOVERY_ROUNDS):
            if len(discovered) >= capacity:
                break
            replies = self._call(errors, "discover", client.discover_round)
            if replies is None:
                # A failed collection phase cannot authorize assigning
                # identities observed before the failure.
                discovered.clear()
                break
            for reply in replies:
                uniid = reply.uniid
                if uniid in online.values():
                    error = "discover returned an already online box %s" % (
                        uniid.hex())
                    if error not in errors:
                        errors.append(error)
                    continue
                if uniid not in discovered:
                    _klog("A1 discovered uid=%s", uniid.hex(),
                          level=logging.info)
                    discovered[uniid] = reply
        if len(discovered) > capacity:
            errors.append("more CFS identities than available addresses")

        for uniid, reply in list(discovered.items())[:capacity]:
            preferred = sorted(
                address
                for address, saved in known.items()
                if saved == uniid and address not in occupied
            )
            target = (
                preferred[0]
                if preferred
                else self._first_free_address(occupied)
            )
            if target is None:
                errors.append("all four CFS addresses are online")
                break

            _klog(
                "A0 assign uid=%s address=%d source=%s",
                uniid.hex(),
                target,
                "persisted" if preferred else "first-free",
                level=logging.info,
            )
            if not self._assign(client, errors, reply, target, pause):
                break

            _klog(
                "A0 verified uid=%s address=%d",
                uniid.hex(),
                target,
                level=logging.info,
            )
            self._remember(known, target, uniid)
            online[target] = uniid
            if on_verified is not None:
                on_verified(target)
            occupied.add(target)

        result = AutoAddressResult(
            online=dict(sorted(online.items())),
            known=dict(sorted(known.items())),
            errors=tuple(errors),
        )
        _klog(
            "enumeration complete online=%s known=%s errors=%s",
            {address: uniid.hex() for address, uniid in result.online.items()},
            {address: uniid.hex() for address, uniid in result.known.items()},
            list(result.errors) or "none",
            level=logging.info,
        )
        return result

    def reclaim(self, client, lost, pause=None):
        """Give a box that lost power since enumeration its address back.

        lost maps each offline address to the UniID it had. A power-cycled
        CFS comes back without an address and answers discovery. Only a box
        in lost gets an address, and only its own; any other box is left for
        the next enumeration. Returns the reclaimed address or None, and the
        errors met on the way.
        """
        errors = []
        reply = self._call(errors, "discover", client.discover)
        if reply is None:
            return None, errors
        uniid = reply.uniid
        address = next(
            (
                address
                for address, saved in sorted(lost.items())
                if saved == uniid
            ),
            None,
        )
        if address is None:
            errors.append(
                "box %s answered discovery but was not online at startup"
                % uniid.hex()
            )
            return None, errors
        if not self._assign(client, errors, reply, address, pause):
            return None, errors
        _klog("reclaimed uid=%s address=%d", uniid.hex(), address)
        return address, errors

    def _assign(self, client, errors, discovered, address, pause):
        """Give a discovered box its address and verify it took.

        A box still in its loader is assigned and started first. Errors go
        to errors; returns whether the box now answers at address.
        """
        uniid = discovered.uniid
        if discovered.mode:
            _klog(
                "loader mode uid=%s; assign then start app",
                uniid.hex(),
                level=logging.info,
            )
            self._call(
                errors,
                "assign loader box %s to address %d" % (uniid.hex(), address),
                client.assign,
                uniid,
                address,
            )
            self._call(
                errors, "start app for box %s" % uniid.hex(), client.start_app
            )
            if pause is not None:
                pause(LOADER_TO_APP_SETTLE)
        assigned = self._call(
            errors,
            "assign box %s to address %d" % (uniid.hex(), address),
            client.assign,
            uniid,
            address,
        )
        if assigned is None:
            errors.append(
                "assign address %d returned no valid response" % address
            )
            errors.append(ADDRESS_WEDGE_WARNING)
            return False
        verified = self._call(
            errors, "verify address %d" % address, client.query, address
        )
        if verified is None:
            errors.append("address %d verification gave no response" % address)
        elif verified.uniid != uniid:
            errors.append(
                "address %d verification returned the wrong box identity"
                % address
            )
        elif verified.mode:
            errors.append(
                "address %d verification returned loader mode" % address
            )
        else:
            return True
        return False

    @staticmethod
    def _known_addresses_by_id(known):
        result = {}
        for address, uniid in known.items():
            result.setdefault(uniid, []).append(address)
        return result

    @staticmethod
    def _remember(known, address, uniid):
        for previous, saved in list(known.items()):
            if saved == uniid and previous != address:
                del known[previous]
        known[address] = uniid

    @staticmethod
    def _first_free_address(occupied):
        for address in range(1, MAX_ADDRESSES + 1):
            if address not in occupied:
                return address
        return None

    @staticmethod
    def _call(errors, label, method, *args):
        try:
            return method(*args)
        except Exception as exc:
            errors.append("%s failed: %s" % (label, exc))
            return None

# Copyright (C) 2026  36573259+Jacob10383@users.noreply.github.com
# Ported from Jacob10383/kalico at
# ae3c05e7449bfa6343ae26e9a7fe59dafed14350, klippy/extras/box.py.
# Modified for K2 Unlocked Klipper on 2026-12-05.
# Source for these modifications:
# https://github.com/carmanspb/k2-unlocked-klipper
# This file may be distributed under the terms of the GNU GPLv3 license.
"""Klipper integration for CFS boxes, filament state, and nozzle operations.

``Box`` owns discovery, coherent live state, persistence, RFID metadata, and
the public G-code surface, with sequencing through ``BoxChangeEngine``.
"""

import json
import logging
import math
import os
import random
import threading
import greenlet
import urllib.request
from contextlib import contextmanager
from dataclasses import dataclass, replace

from extras import box_protocol, k2_hardware_bus_cfs
from extras.serial_485 import BusDeferred, BusReadAmbiguous, BusReadFenced
from extras.box_protocol import BoxError
from extras.box_addr import (
    ADDRESS_WEDGE_WARNING,
    MAX_ADDRESSES,
)
from extras.box_change import (
    FILAMENT_AREA,
    UNLOAD_ESTIMATE_CAP,
    UNLOAD_ESTIMATE_RATE,
    BoxChangeEngine,
)
from extras.box_gcode import STOCK_CFS_ERROR, read_metadata
from extras.box_api import APIError, CFSAPI
from extras.filament_catalog import FilamentCatalog
from extras.motion_limits import saved_motion, set_service_motion

SLOTS_PER_BOX = box_protocol.SLOTS_PER_BOX
EXTERNAL_PROFILE_KEY = "external"
# printer.box contract: docs/K2-adaptation/cfs.md (published as
# docs/box-status-api.md in the firmware repo). API_VERSION changes only on a
# break clients must handle; API_REVISION on every additive schema change.
API_VERSION = 1
API_REVISION = 7
# A BOX_PRINT_MAP map is dropped if no print file loads within this time.
NEXT_PRINT_MAP_TIMEOUT = 600.0
SAFE_WIDGET_COMMANDS = frozenset((
    "_BOX_SLOT_SET",
    "_BOX_SLOT_CLEAR",
    "_BOX_MATERIAL_SET",
    "_BOX_SET_RUNOUT_SWAP",
    "_BOX_SET_UNLOAD_AFTER_PRINT",
    "_BOX_SET_RFID_INSERT_READING",
    "_BOX_SET_RFID_STARTUP_READING",
))

DEFAULT_MATERIALS = {
    "ABS": {"target_temp": 245},
    "ASA": {"target_temp": 245},
    "PLA": {"target_temp": 220},
    "PETG": {"target_temp": 245},
}

ACTIVE_POLL = 1.0
IDLE_POLL = 5.0
PRESENCE_POLL = 1.0
TOPOLOGY_POLL = 15.0
RFID_REFRESH = 30.0
ERROR_BACKOFF = 10.0
# Consecutive missed state reads before a CFS reports offline; one dropped
# RS-485 frame must not flicker a box offline or hide its slots.
OFFLINE_POLLS = 3
# How often a box that was online at startup and lost power is looked for.
# Each try is one discovery broadcast, up to a second of bus time when
# nothing answers.
RECONNECT_INTERVAL = 15.0
# Host-side fault for filament that snapped between a slot and the hub. It
# has no CFS status code.
SNAPPED_STATUS = "FILAMENT_SNAPPED"
# Host-side fault for filament at more than one hub lane. The loaded slot is
# unknown until it clears, so loads and unloads are refused.
PATH_CONFLICT_STATUS = "PATH_CONFLICT"
PATH_CONFLICT_TITLE = "Filament in more than one hub lane"
# A CFS reply the poll could not use, though the box answered.
_DRAINING = object()
STATE_TIMEOUT = 5.0
# Read attempts when a newer snapshot supersedes the sampled state.
STATE_READ_ATTEMPTS = 3
STATE_POLL = 0.1
STATE_EVENT_DRAIN = 4
LOAD_TIMEOUT = 45.0
STAGE5_POLL = 0.1
PATH_RETRACT_TIMEOUT = 45.0
BUFFER_RETRACT_TIMEOUT = 7.0

UNLOAD_RETRACT_MM = 25.0
UNLOAD_CLEAR_MIN_MM = 50.0
UNLOAD_RETRY_MM = 25.0
UNLOAD_RETRIES = 3
ENCODER_CLEAR_MM = 20.0

# The CFS refills the buffer in ~25-30mm chunks, so any single refill moves
# the encoder past this and proves filament is flowing.
CLOG_ENCODER_RESET_MM = 18.0

# A spool that runs out leaves a tail between the CFS and the printhead. Its
# end has left the CFS, so only the extruder can move it. The saved setting
# names its slot until the printhead sensor clears.
TAIL_SETTING = "tail"
# The CFS stops a feed at 3000 mm, so no load path or tail is longer.
TAIL_MAX_MM = 3000.0
# What each CFS fed on its recent clean loads, in mm: the length of its load
# path. A full unload that pulls back much less left filament in the tube.
PATH_SETTING = "path_lengths"
PATH_SAMPLES = 5
PATH_MIN_SAMPLES = 3
PATH_MIN_MM = 300.0
PATH_SHORT_MM = 300.0

CFS_COMMAND_FATAL_STATUSES = frozenset((
    box_protocol.STATUS_STAGE0_SENSOR_TIMEOUT,
    box_protocol.STATUS_SLOT_EMPTY,
    box_protocol.STATUS_STAGE0_ODOMETER_TIMEOUT,
    box_protocol.STATUS_FEED_TIMEOUT,
    box_protocol.STATUS_OVERTRAVEL,
    box_protocol.STATUS_ODOMETER_STALLED,
    box_protocol.STATUS_BUFFER_FILL_TIMEOUT,
    box_protocol.STATUS_BUFFER_NOT_FULL,
    box_protocol.STATUS_UNLOAD_BUFFER_TIMEOUT,
    box_protocol.STATUS_UNLOAD_HUB_PE_TIMEOUT,
    box_protocol.STATUS_UNLOAD_NO_FILAMENT,
    box_protocol.STATUS_UNLOAD_INLET_CLEAR,
    box_protocol.STATUS_UNLOAD_ALL_EMPTY,
    box_protocol.STATUS_UNLOAD_MOTOR_BLOCKED,
    box_protocol.STATUS_UNLOAD_ODOMETER_TIMEOUT,
    box_protocol.STATUS_BUFFER_REFILL_STALLED,
    box_protocol.STATUS_BUFFER_REFILL_NO_MOTION,
))
# Not user problems: logged, never shown as a fault.
CFS_LOG_ONLY_STATUSES = frozenset((
    box_protocol.STATUS_BUSY,
    box_protocol.STATUS_STAGE7_NO_MOTION,
))
# An unused box's status is not announced again sooner than this, so an
# error that returns after each clear cannot flood the console.
ADVISORY_REPEAT = 60.0
# One corrupted frame is noise; repeated ones point at the cable.
CRC_FAULT_COUNT = 3
CRC_FAULT_WINDOW = 60.0

CLEAN_LIMIT_VELOCITY = 800
CLEAN_LIMIT_ACCEL = 5000
CLEAN_MINIMUM_CRUISE_RATIO = 0.5
CLEAN_LIMIT_SCV = 5
CLEAN_SERPENTINE_Y_STEP = 2.0
CLEAN_SCRAPER_PASSES = 3
CLEAN_SHAKE_ROUND_TRIPS = 5
CLEAN_SHAKE_WIDTH = 7.0
CLEAN_SHAKE_VELOCITY = 400.0
# Toolhead moves between the wastebin visits of a filament retry.
DEFAULT_FILAMENT_RETRY_MOVES = "Y350, X300, Y50, X50"

SNAP_RETRACT_MM = 1.2
SNAP_WIPE_FAN_SPEED = 30.0 / 255.0

CUT_SAFE_Z = 2.0
CUT_LIMIT_VELOCITY = 800
CUT_LIMIT_CRUISE = 1.0 / 3.0
CUT_LIMIT_SCV = 10
CUT_RETURN_WAIT = 3.0
CUT_RETRY_SETTLE = 0.15
CUT_POST_RETRACT_MM = 3.0

SPOOLMAN_PROXY_URL = "http://127.0.0.1:7125/server/spoolman/proxy"
SPOOLMAN_TIMEOUT = 2.0
SPOOLMAN_MAX_BYTES = 8 * 1024 * 1024


def _klog(msg, *args, level=logging.info):
    level("box: " + msg, *args)


class _VirtualSDGCodeObserver:
    def __init__(self, delegate, owner):
        self.delegate = delegate
        self.owner = owner
        self.enabled = True

    def __getattr__(self, name):
        return getattr(self.delegate, name)

    def run_script(self, script):
        result = self.delegate.run_script(script)
        if self.enabled:
            try:
                self.owner._observe_sd_line(script)
            except Exception:
                self.enabled = False
                _klog(
                    "runout feature observer disabled", level=logging.exception
                )
        return result


def _parse_retry_moves(text, error):
    """Parse comma-separated XY moves such as "Y350, X300 Y50"."""
    moves = []
    for item in str(text).split(","):
        move = {}
        try:
            words = item.upper().split()
            if not words:
                raise ValueError(item)
            for word in words:
                axis, value = word[0].lower(), float(word[1:])
                if (
                    axis not in "xy"
                    or axis in move
                    or not math.isfinite(value)
                ):
                    raise ValueError(item)
                move[axis] = value
        except ValueError:
            raise error(
                "Invalid filament_retry_moves entry %r" % (item.strip(),)
            )
        moves.append(move)
    return tuple(moves)


def _spool_id_from_reserve(value):
    value = str(value or "").strip()
    # Some stock spools have 1 in this field, so it can't be used as a spool
    # ID.
    return int(value) if value.isdigit() and int(value) > 1 else None


def _fetch_spoolman_spool(spool_id):
    body = json.dumps({
        "request_method": "GET",
        "path": "/v1/spool/%d" % spool_id,
        "use_v2_response": True,
    }).encode()
    request = urllib.request.Request(
        SPOOLMAN_PROXY_URL,
        data=body,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(request, timeout=SPOOLMAN_TIMEOUT) as response:
        raw = response.read(SPOOLMAN_MAX_BYTES + 1)
    if len(raw) > SPOOLMAN_MAX_BYTES:
        return None
    result = json.loads(raw.decode()).get("result", {})
    spool = result.get("response") if result.get("error") is None else None
    if not isinstance(spool, dict) or spool.get("archived"):
        return None
    try:
        return spool if int(spool["id"]) == spool_id else None
    except (KeyError, TypeError, ValueError):
        return None


def _join_and(items):
    """'1', '1 and 2', '1, 2 and 3'."""
    if len(items) < 2:
        return "".join(items)
    return "%s and %s" % (", ".join(items[:-1]), items[-1])


class StaleBoxRead(BoxError):
    pass


class NewerBoxState(StaleBoxRead):
    """Only a newer snapshot superseded this read; read again."""


@dataclass(frozen=True)
class BoxSnapshot:
    data_ready: bool = False
    status_code: object = None
    state_code: object = None
    temp_c: object = None
    humidity_pct: object = None
    loaded_slot: object = None
    loaded_mask: int = 0
    slot_mask: int = 0
    tracking: bool = False
    filament_detected: object = None
    filament_sensor_error: object = None
    path_box: object = None
    encoder_mm: object = None
    encoder_request_time: object = None
    encoder_reply_time: object = None
    buffer_status: object = None
    buffer_state: object = None
    # Legacy top-level status: the feeding box, else the lowest responding.
    # Only the legacy fields (docs/K2-adaptation/cfs.md) use these, temp_c,
    # humidity_pct, and the relay fallback beyond the buffer.
    relay_status_code: object = None
    relay_state_code: object = None
    # Why the loaded path is unknown (filament at more than one hub lane), or
    # None. Operations refuse while it is set.
    conflict: object = None


@dataclass(frozen=True)
class TrackingOwner:
    address: int
    slot: int
    epoch: int


def box_profile_key(uniid, local_slot):
    """Persisted profile key: the CFS's 12-byte UniID plus its local slot."""
    return "%s:%d" % (bytes(uniid).hex(), local_slot)


class BoxStore:
    """Small atomic JSON store for profiles, settings, and runtime identity."""

    def __init__(self, path, catalog=None):
        self.path = path
        self.catalog = catalog if catalog is not None else FilamentCatalog()
        self.defaults = self.catalog.family_defaults() or DEFAULT_MATERIALS
        self.data = self._load()

    def _load(self):
        if not os.path.exists(self.path):
            return {
                "materials": {
                    name: dict(value)
                    for name, value in self.defaults.items()
                },
                "slots": {},
                "rfid_mappings": {},
                "rfid_percentages": {},
                "runtime": {},
                "addresses": {},
            }
        try:
            with open(self.path, "r") as stream:
                data = json.load(stream)
        except (OSError, json.JSONDecodeError) as exc:
            raise BoxError("Unable to read %s: %s" % (self.path, exc))
        if not isinstance(data, dict):
            raise BoxError("%s must contain a JSON object" % self.path)
        sections = {
            name: data.get(name, {})
            for name in (
                "materials",
                "slots",
                "rfid_mappings",
                "rfid_percentages",
                "runtime",
                "addresses",
            )
        }
        for name, value in sections.items():
            if not isinstance(value, dict):
                raise BoxError("%s.%s must be an object" % (self.path, name))
        sections["materials"] = self._materials(
            data.get("materials", self.defaults)
        )
        sections["rfid_mappings"] = self._rfid_mappings(
            sections["rfid_mappings"]
        )
        sections["addresses"] = self._addresses(sections["addresses"])
        return sections

    @staticmethod
    def _materials(values):
        result = {}
        for key, value in values.items():
            name = str(key).strip().upper()
            if not name or not isinstance(value, dict):
                raise BoxError("Invalid material entry %r" % key)
            target = value.get("target_temp")
            if target is not None and (
                isinstance(target, bool) or not isinstance(target, int)
            ):
                raise BoxError("Invalid target temperature for %s" % name)
            result[name] = {"target_temp": target}
        return result

    def _rfid_mappings(self, values):
        result = {}
        for key, value in values.items():
            code = self.catalog.normalize_code(key)
            if not code or not isinstance(value, dict):
                raise BoxError("Invalid RFID mapping %r" % key)
            material = str(value.get("material", "")).strip().upper()
            if not material:
                raise BoxError("RFID mapping %s has no material" % code)
            target = value.get("target_temp")
            if target is not None and (
                isinstance(target, bool) or not isinstance(target, int)
            ):
                raise BoxError("Invalid target temperature for RFID %s" % code)
            result[code] = {
                "material": material,
                "brand": str(value.get("brand", "")).strip(),
                "name": str(value.get("name", "")).strip(),
                "target_temp": target,
            }
        return result

    @staticmethod
    def _addresses(values):
        result = {}
        for key, value in values.items():
            try:
                address = int(key)
                uid = bytes.fromhex(value)
            except (TypeError, ValueError):
                raise BoxError("Invalid box address entry %r" % key)
            if not 1 <= address <= 4 or len(uid) != 12 or not any(uid):
                raise BoxError("Invalid box identity at address %s" % key)
            if str(address) in result or uid.hex() in result.values():
                raise BoxError("Duplicate box address or identity at %s" % key)
            result[str(address)] = uid.hex()
        return result

    def save(self):
        directory = os.path.dirname(self.path)
        if directory:
            os.makedirs(directory, exist_ok=True)
        temporary = self.path + ".tmp"
        with open(temporary, "w") as stream:
            json.dump(self.data, stream, indent=2, sort_keys=True)
            stream.write("\n")
        os.replace(temporary, self.path)

    @property
    def materials(self):
        return {
            name: dict(value) for name, value in self.data["materials"].items()
        }

    def set_material(self, name, target):
        key = str(name).strip().upper()
        if not key:
            raise ValueError("material is required")
        previous = self.data["materials"]
        updated = dict(previous)
        updated[key] = {"target_temp": int(target)}
        self.data["materials"] = updated
        try:
            self.save()
        except OSError:
            self.data["materials"] = previous
            raise
        return key

    def profile(self, key):
        value = self.data["slots"].get(str(key))
        if not isinstance(value, dict):
            value = {}
        return {
            "material": str(value.get("material", "")).strip().upper(),
            "color": str(value.get("color", "")).strip().upper(),
            "brand": str(value.get("brand", "")).strip(),
            "name": str(value.get("name", "")).strip(),
            "spoolman_id": value.get("spoolman_id"),
            "target_temp": (
                value["target_temp"]
                if type(value.get("target_temp")) is int
                and 170 <= value["target_temp"] <= 350
                else None
            ),
            "rfid_reserve": (
                str(value.get("rfid_reserve", ""))
                .strip()
                .strip("\x00")
                .strip()
            ),
            **({"rfid_identified": True}
               if value.get("rfid_identified") is True else {}),
        }

    def set_profile(self, key, profile):
        clean = {
            "material": str(profile.get("material", "")).strip().upper(),
            "color": str(profile.get("color", "")).strip().upper(),
            "brand": str(profile.get("brand", "")).strip(),
            "name": str(profile.get("name", "")).strip(),
            "spoolman_id": profile.get("spoolman_id"),
        }
        if profile.get("target_temp") is not None:
            clean["target_temp"] = profile["target_temp"]
        reserve = (
            str(profile.get("rfid_reserve", "")).strip().strip("\x00").strip()
        )
        if reserve:
            clean["rfid_reserve"] = reserve
        if profile.get("rfid_identified") is True:
            clean["rfid_identified"] = True
        # Stage all changes so failed persistence leaves readers unchanged.
        slots = {
            key: dict(value) if isinstance(value, dict) else value
            for key, value in self.data["slots"].items()
        }
        unlinked = []
        if clean["spoolman_id"] is not None:
            for other, value in slots.items():
                if (
                    other != str(key)
                    and isinstance(value, dict)
                    and value.get("spoolman_id") == clean["spoolman_id"]
                ):
                    value["spoolman_id"] = None
                    unlinked.append(other)
        slots[str(key)] = clean
        previous = self.data["slots"]
        self.data["slots"] = slots
        try:
            self.save()
        except Exception:
            self.data["slots"] = previous
            raise
        return unlinked

    def clear_profile(self, key):
        if self.data["slots"].pop(str(key), None) is not None:
            self.save()

    def migrate_slot_profiles(self, identities):
        """Move legacy global-slot keys onto the CFS identity at that address.

        A legacy key whose address has no identity is left untouched; a later
        enumeration that identifies the address migrates it. A legacy key
        whose identity profile already exists is stale: it is logged and
        dropped so it cannot resurface on another box later.
        """
        slots = self.data["slots"]
        moved = {}
        for key in list(slots):
            if not key.isdigit() or int(key) >= MAX_ADDRESSES * SLOTS_PER_BOX:
                continue
            address, local = divmod(int(key), SLOTS_PER_BOX)
            uniid = identities.get(address + 1)
            if uniid is None:
                continue
            target = box_profile_key(uniid, local)
            if target in slots:
                _klog(
                    "dropped stale legacy profile %s=%s; %s already exists",
                    key,
                    slots.pop(key),
                    target,
                    level=logging.warning,
                )
            else:
                slots[target] = slots.pop(key)
            moved[key] = target
        if moved:
            self.save()
            _klog("migrated slot profiles %s", moved)

    def setting(self, name, default=None):
        return self.data["runtime"].get(name, default)

    def set_setting(self, name, value):
        self.data["runtime"][name] = value
        self.save()

    def clear_settings(self, *names):
        changed = False
        for name in names:
            changed |= self.data["runtime"].pop(name, None) is not None
        if changed:
            self.save()

    def rfid_percentage(self, key):
        value = self.data["rfid_percentages"].get(key)
        return value if type(value) is int and 0 <= value <= 100 else None

    def set_rfid_percentage(self, key, value):
        previous = self.data["rfid_percentages"]
        if previous.get(key) == value:
            return
        updated = dict(previous)
        if value is None:
            updated.pop(key, None)
        else:
            updated[key] = value
        self.data["rfid_percentages"] = updated
        try:
            self.save()
        except OSError:
            self.data["rfid_percentages"] = previous
            raise

    def rfid_mapping(self, code):
        normalized = self.catalog.normalize_code(code)
        value = self.data["rfid_mappings"].get(normalized)
        return None if value is None else dict(value)

    def set_rfid_mapping(self, code, value):
        normalized = self.catalog.normalize_code(code)
        if not normalized:
            raise ValueError("RFID code is required")
        clean = self._rfid_mappings({normalized: value})
        previous = self.data["rfid_mappings"]
        updated = dict(previous)
        updated[normalized] = clean[normalized]
        self.data["rfid_mappings"] = updated
        previous_materials = self.data["materials"]
        material = clean[normalized]["material"]
        target = clean[normalized]["target_temp"]
        if target is not None and material not in previous_materials:
            materials = dict(previous_materials)
            materials[material] = {"target_temp": target}
            self.data["materials"] = materials
        try:
            self.save()
        except OSError:
            self.data["rfid_mappings"] = previous
            self.data["materials"] = previous_materials
            raise
        return normalized

    def delete_rfid_mapping(self, code):
        normalized = self.catalog.normalize_code(code)
        if not normalized:
            raise ValueError("RFID code is required")
        previous = self.data["rfid_mappings"]
        if normalized in previous:
            updated = dict(previous)
            del updated[normalized]
            self.data["rfid_mappings"] = updated
            try:
                self.save()
            except OSError:
                self.data["rfid_mappings"] = previous
                raise
        return normalized

    @property
    def known_addresses(self):
        return {
            int(address): bytes.fromhex(uid)
            for address, uid in self.data["addresses"].items()
        }

    def set_known_addresses(self, mapping):
        try:
            valid = k2_hardware_bus_cfs.validate_known(mapping)
        except ValueError as exc:
            raise BoxError(str(exc))
        value = {str(address): uid.hex() for address, uid in valid.items()}
        if value != self.data["addresses"]:
            self.data["addresses"] = value
            self.save()


class Box:

    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.pause_resume = self.printer.load_object(config, "pause_resume")
        self.service_zone = self.printer.load_object(
            config, "extended_zone_transform")
        self.box_count = config.getint(
            "box_count", MAX_ADDRESSES, minval=1, maxval=MAX_ADDRESSES
        )
        config_dir = os.path.dirname(
            os.path.abspath(self.printer.get_start_args()["config_file"])
        )
        catalog = FilamentCatalog()
        self.printer.add_object("filament_catalog", catalog)
        self.store = BoxStore(
            os.path.expanduser(
                config.get(
                    "state_path", os.path.join(config_dir, "filament_box.json")
                )
            ),
            catalog,
        )

        # Positions are kept to 3 decimals. Service moves land within 1e-9
        # of their target, well inside the 1e-6 "already at the wastebin"
        # test.
        self.wastebin_x = round(config.getfloat("wastebin_pos_x", 133.0), 3)
        self.wastebin_y = round(config.getfloat("wastebin_pos_y", 378.0), 3)
        # Staging point for the climb to the wastebin row; must sit right of
        # and in front of the bin so the flap is only ever struck in -X.
        self.wastebin_approach_x = round(
            config.getfloat("wastebin_approach_x", 160.0), 3
        )
        self.wastebin_approach_y = round(
            config.getfloat("wastebin_approach_y", 350.0), 3
        )
        if (
            self.wastebin_approach_x <= self.wastebin_x
            or self.wastebin_approach_y >= self.wastebin_y
        ):
            raise config.error(
                "wastebin_approach_x must be greater than wastebin_pos_x and "
                "wastebin_approach_y less than wastebin_pos_y"
            )
        # The serpentine pad wipe ends on the wastebin row. A brush row
        # selects the Creality Print circular wipe with separate chute passes.
        self.clean_pad_left_x = config.getfloat("clean_pad_left_x", 154.0)
        self.clean_pad_right_x = config.getfloat("clean_pad_right_x", 166.0)
        self.clean_pad_front_y = config.getfloat("clean_pad_front_y", 367.0)
        self.clean_brush_y = config.getfloat(
            "clean_brush_y", None, below=self.wastebin_y
        )
        self.clean_chute_right_x = config.getfloat(
            "clean_chute_right_x", self.clean_pad_left_x, above=self.wastebin_x
        )
        self.clean_chute_left_x = config.getfloat(
            "clean_chute_left_x", self.wastebin_x,
            minval=self.wastebin_x, below=self.clean_chute_right_x,
        )
        self.clean_shake = config.getboolean("clean_shake", False)
        self.service_park_lift = config.getfloat(
            "service_park_lift", 5., above=0.)
        self.service_park_z_speed = config.getfloat(
            "service_park_z_speed", 300., above=0.)
        self.manual_purge_max_length = config.getfloat(
            "manual_purge_max_length", 100., above=0.)
        self.pause_retract_length = config.getfloat(
            "pause_retract_length", 2., minval=0., maxval=5.)
        self.pause_retract_speed = config.getfloat(
            "pause_retract_speed", 360., above=0.)
        self.pause_resume_prime_length = config.getfloat(
            "pause_resume_prime_length", 2.5, minval=0., maxval=5.)
        self.pause_standby_temperature = config.getfloat(
            "pause_standby_temperature", 140., minval=0.)
        self.intermediate_release_dwell_ms = config.getint(
            "intermediate_release_dwell_ms", None, minval=0
        )
        self.scrub_between_purge_chunks = config.getboolean(
            "scrub_between_purge_chunks", True
        )
        self.clean_pad_passes = config.getint("clean_pad_passes", 1, minval=1)
        for legacy_name in (
            "clean_left_pos_x",
            "clean_right_pos_x",
            "clean_right_pos_y",
            "clean_pad_back_y",
        ):
            config.get(legacy_name, None)
        if (
            self.clean_pad_left_x >= self.clean_pad_right_x
            or self.clean_pad_front_y >= self.wastebin_y
        ):
            raise config.error("Invalid clean pad boundaries")
        self.filament_retry_moves = _parse_retry_moves(
            config.get("filament_retry_moves", DEFAULT_FILAMENT_RETRY_MOVES),
            config.error,
        )
        self.travel_velocity = config.getfloat(
            "travel_velocity", 18000.0, above=0.0
        )
        self.z_velocity = config.getfloat("z_velocity", 600.0, above=0.0)
        self.clean_velocity = config.getfloat(
            "clean_velocity", 12000.0, above=0.0
        )
        self.snap_fan_speed = config.getfloat(
            "snap_fan_speed", 1.0, minval=0.0, maxval=1.0
        )
        self.snap_fan_dwell_ms = config.getint(
            "snap_fan_dwell_ms", 5000, minval=0
        )
        self.pre_cut_x = config.getfloat("pre_cut_pos_x", 10.0)
        self.cut_x = config.getfloat("cut_pos_x", None)
        self.cut_y = config.getfloat("cut_pos_y", 200.0)
        self.cut_velocity = config.getfloat("cut_velocity", 30000.0, above=0.0)
        self.cut_accel = config.getfloat("cut_accel", 7500.0, above=0.0)
        self.retract_velocity = config.getfloat(
            "retract_velocity", 3000.0, above=0.0
        )
        self.external_feed_velocity = config.getfloat(
            "external_feed_velocity", 600.0, above=0.0
        )
        self.pre_cut_cal_x = config.getfloat("pre_cut_cal_pos_x", -5.0)
        self.cut_check_max_x = config.getfloat("check_cut_pos_x_max", -5.5)
        self.cut_check_min_x = config.getfloat("check_cut_pos_x_min", -9.5)
        self.clog_detection = config.getboolean("clog_detection", False)
        # Below one refill chunk, normal buffer draw would read as a clog.
        self.clog_extruder_length = config.getfloat(
            "clog_extruder_length", 80.0, minval=30.0
        )

        self.serial = None
        self._native_wire_scopes = {}
        self._blocked_reclaim = None
        self._connection_generation = 0
        self.drivers = {}
        self.box_ids = {}  # address -> UniID of each box online at enumeration
        self.address_errors = ()
        self._discovering = set()
        self._startup_pending = False
        self._startup_error = None
        self._stable_since = None
        self.drivers_ready = False
        self.snapshot = BoxSnapshot(loaded_slot=None)
        self.operation_depth = 0
        self.tracking_epoch = 0
        self.tracking_owner = None
        self.path_owner = None
        self.tail_baseline = None
        self.tail_travel = None  # extruder mm since the tail's spool ran out
        self._clear_runout_state()
        self._runout_print_source = None
        self.runout_defer_distance = config.getfloat(
            "runout_defer_distance", 0., minval=0.)
        if not math.isfinite(self.runout_defer_distance):
            raise config.error("runout_defer_distance must be finite")
        self.runout_defer_active = False
        self._deferred_runout_handler = None
        self._deferred_runout_origin = None
        self.runout_defer_timer = self.reactor.register_timer(
            self._poll_deferred_runout)
        self._sensor_runout_taken = False
        self._sensor_runout_cfs = False
        self.runout_feature = None
        self._runout_observer_helper = None
        self.fault_generation = 0
        self.last_fatal_reason = None
        self.fault_episodes = {}
        # address -> (episode, message): replaces STATUS_TEXT's message for
        # as long as that episode object lasts.
        self.fault_messages = {}
        self.advised = {}  # address -> (status, time) reported as unused
        self.snapped = None  # loaded slot whose filament snapped in the box
        self.last_reconnect = 0.0
        self.reconnect_noted = set()  # errors already reported once
        self.offline_handled = set()  # boxes whose outage paused a print
        # (print start time,) of the print the current conflict paused.
        self.conflict_paused = None
        self.crc_errors = {}
        self.crc_warned = set()
        self.rfid_percent = {}
        self.rfid_identified = set()
        self.unknown_rfid = {}
        self.rfid_presence = {}
        # Presence polls and queued insertion events can report the same
        # spool. Remember the insertion independently of RFID read state.
        self.rfid_insertions = set()
        self.rfid_pending = set()
        self.rfid_busy = set()
        # A manual refill profile owns this physical insertion until removal.
        self.rfid_manual_refill = set()
        self.rfid_forced = ()
        self.rfid_snapshot = {}
        self.rfid_seen_invalid = set()
        self.box_replies = None  # until the first poll; then address -> reply
        self.box_last = {}
        self.box_misses = {}
        self._state_fenced = set()
        self._state_deferred = set()
        self._state_verified_at = {}
        self._state_defer_since = {}
        self._active_poll_since = 0.0
        self._presence_fenced = set()
        self._rfid_cache_fenced = set()
        self._rfid_remaining_fenced = set()
        # Filament at more than one hub lane: (addresses, message) or None.
        self.path_conflict = None
        # Failing poll steps: key -> the error last logged for it.
        self.contained_errors = {}
        self.last_status = None
        self.last_rfid_refresh = 0.0
        self.last_topology_refresh = 0.0
        self.next_idle_snapshot = 0.0
        self.spoolman_generation = 0
        self.spoolman_tokens = {}
        self.spoolman_unresolved = set()
        self.clog_event_count = 0
        self.clog_baseline = None
        self.last_clog = {"extruder_mm": None, "encoder_mm": None}

        pins = self.printer.lookup_object("pins")
        pins.allow_multi_use_pin("nozzle_mcu:PB9")
        buttons = self.printer.load_object(config, "buttons")
        self.cut_sensor_state = False
        buttons.register_buttons(
            ["!nozzle_mcu:PB9"], self._cut_sensor_callback
        )

        self.change_engine = BoxChangeEngine(self, config)

        self.poll_timer = self.reactor.register_timer(self._poll)
        self.enumeration_started = False
        self.klippy_ready = False
        self.registered_tools = set()
        self.print_info = None
        self.next_print_map = None
        # END_PRINT retains nozzle heat only for a verified CFS path.
        # The completion event hands ownership to the unload callback.
        self.finish_unload_job = None
        self.finish_unload_ready = False
        self._register_commands()
        self.has_stock_cfs_macro = any(
            section.get_name().upper() == "GCODE_MACRO M8200"
            for section in config.get_prefix_sections("gcode_macro "))
        if not self.has_stock_cfs_macro:
            self.gcode.register_command(
                "M8200", self.cmd_unsupported_stock_cfs,
                desc="Report unsupported stock Creality CFS choreography",
            )
        self.printer.register_event_handler(
            "serial_485:ready", self._serial_ready
        )
        self.printer.register_event_handler("klippy:ready", self._klippy_ready)
        self.printer.register_event_handler(
            "klippy:disconnect", self._disconnect
        )
        self.printer.register_event_handler(
            "serial_485:disconnect", self._transport_disconnect)
        self.printer.register_event_handler(
            "klippy:shutdown", self._disconnect
        )
        self.printer.register_event_handler(
            "filament:runout", self._handle_filament_runout
        )
        self.printer.register_event_handler(
            "external_rfid_reader:record", self._external_rfid_record
        )
        for event in (
            "print_stats:complete_printing",
            "print_stats:error_printing",
            "print_stats:cancelled_printing",
            "print_stats:reset",
            "virtual_sdcard:load_file",
            "virtual_sdcard:reset_file",
        ):
            self.printer.register_event_handler(
                event, self.change_engine.reset_print_recovery
            )
            self.printer.register_event_handler(
                event, self._reset_runout_defer
            )
        self.printer.register_event_handler(
            "virtual_sdcard:before_start", self.require_cfs_ready
        )
        self.printer.register_event_handler(
            "virtual_sdcard:preflight", self.change_engine.wait_for_filament
        )
        # After reset_print_recovery, which clears the previous job's map.
        self.printer.register_event_handler(
            "virtual_sdcard:load_file", self._apply_next_print_map
        )
        self.printer.register_event_handler(
            "print_stats:complete_printing",
            lambda *args: self._report_tail_after_print(True),
        )
        for event in (
            "print_stats:error_printing",
            "print_stats:cancelled_printing",
        ):
            self.printer.register_event_handler(
                event, lambda *args: self._report_tail_after_print(False)
            )

        self.printer.register_event_handler(
            "print_stats:complete_printing", self._schedule_finish_unload
        )
        for event in (
            "print_stats:error_printing", "print_stats:cancelled_printing",
            "print_stats:reset",
        ):
            self.printer.register_event_handler(
                event, self._cancel_finish_unload)

        self.api = CFSAPI(self)

    # ------------------------------------------------------------------
    # Lifecycle and public status
    # ------------------------------------------------------------------

    def _register_commands(self):
        commands = (
            (
                "BOX_PRINT_INFO",
                self.cmd_print_info,
                "Inspect tools used by a print",
            ),
            (
                "BOX_PRINT_START",
                self.cmd_print_start,
                "Start a print with a tool map",
            ),
            (
                "BOX_PRINT_MAP",
                self.cmd_print_map,
                "Set the tool map for the next print start",
            ),
            (
                "BOX_SELECT_SLOT",
                self.cmd_select_slot,
                (
                    "Switch to SLOT (unload, load, purge), whatever the"
                    " print's tool map says"
                ),
            ),
            (
                "BOX_LOAD",
                self.cmd_load,
                (
                    "Feed SLOT to the printhead only; no unload, heating, or"
                    " purge"
                ),
            ),
            (
                "BOX_UNLOAD",
                self.cmd_unload,
                "Fully unload the active filament",
            ),
            ("BOX_CONFIRM_EXTERNAL", self.cmd_confirm_external,
             "Confirm the loaded external filament matches its slot profile"),
            ("BOX_DEBUG", self.cmd_debug, "Show complete box diagnostics"),
            (
                "BOX_BUFFER_RETRACT",
                self.cmd_buffer_retract,
                "Run the CFS buffer retract phase",
            ),
            ("CFS_SELECT_TOOL", self.cmd_cfs_select_tool,
             "Select a print tool with an optional chute-only flush volume"
             " in mm³"),
            ("CFS_PURGE_AT_CHUTE", self.cmd_cfs_purge_at_chute,
             "Purge hot filament and clear waste at the chute"),
            ("CFS_ARM_FINISH_UNLOAD", self.cmd_cfs_arm_finish_unload,
             "Schedule hot CFS unload for the current print completion"),
            ("FILAMENT_RETURN_FROM_PAUSE", self.cmd_filament_return_from_pause,
             "Return above the paused print before lowering to the saved Z"),
            ("CFS_FINISH_PRINT_UNLOAD", self.cmd_cfs_finish_print_unload,
             "Unload CFS filament after a completed print and cool the nozzle"),
            ("CFS_RECORD_PAUSE_RETRACT",
             self.change_engine.record_pause_retract,
             "Record filament retracted by the pause macro"),
            ("CFS_READ_PRINT_SETTINGS", self.change_engine.parse_flush_volumes,
             "Read slicer temperatures, flush volumes, and flow limits"),
            ("BOX_CUT", self.cmd_cut, "Cut the active filament"),
            (
                "NOZZLE_CLEAN",
                self.cmd_nozzle_clean,
                "Clean the nozzle; RETURN=1 comes back afterwards",
            ),
            ("BOX_GO_TO_WASTEBIN", self.cmd_wastebin, "Move to the wastebin"),
            (
                "PARSE_FLUSH_VOLUMES",
                self.change_engine.parse_flush_volumes,
                "Parse slicer flush metadata",
            ),
            ("BOX_RUNOUT_CHECK", self.cmd_runout, "Handle CFS runout"),
            (
                "_BOX_PAUSE_CAPTURE",
                self.change_engine.capture_pause,
                "Capture the temperature to resume this pause at",
            ),
            (
                "_BOX_RESUME_PREPARE",
                self.change_engine.prepare_resume,
                "Recover Box state, then heat and prime at the wastebin",
            ),
            (
                "_BOX_RESUME_COMMIT",
                self.change_engine.complete_pause_resume,
                "Clear completed pause state",
            ),
            ("_BOX_SLOT_SET", self.cmd_slot_set, "Save slot metadata"),
            ("_BOX_SLOT_CLEAR", self.cmd_slot_clear, "Clear slot metadata"),
            (
                "_BOX_MATERIAL_SET",
                self.cmd_material_set,
                "Save material metadata",
            ),
            (
                "_BOX_SET_RUNOUT_SWAP",
                self.cmd_runout_swap,
                "Set automatic runout swapping",
            ),
            (
                "_BOX_SET_UNLOAD_AFTER_PRINT",
                self.cmd_unload_after_print,
                "Set automatic unload after printing",
            ),
            (
                "_BOX_SET_RFID_INSERT_READING",
                self.cmd_rfid_insert,
                "Set RFID insertion reads",
            ),
            (
                "_BOX_SET_RFID_STARTUP_READING",
                self.cmd_rfid_startup,
                "Set RFID startup reads",
            ),
            (
                "_BOX_RFID_MAP_SET",
                self.cmd_rfid_map_set,
                "Save an RFID mapping",
            ),
            (
                "_BOX_RFID_MAP_DELETE",
                self.cmd_rfid_map_delete,
                "Delete an RFID mapping",
            ),
        )
        for name, handler, description in commands:
            if name in SAFE_WIDGET_COMMANDS:
                handler = self._guard_widget_command(name, handler)
            self.gcode.register_command(name, handler, desc=description)

    def _guard_widget_command(self, name, handler):
        def guarded(gcmd):
            try:
                return handler(gcmd)
            except self.gcode.error:
                raise
            except Exception as exc:
                raise gcmd.error(
                    box_protocol.format_failed(name, exc)
                )

        return guarded

    def cmd_runout(self, gcmd):
        self.cancel_runout_defer(rearm_sensor=False)
        try:
            if self.pause_resume.cancel_request_pending:
                return False
            return self.change_engine.runout(gcmd)
        finally:
            self.cancel_runout_defer()

    def _serial_ready(self, *args):
        if self.printer.is_shutdown():
            return
        if self.enumeration_started:
            return
        self.enumeration_started = True
        self._connection_generation += 1
        generation = self._connection_generation
        self.reactor.register_callback(
            lambda eventtime: self._enumerate(eventtime, generation))

    def _enumerate(self, eventtime, generation=None):
        if generation is None:
            generation = self._connection_generation
        if (generation != self._connection_generation
                or self.printer.is_shutdown()):
            return
        stats = self.printer.lookup_object("print_stats", None)
        preserve_topology = self.klippy_ready and (
            self.path_owner is not None
            or self.change_engine.mapping_filename is not None
            or self.change_engine.pending is not None
            or (stats is not None and stats.state in ("printing", "paused"))
        )
        retained_ids = dict(self.box_ids) if preserve_topology else None
        self._invalidate_tracking_session(preserve_path=self.klippy_ready)
        self.serial = self.printer.lookup_object("serial_485 serial485")
        # The daemon owns discovery, address binding and initial evidence.
        # Klipper owns spool/path state and print motion.
        self._discovering = set()
        def on_verified(identities):
            if (not preserve_topology
                    and generation == self._connection_generation
                    and not self.printer.is_shutdown()):
                self._discovering = set(identities)
        try:
            result = self._native_startup(on_verified, retained_ids)
        except Exception as exc:
            if (generation != self._connection_generation
                    or self.printer.is_shutdown()):
                return
            result = k2_hardware_bus_cfs.LifecycleResult(
                {}, dict(self.store.known_addresses),
                ("native CFS initialization: %s" % exc,), {}, 0)

        if (generation != self._connection_generation
                or self.printer.is_shutdown()):
            return
        self.address_errors = tuple(result.errors)
        if ADDRESS_WEDGE_WARNING in self.address_errors:
            self._warn(ADDRESS_WEDGE_WARNING)
        if retained_ids is not None:
            if k2_hardware_bus_cfs.IDENTITY_CHANGED in self.address_errors:
                self.drivers_ready = False
                self.printer.invoke_shutdown(
                    k2_hardware_bus_cfs.IDENTITY_CHANGED)
                return
            for address, uid in retained_ids.items():
                if address in result.online and result.online[address] != uid:
                    self.drivers_ready = False
                    self.printer.invoke_shutdown(
                        "CFS identity changed during an active job")
                    return
        # Legacy profiles belong to the box persisted at that address when they
        # were written; the online box only claims addresses with no record.
        owners = dict(result.online)
        owners.update(self.store.known_addresses)
        self.store.migrate_slot_profiles(owners)
        known = dict(self.store.known_addresses)
        if retained_ids is not None:
            known.update(result.known)
        else:
            known = result.known
        self.store.set_known_addresses(known)
        if retained_ids is not None:
            if set(result.online).difference(retained_ids):
                self._warn(
                    "Ignoring new CFS controllers during the active job; "
                    "reconnect after it ends.")
            self.box_ids = retained_ids
        else:
            self.box_ids = dict(result.online)
        self.drivers = {
            address: box_protocol.BoxDriver(
                self.serial, address, on_bad_crc=self._observe_crc_error
            )
            for address in sorted(self.box_ids)
        }
        self._discovering.clear()
        for address in result.online:
            self.box_misses.pop(address, None)
        self.drivers_ready = False
        self.box_last.clear()
        self._state_verified_at.clear()
        self._state_defer_since.clear()
        self.rfid_presence.clear()
        self.rfid_insertions.clear()
        self.rfid_manual_refill.clear()
        if retained_ids is None:
            self._initialize_rfid(result.evidence)
        else:
            # Preserve actual inlet baseline and profile percentages without
            # triggering a fresh scan or changing policy on an active path.
            self.rfid_identified.clear()
            self.rfid_percent.clear()
            for address, fact in result.evidence.items():
                if (address in self.drivers and
                        fact.presence == k2_hardware_bus_cfs.FACT_OBSERVED):
                    self.rfid_presence[address] = fact.slot_mask
                    self._restore_rfid_percentages(address, fact.slot_mask)
            self.snapshot = replace(
                self.snapshot, slot_mask=self._presence_mask())
        # The runtime poll must re-establish coherent path state before
        # resuming; no startup policy write or forced RFID read on retained
        # jobs.
        if (generation != self._connection_generation
                or self.printer.is_shutdown()):
            return
        self._begin_startup()
        self.drivers_ready = True
        self._register_t_commands()
        self.printer.send_event("box:ready")
        if generation == self._connection_generation:
            self._start_poll_when_ready()

    def _native_startup(self, on_verified, retained_ids=None):
        retained = retained_ids is not None
        known = retained_ids if retained else self.store.known_addresses
        target = max(1, len(known)) if retained else self.box_count
        return k2_hardware_bus_cfs.initialize(
            self.serial, target, known,
            self.rfid_insert_reading_enabled,
            self.rfid_startup_reading_enabled and not retained,
            on_verified=on_verified, retained_only=retained,
        )

    def _native_reclaim(self, lost):
        return k2_hardware_bus_cfs.reclaim(self.serial, lost)

    def _native_revalidate(self, retained):
        return k2_hardware_bus_cfs.revalidate(self.serial, retained)


    def _register_t_commands(self):
        self._register_tools(self.physical_slots + (self.external_slot,))

    def _register_tools(self, tools):
        for tool in tools:
            if tool in self.registered_tools:
                continue
            self.gcode.register_command(
                "T%d" % tool,
                lambda gcmd, tool=tool: self.change_engine.select_tool(
                    gcmd, tool
                ),
                desc="Select tool T%d" % tool,
            )
            self.registered_tools.add(tool)

    def _klippy_ready(self, *args):
        self.klippy_ready = True
        self.reactor.register_callback(self._install_runout_source_observer)
        self._start_poll_when_ready()

    def _start_poll_when_ready(self):
        if (self.klippy_ready and self.drivers_ready
                and not self.printer.is_shutdown()):
            # Schedule a fresh snapshot on the next reactor turn. The
            # startup stability checks still own print admission.
            self.next_idle_snapshot = 0.0
            self.reactor.update_timer(self.poll_timer, self.reactor.NOW)

    def _install_runout_source_observer(self, eventtime):
        helper = getattr(self._filament_sensor(), "runout_helper", None)
        if helper is self._runout_observer_helper:
            return
        self._runout_observer_helper = helper
        original_handler = getattr(helper, "_runout_event_handler", None)
        if original_handler is not None:

            def handler(eventtime, print_started=None):
                # Toolhead inspection still updates the sensor, but only a
                # running job needs an automatic runout action. Resume checks
                # the filament path after a pause; idle_timeout also reports
                # Printing during service motion after cancellation.
                stats = self.printer.lookup_object("print_stats", None)
                if (stats is not None
                        and stats.print_start_time is not None
                        and stats.print_start_time != print_started):
                    # The replacement print may have its own runout armed.
                    return
                if (not self.change_engine._is_print_active()
                        or self.change_engine._is_print_paused()
                        or self.pause_resume.cancel_request_pending):
                    self.cancel_runout_defer()
                    return
                if self._sensor_runout_taken:
                    return
                if (self._sensor_runout_cfs and self.runout_defer_active):
                    try:
                        if self._deferred_runout_origin is None:
                            self._deferred_runout_origin = (
                                self._executed_extrusion(eventtime))
                    except Exception:
                        _klog("runout distance unavailable; using immediate "
                              "recovery", level=logging.exception)
                    else:
                        self._deferred_runout_handler = lambda now: (
                            self._dispatch_cfs_runout(print_started))
                        self.reactor.update_timer(
                            self.runout_defer_timer, self.reactor.NOW)
                        return
                if self._sensor_runout_cfs:
                    return self._dispatch_cfs_runout(print_started)
                return original_handler(eventtime, print_started)

            helper._runout_event_handler = handler
        original_note = getattr(helper, "note_filament_present", None)
        if original_note is not None:

            def note(eventtime, *args, **kwargs):
                was_present = helper.filament_present
                original_note(eventtime, *args, **kwargs)
                if was_present and not helper.filament_present:
                    try:
                        self._printhead_cleared()
                    except Exception:
                        _klog("tail clear failed", level=logging.exception)

            helper.note_filament_present = note
        sd = self.printer.lookup_object("virtual_sdcard", None)
        if sd is None or isinstance(sd.gcode, _VirtualSDGCodeObserver):
            return
        sd.gcode = _VirtualSDGCodeObserver(sd.gcode, self)

    def _handle_filament_runout(self, _eventtime, sensor):
        if sensor != "filament_sensor":
            return
        sd = self.printer.lookup_object("virtual_sdcard", None)
        try:
            pending = self.change_engine.pending
            if pending is not None and pending.runout_recovery:
                return  # Service-motion sensor edges belong to this recovery.
            armed = (
                sd is not None
                and sd.is_active()
                # External runout belongs to the switch's immediate pause.
                # It must never schedule another swap at the next infill.
                and bool(self.drivers)
                and self.last_loaded_slot != self.external_slot
                and self.filament_sensor_enabled()
            )
            self._sensor_runout_taken = False
            self._sensor_runout_cfs = armed
            self.runout_defer_active = armed and self.runout_defer_distance > 0.
            if self.runout_defer_active:
                try:
                    self._deferred_runout_origin = (
                        self._executed_extrusion(_eventtime))
                except Exception:
                    self.runout_defer_active = False
                    _klog("runout distance unavailable; using immediate "
                          "recovery", level=logging.exception)
            _klog(
                "filament sensor runout event; %s",
                "watching for infill" if self.runout_defer_active else
                "immediate CFS recovery" if armed else "infill watch not armed",
            )
        except Exception:
            _klog("runout defer arm failed", level=logging.exception)

    def _observe_sd_line(self, line):
        marker = line.lstrip()
        if marker.upper().startswith(";TYPE:"):
            self.runout_feature = marker.split(":", 1)[1].strip().lower()
        if (self.runout_defer_active
                and not self.pause_resume.cancel_request_pending
                and "infill" in (self.runout_feature or "")):
            _klog(
                "runout defer dispatching BOX_RUNOUT_CHECK at feature=%s",
                self.runout_feature,
            )
            stats = self.printer.lookup_object("print_stats", None)
            if stats is not None:
                self._dispatch_cfs_runout(stats.print_start_time)

    def _dispatch_cfs_runout(self, print_started):
        # Claim before acquiring the G-code mutex (which can yield). The
        # sensor callback, infill observer and distance timer compete for
        # this same event, not three independent recoveries or a stock PAUSE.
        if self._sensor_runout_taken or not self._sensor_runout_cfs:
            return
        self.cancel_runout_defer(rearm_sensor=False)
        stats = self.printer.lookup_object("print_stats", None)
        try:
            with self.gcode.get_mutex():
                if (stats is None or stats.print_start_time != print_started
                        or not self.change_engine._is_print_active()
                        or self.change_engine._is_print_paused()
                        or self.pause_resume.pause_command_sent
                        or self.pause_resume.cancel_request_pending):
                    return
                try:
                    self.gcode.run_script_from_command("BOX_RUNOUT_CHECK")
                except Exception as exc:
                    _klog("CFS runout dispatch failed", level=logging.exception)
                    if (stats.print_start_time == print_started
                            and not self.pause_resume.cancel_request_pending):
                        self._warn("CFS runout recovery failed: %s" % exc)
                        self.pause_print()
        finally:
            # Do not cancel a different print's own sensor event.
            if stats is not None and stats.print_start_time == print_started:
                self.cancel_runout_defer()

    def _executed_extrusion(self, eventtime=None):
        now = self.reactor.monotonic() if eventtime is None else eventtime
        extruder = self.printer.lookup_object("toolhead").get_extruder()
        mcu = self.printer.lookup_object("mcu")
        value = float(extruder.find_past_position(
            mcu.estimated_print_time(now)))
        if not math.isfinite(value):
            raise BoxError("Executed extrusion is unavailable")
        return value

    def _poll_deferred_runout(self, eventtime):
        handler = self._deferred_runout_handler
        if (self.printer.is_shutdown() or not self.runout_defer_active
                or handler is None):
            return self.reactor.NEVER
        try:
            distance = self._executed_extrusion() - self._deferred_runout_origin
        except Exception:
            _klog("runout distance unavailable; dispatching recovery",
                  level=logging.exception)
        else:
            if distance < self.runout_defer_distance:
                return eventtime + 0.1
        self.runout_defer_active = False
        self._deferred_runout_handler = None
        handler(eventtime)
        return self.reactor.NEVER

    def cancel_runout_defer(self, rearm_sensor=True):
        self.reactor.update_timer(self.runout_defer_timer, self.reactor.NEVER)
        self._deferred_runout_handler = None
        self._deferred_runout_origin = None
        self.runout_defer_active = False
        self._sensor_runout_taken = True
        self._sensor_runout_cfs = False
        try:
            helper = self._filament_sensor().runout_helper
            reset_distance = getattr(helper, "reset_runout_distance_info", None)
            if reset_distance is not None:
                reset_distance()
            if rearm_sensor and helper.min_event_systime == self.reactor.NEVER:
                helper.min_event_systime = (
                    self.reactor.monotonic() + helper.event_delay
                )
        except Exception:
            _klog("runout distance cleanup failed", level=logging.exception)

    def _reset_runout_defer(self, *args):
        self._runout_print_source = None
        self._runout_refill = None
        self.cancel_runout_defer()
        self.runout_feature = None

    def _disconnect(self, *args):
        self.klippy_ready = False
        self.change_engine.reset_print_mapping()
        self.discard_next_print_map("Klipper disconnected")
        self._invalidate_transport()
        self._invalidate_tracking_session()

    def _transport_disconnect(self, *args):
        if self.printer.is_shutdown():
            return self._disconnect()
        self._invalidate_transport()
        self._invalidate_tracking_session(preserve_path=True)
        stats = self.printer.lookup_object("print_stats", None)
        if stats is None or stats.state not in ("printing", "paused"):
            return
        engine = self.change_engine
        target = self.path_owner
        if not self.is_valid_slot(target):
            target = engine.active_slot
        engine.block_resume(
            "CFS transport disconnected",
            target=target if self.is_valid_slot(target) else None,
            automatic=self.is_valid_slot(target),
            action="Reconnect the CFS transport, then resume.",
        )
        if stats.state == "printing":
            self.pause_print()

    def _invalidate_transport(self):
        self.cancel_runout_defer()
        self._connection_generation += 1
        self.enumeration_started = False
        self.fault_generation += 1
        self.last_fatal_reason = "CFS transport disconnected"
        self.spoolman_generation += 1
        self.spoolman_tokens.clear()
        self.rfid_insertions.clear()
        self.rfid_manual_refill.clear()
        self.serial = None
        self.rfid_busy.clear()
        self.spoolman_unresolved.clear()
        self.rfid_forced = ()
        # Nothing is polled after this; report no data rather than the last.
        self.drivers_ready = False
        self.snapshot = BoxSnapshot(loaded_slot=None)
        self.box_replies = {}
        self._discovering = set()
        self._startup_error = None
        self.box_last.clear()
        self._state_verified_at.clear()
        self._state_defer_since.clear()
        self.box_misses = {address: OFFLINE_POLLS for address in self.drivers}
        self.snapped = None
        self.path_conflict = None
        self.conflict_paused = None
        self.reactor.update_timer(self.poll_timer, self.reactor.NEVER)
        self.printer.send_event("box:telemetry_disconnected")

    def get_activity(self):
        operation = self.change_engine.running_operation()
        if operation is None:
            return None
        if operation.active is None:
            return {'runout': 'changing_filament',
                    'change': 'changing_filament',
                    'resume': 'resuming_print',
                    'unload': 'unloading_filament'}.get(
                        operation.kind, 'loading_filament')
        step = operation.steps[operation.active]['name']
        if step in ('heat', 'temperature') and operation.kind == 'resume':
            return 'reheating_to_resume'
        return {
            'heat': 'heating_nozzle', 'temperature': 'waiting_for_nozzle',
            'cut': 'cutting_filament', 'unload': 'unloading_filament',
            'pull': 'pulling_filament', 'insert': 'inserting_filament',
            'load': 'loading_filament', 'purge': 'purging_filament',
            'return': 'returning_to_print',
        }.get(step, 'changing_filament')

    def get_status(self, eventtime):
        """printer.box status; documented in docs/K2-adaptation/cfs.md.

        Klipper's status timer serves every object, so this never raises: a
        failure serves the last good status, marked not ready.
        """
        try:
            status = self._status(eventtime)
            inventory = (self._slicer_inventory(status)
                         if status["data_ready"] else {})
        except Exception as exc:
            # Served several times a second: log once until it recovers.
            self._log_contained("status", exc, repeat=False)
            if self.last_status is not None:
                return dict(self.last_status, data_ready=False,
                            external_primed=None,
                            **self._unavailable_status(),
                            slots=[dict(slot, rfid_reading=False,
                                        runout_profile_revision=None,
                                        runout_profile_topology=None)
                                   for slot in self.last_status["slots"]],
                            print_locked_slots=None,
                            paused_profile_editable_slots=[],
                            runout_profile_editable_slots=[],
                            recovery=self.change_engine.recovery_status())
            return self._empty_status()
        self._clear_contained("status")
        self.last_status = status
        return {**status, **inventory}

    @staticmethod
    def _slicer_inventory(status):
        # Orca's generic Moonraker agent reads the stock K2 projection.
        # Native clients still receive the full boxes and slots above.
        slots = {slot["index"]: slot for slot in status["slots"]}
        inventory = {}
        materials = {}
        for unit in status["boxes"]:
            address = unit["address"]
            if not unit["online"] or not 1 <= address <= 4:
                continue
            types, colors = [], []
            for local, index in enumerate(unit["slots"]):
                slot = slots[index]
                material = slot["material"] if slot["present"] else ""
                color = slot["color"].lstrip("#")[-6:] if material else ""
                types.append(material)
                colors.append(color)
                if material:
                    group = materials.setdefault(
                        material, [material, color, [], material])
                    group[2].append("T%d%s" % (address, "ABCD"[local]))
            inventory["T%d" % address] = {
                "state": "connect", "material_type": types,
                "color_value": colors,
            }
        inventory["same_material"] = list(materials.values())
        return inventory

    def _unavailable_status(self):
        if not self.drivers_ready:
            return dict(self._startup_status(), partial_unload_available=False)
        return dict(self._topology_status(), cfs_ready=False,
                    partial_unload_available=False, startup_phase="error",
                    startup_error=self._startup_error or
                        "Unable to read CFS status")

    def _empty_status(self):
        """Every field clients read unconditionally, nothing to show.

        Fluidd reads slots and load_path even when data_ready is false.
        """
        return {
            **self._unavailable_status(),
            "api_version": API_VERSION,
            "api_revision": API_REVISION,
            "print_mapping_version": 1,
            "print_info": None,
            "print_mapping": {
                "filename": None,
                "map": {},
                "active_tool": None,
                "active_slot": None,
            },
            "print_locked_slots": None,
            "paused_profile_editable_slots": [],
            "runout_profile_editable_slots": [],
            "data_ready": False,
            "temp_c": None,
            "humidity_pct": None,
            "status": box_protocol.status_name(None),
            "status_code": None,
            "state": box_protocol.state_name(None),
            "state_code": None,
            "loaded_slot": None,
            "slots": [],
            "boxes": [],
            "materials": {},
            "runout": None,
            "runout_swap_enabled": False,
            "unload_after_print_enabled": False,
            "rfid_insert_reading_enabled": False,
            "rfid_startup_reading_enabled": False,
            "filament_detected": None,
            "external_primed": None,
            "filament_sensor_error": None,
            "load_path": {
                "source_slot": None,
                "box_addr": None,
                "tracking_active": False,
                "encoder": {"position_mm": None, "active": False},
                "buffer": {"state": None, "state_code": None},
                "printhead_sensor": {"detected": None, "error": None},
                "clog_detection": None,
            },
            "recovery": self.change_engine.recovery_status(),
            "operation": None,
            "driver_ready": self.drivers_ready,
        }

    def _status(self, eventtime):
        snap = self.snapshot
        physical = self._slot_statuses(snap)
        refill_editable = self._runout_profile_editable_slots()
        for record in physical:
            if record["index"] in refill_editable:
                profile = self.api._profile(record["index"], refill=True)
                record["runout_profile_revision"] = profile["revision"]
                record["runout_profile_topology"] = profile["topology"]
        slots = physical + [self._external_status(snap)]
        return {
            **self._startup_status(),
            "partial_unload_available": (
                self.api.active is None
                and self.partial_unload_slot() is not None),
            "api_version": API_VERSION,
            "api_revision": API_REVISION,
            # Legacy, frozen at 1: print mapping follows
            # API_VERSION/API_REVISION.
            "print_mapping_version": 1,
            "print_info": self.print_info,
            "print_mapping": self.change_engine.mapping_status(),
            "filament_prompt": self.change_engine.prompt_status(
                snap.filament_detected),
            "print_locked_slots": self._print_locked_slots(),
            "paused_profile_editable_slots": (
                self._paused_profile_editable_slots()),
            "runout_profile_editable_slots": refill_editable,
            "data_ready": snap.data_ready,
            # Legacy, see docs/K2-adaptation/cfs.md: per-box data is in boxes.
            "temp_c": snap.temp_c,
            "humidity_pct": snap.humidity_pct,
            "status": box_protocol.status_name(snap.relay_status_code),
            "status_code": snap.relay_status_code,
            "state": box_protocol.state_name(snap.relay_state_code),
            "state_code": snap.relay_state_code,
            "loaded_slot": snap.loaded_slot,
            "slots": slots,
            "boxes": self._boxes_status(),
            "materials": self.store.materials,
            "runout": self._runout_status(physical, snap),
            "runout_swap_enabled": self.runout_swap_enabled,
            "unload_after_print_enabled": self.unload_after_print_enabled,
            "rfid_insert_reading_enabled": self.rfid_insert_reading_enabled,
            "rfid_startup_reading_enabled": self.rfid_startup_reading_enabled,
            "filament_detected": snap.filament_detected,
            "external_primed": (
                None if self.drivers or not snap.data_ready
                or snap.filament_detected is None
                else snap.filament_detected
                and self.change_engine.external_confirmed
                and not self.hotend_feed_pending(self.external_slot)
            ),
            "filament_sensor_error": snap.filament_sensor_error,
            "load_path": self._load_path_status(snap),
            # RESUME always executes the native recovery guard when
            # data_ready is true. If status is unavailable, keep its
            # existing blocked fallback so recovery cannot be skipped.
            "recovery": self.change_engine.recovery_status(
                suppress_expected_attendance=(
                    snap.data_ready and self.drivers_ready
                    and snap.filament_detected is not None
                    and not snap.filament_sensor_error)),
            "operation": self.change_engine.operation_status(eventtime),
            "driver_ready": self.drivers_ready,
        }

    def _slot_statuses(self, snap):
        return [self._slot_status(slot, snap) for slot in self.physical_slots]

    def _boxes_status(self):
        """Per-CFS readings from the last poll, keyed by RS-485 address."""
        boxes = []
        for address in sorted(self._discovering or self.drivers):
            online = address in self._discovering or self._box_online(address)
            reply = (self.box_last.get(address)
                     if online and address not in self._state_defer_since
                     else None)
            status_code = reply.status if reply else None
            state_code = reply.box_state if reply else None
            boxes.append({
                "address": address,
                "online": online,
                "slots": [
                    self._global_slot(address, local)
                    for local in range(SLOTS_PER_BOX)
                ],
                "temp_c": reply.temp_c if reply else None,
                "humidity_pct": reply.humidity_pct if reply else None,
                "status": box_protocol.status_name(status_code),
                "status_code": status_code,
                "state": box_protocol.state_name(state_code),
                "state_code": state_code,
                "fault": self._fault_status(address),
            })
        return boxes

    def _fault_status(self, address):
        snapped = self.snapped
        if snapped is not None and self._address_slot(snapped)[0] == address:
            title, message = self._snapped_text(snapped)
            return {
                "category": "fatal",
                "status": SNAPPED_STATUS,
                "status_code": None,
                "title": title,
                "message": message,
            }
        conflict = self.path_conflict
        if conflict is not None and address in conflict[0]:
            return {
                "category": "fatal",
                "status": PATH_CONFLICT_STATUS,
                "status_code": None,
                "title": PATH_CONFLICT_TITLE,
                "message": conflict[1],
            }
        episode = self.fault_episodes.get(address)
        if episode is not None:
            status_code, category = episode[0], episode[-1]
        elif len(self._recent_crc_errors(address)) >= CRC_FAULT_COUNT:
            status_code, category = box_protocol.STATUS_BAD_CRC, "advisory"
        else:
            return None
        title, message = box_protocol.status_text(status_code)
        exact = self.fault_messages.get(address)
        if exact is not None and exact[0] is episode and exact[1]:
            message = exact[1]
        return {
            "category": category,
            "status": box_protocol.status_name(status_code),
            "status_code": status_code,
            "title": title,
            "message": message,
        }

    def _box_online(self, address):
        return (
            address in self.drivers
            and address not in self._state_fenced
            and self.box_misses.get(address, 0) < OFFLINE_POLLS
        )

    def _external_status(self, snap):
        return self._slot_status(self.external_slot, snap, external=True)

    def _slot_status(self, slot, snap, external=False):
        profile = self.profile(slot)
        return {
            "index": slot,
            "present": external or bool(snap.slot_mask & (1 << slot)),
            "loaded": (
                snap.loaded_slot == slot
                or (not external and bool(snap.loaded_mask & (1 << slot)))
            ),
            "material": profile["material"],
            "color": profile["color"],
            "brand": profile["brand"],
            "name": profile["name"],
            "spoolman_id": profile["spoolman_id"],
            "rfid_pending": not external and slot in self.rfid_pending,
            "rfid_reading": not external and (
                slot in self.rfid_forced or (
                    slot in self.rfid_busy
                    and self._box_online(self._address_slot(slot)[0])
                )
            ),
            "rfid_percent": None if external else self.rfid_percent.get(slot),
            "rfid_reserve": profile["rfid_reserve"],
            "rfid_identified": (
                profile.get("rfid_identified", False) if external
                else self.rfid_percent.get(slot) is not None
            ),
            "external": external,
            "target_temp": self.slot_target_temp(slot, profile),
        }

    def _load_path_status(self, snap):
        clog = self._clog_status()
        return {
            "source_slot": (
                snap.loaded_slot
                if self.is_valid_slot(snap.loaded_slot)
                else None
            ),
            "box_addr": snap.path_box,
            "tracking_active": snap.tracking,
            "encoder": {
                "position_mm": snap.encoder_mm,
                "active": snap.path_box is not None and snap.tracking,
            },
            "buffer": {
                "state": (
                    box_protocol.buffer_state_name(snap.buffer_state)
                    if snap.buffer_status == box_protocol.STATUS_OK
                    else None
                ),
                # Legacy, see docs/K2-adaptation/cfs.md.
                "state_code": snap.buffer_state,
            },
            "printhead_sensor": {
                "detected": snap.filament_detected,
                "error": snap.filament_sensor_error,
            },
            "clog_detection": clog,
        }

    # ------------------------------------------------------------------
    # Profiles, settings, and public integration seam
    # ------------------------------------------------------------------

    @property
    def physical_slots(self):
        return tuple(
            self._global_slot(address, local)
            for address in sorted(self.drivers)
            for local in range(SLOTS_PER_BOX)
        )

    @property
    def max_physical_slot(self):
        return self.physical_slots[-1] if self.physical_slots else -1

    @property
    def external_slot(self):
        return self.max_physical_slot + 1

    def is_physical_slot(self, slot):
        if not isinstance(slot, int) or slot < 0:
            return False
        address, _local = self._address_slot(slot)
        return address in self.drivers

    def is_valid_slot(self, slot):
        return self.is_physical_slot(slot) or slot == self.external_slot

    def slot_label(self, slot):
        return box_protocol.slot_label(slot, self.external_slot)

    def profile(self, slot):
        return self.store.profile(self._profile_key(slot))

    def set_profile(self, slot, profile):
        unlinked = self.store.set_profile(self._profile_key(slot), profile)
        if not unlinked:
            return
        labels = {
            str(self._profile_key(other)): self.slot_label(other)
            for other in self.physical_slots + (self.external_slot,)
        }
        for key in unlinked:
            self._info(
                self.gcode,
                "Spoolman spool %s unlinked from %s"
                % (
                    profile["spoolman_id"],
                    labels.get(key, "a disconnected CFS"),
                ),
            )

    def clear_profile(self, slot):
        self.store.clear_profile(self._profile_key(slot))

    def _profile_key(self, slot):
        """Profiles follow the CFS, so they are stored by UniID, not address.

        An address with no identified box keeps its legacy global-slot key,
        which migration moves once a box is identified there.
        """
        key = self._runtime_slot_key(slot)
        if key == EXTERNAL_PROFILE_KEY:
            return key
        address, local = self._address_slot(key)
        uniid = self.box_ids.get(address)
        return key if uniid is None else box_profile_key(uniid, local)

    def _runtime_slot_key(self, slot):
        if slot == EXTERNAL_PROFILE_KEY or slot == self.external_slot:
            return EXTERNAL_PROFILE_KEY
        return int(slot)

    def _runtime_slot(self, value):
        return self.external_slot if value == EXTERNAL_PROFILE_KEY else value

    @property
    def last_loaded_slot(self):
        return self._runtime_slot(self.store.setting("last_loaded_slot"))

    @last_loaded_slot.setter
    def last_loaded_slot(self, slot):
        self.store.set_setting(
            "last_loaded_slot", self._runtime_slot_key(slot)
        )

    def filament_identity(self, slot):
        profile = self.profile(slot)
        return profile["material"], profile["color"]

    def hotend_filament(self):
        value = self.store.setting("hotend_filament")
        if not isinstance(value, dict):
            return None
        temperature = value.get("temperature")
        return {
            "slot": self._runtime_slot(value.get("slot")),
            "material": str(value.get("material", "")).strip().upper(),
            "color": str(value.get("color", "")).strip().upper(),
            "temperature": (
                int(temperature) if temperature is not None else None
            ),
        }

    def set_hotend_filament(self, slot, temperature, *, prepared=False):
        material, color = self.filament_identity(slot)
        runtime = self.store.data["runtime"]
        runtime["hotend_filament"] = {
            "slot": self._runtime_slot_key(slot),
            "material": material,
            "color": color,
            "temperature": int(temperature),
        }
        runtime.pop("hotend_feed_pending", None)
        self.store.save()
        if prepared:
            # A successful feed/prime establishes the identity actually in
            # use. Remember only the verified owner in this print, never the
            # incoming profile of a later insertion in that same slot.
            owner = self.tracking_owner
            epoch = self.change_engine._print_epoch()
            self._runout_print_source = (
                (epoch, owner, material, color)
                if (epoch is not None and not self.runout_active
                    and self.is_physical_slot(slot) and owner is not None
                    and owner.slot == slot
                    and self.path_owner == slot)
                else None
            )

    def mark_hotend_feed_pending(self, slot):
        self.store.set_setting(
            "hotend_feed_pending", self._runtime_slot_key(slot)
        )

    def hotend_feed_pending(self, slot):
        return self.store.setting(
            "hotend_feed_pending"
        ) == self._runtime_slot_key(slot)

    def clear_hotend_feed_pending(self, slot=None):
        if slot is None or self.hotend_feed_pending(slot):
            self.store.clear_settings("hotend_feed_pending")

    @property
    def runout_swap_enabled(self):
        return bool(self.store.setting("runout_swap_enabled", True))

    @property
    def unload_after_print_enabled(self):
        return bool(self.store.setting("unload_after_print_enabled", False))

    @property
    def rfid_insert_reading_enabled(self):
        return bool(self.store.setting("rfid_insert_reading_enabled", False))

    @property
    def rfid_startup_reading_enabled(self):
        return bool(self.store.setting("rfid_startup_reading_enabled", False))

    def slot_target_temp(self, slot, profile=None):
        profile = self.profile(slot) if profile is None else profile
        if profile.get("target_temp") is not None:
            return profile["target_temp"]
        value = self.store.data["materials"].get(profile["material"])
        return value.get("target_temp") if value else None

    def activate_spool(self, slot):
        spoolman_id = self.profile(slot)["spoolman_id"]
        if spoolman_id is not None:
            self._set_active_spool(int(spoolman_id))

    def clear_active_spool(self, slot):
        if (
            self.is_valid_slot(slot)
            and self.profile(slot)["spoolman_id"] is not None
        ):
            self._set_active_spool(None)

    def _set_active_spool(self, spool_id):
        try:
            webhooks = self.printer.lookup_object("webhooks", None)
            if webhooks is not None:
                webhooks.call_remote_method(
                    "spoolman_set_active_spool", spool_id=spool_id
                )
        except Exception:
            _klog("active Spoolman update failed", level=logging.exception)

    def get_filament_sensor_state(self):
        try:
            status = self._filament_sensor().get_status(
                self.reactor.monotonic()
            )
            return bool(status["filament_detected"]), None
        except Exception as exc:
            return None, str(exc)

    def _filament_sensor(self):
        return self.printer.lookup_object(
            "filament_switch_sensor filament_sensor", None
        )

    def filament_detected(self):
        detected, error = self.get_filament_sensor_state()
        if error:
            raise BoxError(
                "Printhead filament sensor is unavailable: %s" % error
            )
        return detected

    def filament_sensor_enabled(self):
        return bool(self._filament_sensor().runout_helper.sensor_enabled)

    def enable_filament_sensor(self):
        self.gcode.run_script_from_command(
            "SET_FILAMENT_SENSOR SENSOR=filament_sensor ENABLE=1"
        )

    def disable_filament_sensor(self):
        self.gcode.run_script_from_command(
            "SET_FILAMENT_SENSOR SENSOR=filament_sensor ENABLE=0"
        )

    @contextmanager
    def printhead_sensor_off(self, after="on"):
        """The printhead sensor off while filament moves, so no move reads
        as a runout. Afterwards it is on ("on"), as the moves left it
        ("leave"), or as it was ("restore"); after a failure, always as it
        was."""
        previous = self.filament_sensor_enabled()
        self.disable_filament_sensor()

        def restore():
            if previous:
                self.enable_filament_sensor()
            else:
                self.disable_filament_sensor()

        try:
            yield
        except BaseException:
            restore()
            raise
        if after == "on":
            self.enable_filament_sensor()
        elif after == "restore":
            restore()

    def get_cut_calibration_config(self):
        return {
            "pre_cut_pos_x": self.pre_cut_x,
            "cut_pos_x": self.cut_x,
            "cut_pos_y": self.cut_y,
            "pre_cut_cal_pos_x": self.pre_cut_cal_x,
            "check_cut_pos_x_max": self.cut_check_max_x,
            "check_cut_pos_x_min": self.cut_check_min_x,
        }

    def set_cut_position(self, value):
        self.cut_x = float(value)

    def get_cut_sensor_state(self):
        return bool(self.cut_sensor_state)

    def _runout_status(self, physical_slots, snap):
        source = self.runout_origin if self.runout_active else snap.loaded_slot
        if not self.is_physical_slot(source):
            return None
        profile = next(
            (item for item in physical_slots if item["index"] == source), None
        )
        if profile is None:
            return None
        material, color = profile["material"], profile["color"]
        if self.change_engine._is_print_active():
            # Candidates are live profiles; the consumed source belongs to
            # the verified print path, even if its inlet has been refilled.
            saved = self._runout_print_source
            material, color = "", ""
            if saved is not None:
                epoch = self.change_engine._print_epoch()
                saved_epoch, owner, old_material, old_color = saved
                owns_path = (
                    self.runout_key == (owner.address, owner.epoch)
                    if self.runout_active else self.tracking_owner == owner
                )
                if (epoch == saved_epoch and owner.slot == source
                        and owns_path):
                    material, color = old_material, old_color
        chain = []
        if material and color:
            chain = [
                item["index"]
                for item in physical_slots
                if item["index"] != source
                and item["present"]
                and item["material"] == material
                and item["color"] == color
            ]
        return {
            "loaded_slot": source,
            "chain": chain,
            "leftover_mm": self.tail_remaining(),
        }

    def runout_recovery(self):
        snap = self.read_live_state()
        owner = self.tracking_owner
        if (
            snap.status_code == box_protocol.STATUS_RUNOUT
            and owner is not None
            and snap.path_box == owner.address
        ):
            self.runout_active = True
            self.runout_origin = owner.slot
            self.runout_key = (owner.address, owner.epoch)
        physical = self._slot_statuses(snap)
        runout = self._runout_status(physical, snap)
        if not self.runout_active:
            return {
                "recoverable": False,
                "reason": "Filament ran out at the printhead",
                "loaded_slot": snap.loaded_slot,
                "target_slot": None,
            }
        if not runout:
            return {
                "recoverable": False,
                "reason": "Filament ran out at the printhead",
                "loaded_slot": snap.loaded_slot,
                "target_slot": None,
            }
        if not runout["chain"]:
            return {
                "recoverable": False,
                "reason": (
                    "%s ran out and no other slot has the same filament"
                    % self.slot_label(runout["loaded_slot"])
                ),
                "loaded_slot": runout["loaded_slot"],
                "target_slot": None,
            }
        target = runout["chain"][0]
        replacement = next(item for item in physical if item["index"] == target)
        return {
            "recoverable": True,
            "reason": "matching replacement slot found",
            "loaded_slot": runout["loaded_slot"],
            "target_slot": target,
            "replacement_identity": (
                replacement["material"], replacement["color"]),
        }

    def _clog_status(self):
        if self.clog_baseline is None:
            extruder_delta = encoder_delta = None
        else:
            extruder_delta = (
                self.clog_baseline.get("last_extruder", 0.0)
                - self.clog_baseline["extruder"]
            )
            encoder_delta = abs(
                self.clog_baseline.get("last_encoder", 0.0)
                - self.clog_baseline["encoder"]
            )
        triggered = (
            extruder_delta is not None
            and extruder_delta > self.clog_extruder_length
            and encoder_delta <= CLOG_ENCODER_RESET_MM
        )
        if not self.clog_detection or self.runout_active:
            state = "disabled"
        elif not self.snapshot.tracking:
            state = "inactive"
        else:
            state = "triggered" if triggered else "active"
        return {
            "state": state,
            "enabled": self.clog_detection,
            "baseline_ready": self.clog_baseline is not None,
            "extruder_delta_mm": extruder_delta,
            "encoder_delta_mm": encoder_delta,
            "extruder_threshold_mm": self.clog_extruder_length,
            "encoder_reset_mm": CLOG_ENCODER_RESET_MM,
            "triggered": triggered,
            "event_count": self.clog_event_count,
            "last_event": dict(self.last_clog),
        }

    # ------------------------------------------------------------------
    # G-code command wrappers
    # ------------------------------------------------------------------

    def _print_idle(self, gcmd):
        if (
            self.change_engine._is_print_active()
            or self.change_engine._is_print_paused()
        ):
            raise gcmd.error("Finish or cancel the current print first")
        if self.operation_depth:
            raise gcmd.error(
                "Wait for the filament operation to finish."
            )
        return self.printer.lookup_object("virtual_sdcard")

    def _print_path(self, gcmd, sd):
        # Match SDCARD_PRINT_FILE, which accepts a leading slash.
        filename = gcmd.get("FILENAME")
        if filename.startswith("/"):
            filename = filename[1:]
        root = os.path.realpath(sd.sdcard_dirname)
        path = os.path.realpath(os.path.join(root, filename))
        if (
            not filename
            or os.path.isabs(filename)
            or os.path.commonpath((root, path)) != root
            or not filename.lower().endswith((".gcode", ".gco", ".g"))
        ):
            raise gcmd.error(
                "Select a text G-code file inside Virtual SD"
            )
        return filename, path

    def _inspect_print(self, gcmd, sd):
        filename, path = self._print_path(gcmd, sd)
        try:
            metadata = read_metadata(path)
        except OSError as exc:
            raise gcmd.error("Unable to inspect print: %s" % exc)
        if metadata["stock_cfs_commands"] and not self.has_stock_cfs_macro:
            raise gcmd.error(STOCK_CFS_ERROR)
        self.print_info = {"filename": filename, "tools": metadata["tools"]}
        return self.print_info

    def cmd_print_info(self, gcmd):
        self._inspect_print(gcmd, self._print_idle(gcmd))

    def _parse_print_map(self, gcmd):
        try:
            mapping = {}
            for entry in gcmd.get("MAP", "").split(","):
                if not entry.strip():
                    continue
                tool, slot = entry.split(":")
                tool, slot = int(tool), int(slot)
                if tool in mapping or not 0 <= tool <= 255 or slot < 0:
                    raise ValueError()
                mapping[tool] = slot
        except ValueError:
            raise gcmd.error(
                "MAP must contain unique tool:slot pairs, e.g. 2:0,3:1"
            )
        return mapping

    def _used_tools(self, error, tools):
        if not tools:
            raise error(
                "No filament usage metadata; start this file normally"
            )
        return {item["tool"] for item in tools}

    def _check_map_tools(self, error, used, mapping):
        if set(mapping) != used:
            raise error(
                "Map every tool used by this file: %s"
                % ", ".join("T%d" % tool for tool in sorted(used))
            )

    def _begin_startup(self):
        self._startup_pending = bool(self.drivers)
        self._unsettled_since = None
        self._stable_since = None
        self._startup_error = None
        if self.address_errors:
            self._startup_error = (
                "CFS discovery failed: %s. Check connections and restart "
                "Klipper." % self.address_errors[0]
            )

    def _startup_observation(self, snap):
        """Return a stable path signature, or a reason to keep polling."""
        signature = []
        for address in sorted(self.drivers):
            reply = self.box_replies.get(address)
            if not self._box_online(address):
                return None, "CFS unit %d is offline" % address
            if reply is None or reply.box_state is None:
                return None, None
            if reply.status != box_protocol.STATUS_OK or (
                    reply.box_state == box_protocol.BOX_STATE_ERROR):
                return None, "CFS unit %d: %s" % (
                    address, box_protocol.status_name(reply.status))
            if reply.box_state not in (box_protocol.BOX_STATE_IDLE,
                                       box_protocol.BOX_STATE_PRINT):
                return None, None
            signature.append((address, reply.box_state, reply.downstream_mask))
        if not snap.data_ready or snap.conflict:
            return None, snap.filament_sensor_error
        return (snap.slot_mask, tuple(signature)), None

    def _observe_startup(self, snap):
        if not self._startup_pending or self.address_errors:
            return
        signature, self._startup_error = self._startup_observation(snap)
        now = self.reactor.monotonic()
        if signature is None:
            self._stable_since = None
            # Concurrent startup preloads can light several hub sensors.
            # Block admission immediately, but don't tell the user to pull
            # filament during a transient conflict.
            if self._unsettled_since is None:
                self._unsettled_since = now
            if (not self._startup_error
                    and now - self._unsettled_since >= TOPOLOGY_POLL):
                self._startup_error = snap.conflict or (
                    "CFS is still busy. Check the units and filament paths.")
            return
        self._unsettled_since = None
        # A six-byte IDLE reply may precede automatic spool preload by
        # one idle poll. Confirm the same paths over two full intervals.
        previous = self._stable_since
        if (previous is None or previous[0] != signature
                or now - previous[2] >= 2 * IDLE_POLL):
            # Never count a stalled poll as confirmation.
            self._stable_since = (signature, now, now)
        elif now - previous[1] >= 2 * IDLE_POLL:
            self._startup_pending = False
        else:
            self._stable_since = (signature, previous[1], now)

    def _topology_status(self):
        # Native settled inventory/facts do not establish completion of
        # stock automatic preload or safe ownership of the shared path.
        if not self.drivers_ready:
            phase = "discovering"
        elif k2_hardware_bus_cfs.TOPOLOGY_EXPIRED in self.address_errors:
            phase = "expired"
        elif self.address_errors:
            phase = "error"
        else:
            phase = "ready"
        return dict(topology_ready=phase == "ready", topology_phase=phase)

    def _startup_status(self):
        if not self.drivers_ready:
            phase = "discovering"
        elif self._startup_error:
            phase = "error"
        elif self._startup_pending:
            phase = "initializing"
        else:
            phase = "ready"
        return dict(self._topology_status(), cfs_ready=phase == "ready",
                    startup_phase=phase, startup_error=self._startup_error)

    def startup_blocker(self):
        if not self._startup_status()["cfs_ready"]:
            return self._startup_error or "CFS is initializing. Please wait."
        return None

    def _partial_unload_path(self, snap, slot, cleared=False):
        """One verified lane, not at the printhead, with no other busy unit."""
        if (not self.drivers_ready or self.address_errors or not snap.data_ready
                or snap.conflict or not self.is_physical_slot(slot)
                or snap.loaded_slot != slot or snap.loaded_mask != 1 << slot
                or snap.filament_detected is not False or snap.tracking
                or self.tracking_owner is not None
                or not snap.slot_mask & (1 << slot)
                or snap.buffer_status != box_protocol.STATUS_OK
                or snap.buffer_state not in (0, 1, 2)):
            return False
        address, local = self._address_slot(slot)
        for unit in self.drivers:
            if not self._box_online(unit) or unit not in self.box_ids:
                return False
            reply = self.box_replies.get(unit)
            if reply is None:
                return False
            expected = (box_protocol.STATUS_OK, box_protocol.BOX_STATE_IDLE)
            mask = 0
            if unit == address:
                mask = 1 << local
                if not cleared:
                    expected = (box_protocol.STATUS_OVERTRAVEL,
                                box_protocol.BOX_STATE_ERROR)
            if ((reply.status, reply.box_state) != expected
                    or reply.downstream_mask != mask):
                return False
        return True

    def partial_unload_slot(self):
        """Advertise only the normal Unload for a recoverable startup fault."""
        engine = self.change_engine
        stats = self.printer.lookup_object("print_stats", None)
        if (not self._startup_pending or not self._startup_error
                or stats is None or self.printer.is_shutdown()
                or self.operation_depth
                or engine.running_operation() is not None
                or engine.filament_prompt_open or engine.pending
                or engine.resume_recovery or engine._is_print_active()
                or engine._is_print_paused()
                or self.pause_resume.cancel_request_pending):
            return None
        slot = self.snapshot.loaded_slot
        if self._partial_unload_path(self.snapshot, slot):
            return slot
        return None

    def _verify_partial_unload(self, slot, generation, cleared=False):
        # Presence can be cached between polls; ask the actual inlet first.
        driver, address, _local = self._driver_for_slot(slot)
        self._require_reply(self._query_presence(address, driver),
                            "recovery inlet query")
        snap = self.read_live_state(include_topology=False)
        self.check_operation_abort(generation)
        # The coherent status read includes RS-485 round trips. Confirm the
        # raw printhead switch again after them, just before acting.
        detected, sensor_error = self.get_filament_sensor_state()
        self.check_operation_abort(generation)
        if (not self._partial_unload_path(snap, slot, cleared=cleared)
                or sensor_error or detected is not False):
            raise BoxError("CFS partial path changed. Check the filament "
                           "and try again.")
        return snap

    def require_cfs_ready(self):
        reason = self.startup_blocker()
        if reason:
            raise self.gcode.error(reason)

    def _check_print_targets(self, error, mapping):
        self.require_cfs_ready()
        try:
            live = self.read_live_state()
        except Exception as exc:
            raise error("Unable to read CFS state: %s" % exc)
        for slot in mapping.values():
            if not self.is_valid_slot(slot) or (
                self.is_physical_slot(slot)
                and not self._box_online(self._address_slot(slot)[0])
            ):
                raise error("%s is offline" % self.slot_label(slot))
            if self.is_physical_slot(slot) and not live.slot_mask & (
                1 << slot
            ):
                raise error(
                    "%s has no filament" % self.slot_label(slot)
                )

    def cmd_print_start(self, gcmd):
        if self.pause_resume.cancel_request_pending:
            raise gcmd.error("Wait for print cancellation to finish")
        self.require_cfs_ready()
        sd = self._print_idle(gcmd)
        # A map from BOX_PRINT_MAP that no print used yet is replaced, not
        # merged. Reject a busy printer before changing the staged map.
        self.discard_next_print_map("cleared by BOX_PRINT_START")
        calibrate = sd.requested_calibration(gcmd)
        info = self._inspect_print(gcmd, sd)
        used = self._used_tools(gcmd.error, info["tools"])
        mapping = self._parse_print_map(gcmd)
        self._check_map_tools(gcmd.error, used, mapping)
        self._check_print_targets(gcmd.error, mapping)
        if self.pause_resume.cancel_request_pending:
            raise gcmd.error("Wait for print cancellation to finish")
        try:
            self._register_tools(used)
        except Exception as exc:
            raise gcmd.error("Unable to register print tools: %s" % exc)
        # Load/reset events clear the old map. Install the new job's map only
        # after those events and before Virtual SD schedules its first command.
        sd._reset_file()
        try:
            sd._load_file(
                gcmd, info["filename"], check_subdirs=True, calibrate=calibrate
            )
            self._install_print_map(mapping, info["filename"])
            sd.do_resume()
        except Exception as exc:
            sd._reset_file()
            if isinstance(exc, self.gcode.error):
                raise
            # Any other exception from a G-code handler shuts Klipper down.
            raise gcmd.error(
                "Unable to start %s: %s" % (info["filename"], exc)
            )

    def cmd_print_map(self, gcmd):
        mapping = self._parse_print_map(gcmd)
        if not mapping:
            # An empty MAP clears a map an earlier start never used.
            self.discard_next_print_map("cleared by an empty BOX_PRINT_MAP")
            return
        self._print_idle(gcmd)
        self._check_print_targets(gcmd.error, mapping)
        self.next_print_map = (
            mapping,
            self.reactor.monotonic() + NEXT_PRINT_MAP_TIMEOUT,
        )
        # Kalico logs this reply, so it also records the map in klippy.log.
        self._info(
            gcmd,
            "Tool map set for the next print: %s"
            % self._describe_print_map(mapping),
        )

    def discard_next_print_map(self, reason="power-loss recovery"):
        pending, self.next_print_map = self.next_print_map, None
        if pending is not None:
            _klog(
                "dropped the next print's tool map (%s): %s",
                reason,
                self._describe_print_map(pending[0]),
            )

    def _describe_print_map(self, mapping):
        return "; ".join(
            "T%d -> %s" % (tool, self.slot_label(slot))
            for tool, slot in sorted(mapping.items())
        )

    def _install_print_map(self, mapping, filename, action="using"):
        self.change_engine.tool_map = mapping
        self.change_engine.mapping_filename = filename
        _klog(
            "%s tool map for %s: %s",
            action,
            filename,
            self._describe_print_map(mapping),
        )

    def _apply_next_print_map(self, *args):
        """Install a BOX_PRINT_MAP map on the file the next print loaded.

        Runs inside the start command, so raising refuses the print before
        Virtual SD schedules its first line. The map is used once either way.
        """
        pending = self.next_print_map
        if pending is None:
            return
        mapping, expires = pending
        if self.reactor.monotonic() > expires:
            self.discard_next_print_map("expired before a print loaded")
            return
        self.next_print_map = None
        sd = self.printer.lookup_object("virtual_sdcard")
        path = sd.current_file.name
        filename = os.path.relpath(path, sd.sdcard_dirname)
        error = self.gcode.error
        try:
            used = self._used_tools(error, read_metadata(path)["tools"])
            self._check_map_tools(error, used, mapping)
            self._check_print_targets(error, mapping)
            self._register_tools(used)
            self._install_print_map(mapping, filename)
        except Exception as exc:
            _klog(
                "dropped the next print's tool map (print refused): %s",
                self._describe_print_map(mapping),
            )
            sd._reset_file()
            if isinstance(exc, error):
                raise
            # Any other exception from a G-code handler shuts Klipper down.
            raise error("Unable to start %s: %s" % (filename, exc))

    def _require_manual_filament_operation(self, gcmd, unload=False):
        try:
            recovery_slot = self.api.require_manual_operation(unload=unload)
            if self.api.active is not None:
                raise APIError("busy", "A CFS request is already in progress")
            return recovery_slot
        except APIError as exc:
            raise gcmd.error(str(exc))

    def cmd_select_slot(self, gcmd):
        self._require_manual_filament_operation(gcmd)
        purge = gcmd.get_float("PURGE", None, minval=0.0)
        if purge is not None and not math.isfinite(purge):
            raise gcmd.error("Purge length must be finite")
        self.change_engine.select_slot(
            gcmd,
            gcmd.get_int("SLOT", minval=0),
            bool(gcmd.get_int("FLUSH", 1)),
            None if purge is None else purge * FILAMENT_AREA,
        )

    def cmd_load(self, gcmd):
        self._require_manual_filament_operation(gcmd)
        slot = gcmd.get_int(
            "SLOT", 0, minval=0, maxval=MAX_ADDRESSES * SLOTS_PER_BOX - 1
        )
        self.change_engine.illuminate_filament_service()
        try:
            already_loaded = self.physical_load(slot)
        except Exception as exc:
            raise gcmd.error(
                box_protocol.format_failed(
                    "%s load" % self.slot_label(slot), exc
                )
            )
        if already_loaded:
            self._info(
                gcmd,
                "%s already loaded; tracking active" % self.slot_label(slot),
            )
        else:
            self._info(gcmd, "%s loaded" % self.slot_label(slot))
        self.last_loaded_slot = slot
        self.activate_spool(slot)

    def cmd_unload(self, gcmd):
        recovery_slot = self._require_manual_filament_operation(
            gcmd, unload=True)
        if "SLOT" in gcmd.get_command_parameters():
            raise gcmd.error("BOX_UNLOAD no longer accepts SLOT")
        manual = bool(gcmd.get_int("MANUAL", 0, minval=0, maxval=1))
        cfs_only = bool(gcmd.get_int("CFS_ONLY", 0, minval=0, maxval=1))
        self.change_engine.unload(
            gcmd, manual=manual, cfs_only=cfs_only,
            partial_recovery_slot=recovery_slot)

    def cmd_confirm_external(self, gcmd):
        if self.change_engine._is_print_active():
            raise gcmd.error("Confirm the external spool while idle")
        try:
            live = self.read_live_state()
        except BoxError as exc:
            raise gcmd.error("Unable to read CFS state: %s" % exc)
        if (live.loaded_slot != self.external_slot
                or live.filament_detected is not True):
            raise gcmd.error("No external filament is loaded at the nozzle")
        material, color = self.filament_identity(self.external_slot)
        if not material or not color:
            raise gcmd.error("Set the external spool material and color first")
        previous = self.hotend_filament()
        if (previous is None or previous["slot"] != self.external_slot
                or previous["material"] != material.upper()
                or previous["color"] != color.upper()):
            raise gcmd.error("Saved hotend filament differs; load and purge")
        self.change_engine.external_confirmed = True
        self._info(gcmd, "External spool confirmed unchanged: %s %s" % (
            material, color))

    def cmd_buffer_retract(self, gcmd):
        try:
            with self._operation():
                live = self.read_live_state(include_topology=False)
                if self.tail_loaded(live):
                    raise BoxError(
                        "%s ran out; the CFS holds none of its filament"
                        % self.slot_label(live.loaded_slot)
                    )
                if self.is_physical_slot(live.loaded_slot):
                    driver, address, _local = self._driver_for_slot(
                        live.loaded_slot
                    )
                else:
                    if not self.drivers:
                        raise BoxError("No CFS unit is online")
                    address = min(self.drivers)
                    driver = self.drivers[address]
                self._set_tracking(
                    driver, address, None, "disable CFS tracking"
                )
                self._require_reply(
                    self._native_mutation(address, 0, driver.unload_buffer,
                                          timeout=BUFFER_RETRACT_TIMEOUT),
                    "buffer retract",
                )
        except Exception as exc:
            raise gcmd.error(
                box_protocol.format_failed("Buffer retract", exc)
            )
        self._info(
            gcmd, "CFS unit %d finished retracting filament into the buffer."
            % address)

    def cmd_cfs_select_tool(self, gcmd):
        tool = gcmd.get_int("TOOL", minval=0, maxval=255)
        volume = gcmd.get_float("FLUSH_VOLUME", None, minval=0.0)
        if volume is not None and not math.isfinite(volume):
            raise gcmd.error("Chute flush volume must be finite")
        self.change_engine.select_tool(gcmd, tool, chute_flush_volume=volume)

    def cmd_unsupported_stock_cfs(self, gcmd):
        raise gcmd.error(STOCK_CFS_ERROR)

    def cmd_cfs_purge_at_chute(self, gcmd):
        length = gcmd.get_float(
            "LENGTH", 25.0, above=0.0, maxval=self.manual_purge_max_length
        )
        toolhead = self.printer.lookup_object("toolhead")
        status = toolhead.get_status(self.reactor.monotonic())
        if self.change_engine._is_print_active():
            raise gcmd.error("Manual purge requires an idle printer")
        if status["homed_axes"] != "xyz":
            raise gcmd.error("Home the printer before purging")
        x, y = self._zone().service_position()[:2]
        if abs(x - self.wastebin_x) > 0.01 or abs(y - self.wastebin_y) > 0.01:
            raise gcmd.error("Park at the waste chute before purging")
        if not self._extruder_can_move() or not self.filament_detected():
            raise gcmd.error("Heat the nozzle and load filament before purging")
        try:
            self.change_engine.purge_at_wastebin(length)
        except Exception as exc:
            raise gcmd.error("Filament purge failed: %s" % exc)

    def cmd_cfs_arm_finish_unload(self, gcmd):
        stats = self.printer.lookup_object("print_stats")
        try:
            live = self.read_live_state()
            if (self.unload_after_print_enabled and stats.state == "printing"
                    and self.is_physical_slot(live.loaded_slot)):
                self.finish_unload_job = (
                    stats.filename, stats.print_start_time
                )
                return
        except Exception as exc:
            self._warn(
                "Unable to verify filament for automatic unload: %s" % exc)
        self.gcode.run_script_from_command("M104 S0")

    def _schedule_finish_unload(self, *args):
        if self.finish_unload_job is None:
            return
        self.finish_unload_ready = True
        job = self.finish_unload_job

        def unload(eventtime):
            with self.gcode.get_mutex():
                if self.finish_unload_job is not job:
                    return
                try:
                    self.gcode.run_script_from_command(
                        "CFS_FINISH_PRINT_UNLOAD")
                except self.gcode.error:
                    # The command reports the failure and cools the nozzle.
                    _klog("unload after print failed", level=logging.exception)

        self.reactor.register_callback(unload)

    def _cancel_finish_unload(self, *args):
        job, self.finish_unload_job = self.finish_unload_job, None
        self.finish_unload_ready = False
        if job is not None and not self.printer.is_shutdown():
            # Reset can select another file before the queued unload runs.
            # Release the previous job's hot-nozzle handoff now.
            self.gcode.run_script_from_command("M104 S0")

    def cmd_cfs_finish_print_unload(self, gcmd):
        if not self.finish_unload_ready:
            return
        stats = self.printer.lookup_object("print_stats")
        job, self.finish_unload_job = self.finish_unload_job, None
        self.finish_unload_ready = False
        if job is None or stats.state != "complete" or stats.filename != job[0]:
            return
        try:
            if self.unload_after_print_enabled:
                self.change_engine.unload(
                    gcmd, cfs_only=True, cool_nozzle=False, user_service=False)
        finally:
            self.gcode.run_script_from_command("M104 S0")

    def cmd_filament_return_from_pause(self, gcmd):
        move = self.printer.lookup_object("gcode_move")
        saved = move.saved_states.get("PAUSE_STATE")
        if saved is None:
            raise gcmd.error("Saved print position is unavailable")
        position = list(move.last_position)
        target = saved["last_position"]
        if position[:2] == target[:2]:
            return
        if position[2] <= target[2]:
            raise gcmd.error("Lift clear of the print before resuming")
        # RESUME_BASE will lower Z and restore extrusion state after this
        # horizontal move at clearance height.
        position[:2] = target[:2]
        speed = gcmd.get_float(
            "VELOCITY", self.pause_resume.recover_velocity, above=0.0
        )
        move.move_with_transform(position, speed)
        move.last_position[:] = position
        self.printer.lookup_object("toolhead").wait_moves()

    def cmd_cut(self, gcmd):
        try:
            self.cut_filament(force=bool(gcmd.get_int("FORCE", 0)))
        except Exception as exc:
            raise gcmd.error("BOX_CUT failed: %s" % exc)

    def cmd_nozzle_clean(self, gcmd):
        # RETURN=1 ends at the exact toolhead position the clean started
        # from, as a probe's nozzle_scrubber_gcode must.
        come_back = gcmd.get_int("RETURN", 0, minval=0, maxval=1)
        scrub_pad = bool(gcmd.get_int("SCRUB", 1, minval=0, maxval=1))
        # Standalone cleaning never shakes unless explicitly requested.
        shake = gcmd.get_int("SHAKE", None, minval=0, maxval=1)
        options = {} if shake is None else {"shake": bool(shake)}
        toolhead = self.printer.lookup_object("toolhead")
        if shake and toolhead.get_status(self.reactor.monotonic()).get(
                "homed_axes") != "xyz":
            raise gcmd.error("Home XYZ before shaking the nozzle")
        start = self._prepare_nozzle_clean(gcmd, come_back)
        self.nozzle_clean(scrub_pad=scrub_pad, **options)
        if come_back:
            # Cross the plate at clearance height, then restore contact Z.
            self._zone().manual_move(start[:2] + [None],
                                     self.travel_velocity / 60.0)
            toolhead.wait_moves()
            self._zone().manual_move([None, None, start[2]],
                                     self.service_park_z_speed / 60.0)
            toolhead.wait_moves()

    def _prepare_nozzle_clean(self, gcmd, come_back):
        toolhead = self.printer.lookup_object("toolhead")
        toolhead.wait_moves()
        now = self.reactor.monotonic()
        status = toolhead.get_status(now)
        homed = status["homed_axes"]
        start = list(toolhead.get_position()[:3])
        if "x" not in homed or "y" not in homed:
            raise gcmd.error("Home XYZ before cleaning the nozzle")
        if "z" not in homed:
            homing = self.printer.lookup_object("homing")
            align = self.printer.lookup_object("z_align", None)
            # G28 cleans with the bed at its confirmed bottom switches.
            if (come_back or align is None
                    or not homing.has_active_homing_session()
                    or homing.is_homing_session_aborted()
                    or align.get_status(now)["state"] != "prepared"):
                raise gcmd.error("Home XYZ before cleaning the nozzle")
            return start
        # A caller already parked at the chute needs no further plate crossing.
        if (abs(start[0] - self.wastebin_x) < 1.e-6
                and abs(start[1] - self.wastebin_y) < 1.e-6):
            return start
        # G28 already lowered the bed. Standalone wipes still need a
        # relative lift because a partially printed object may be present.
        sequence = self.printer.lookup_object("k2_homing_sequence", None)
        if not come_back and sequence is not None:
            homing = self.printer.lookup_object("homing")
            if (homing.has_active_homing_session()
                    and not homing.is_homing_session_aborted()
                    and start[2] >= sequence.travel_clearance):
                return start
        target = start[2] + self.service_park_lift
        if not math.isfinite(target) or target > status["axis_maximum"][2]:
            raise gcmd.error("Insufficient Z clearance to clean the nozzle")
        toolhead.manual_move([None, None, target],
                             self.service_park_z_speed / 60.0)
        toolhead.wait_moves()
        return start

    def cmd_wastebin(self, gcmd):
        self.move_to_wastebin()

    def _print_locked_slots(self):
        engine = self.change_engine
        if not engine._is_print_active():
            return []
        if engine.mapping_filename is None:
            # Tool commands can still select physical slots by index.
            return None
        slots = set(engine.tool_map.values())
        slots.update((engine.active_slot, self.snapshot.loaded_slot,
                      self.path_owner))
        if engine.pending is not None and engine.pending.print_context:
            slots.update((engine.pending.source, engine.pending.target))
        if engine.resume_recovery is not None:
            slots.add(engine.resume_recovery.target)
        return sorted(slot for slot in slots if slot is not None and slot >= 0)

    def slot_print_edit_blocker(self, slot):
        locked = self._print_locked_slots()
        if locked is None:
            return "The current print has no confirmed slot assignments"
        if slot in locked:
            return "This slot is assigned to the current print"
        return None

    def _consumed_runout_source(self, slot):
        saved = self._runout_print_source
        if (not self.runout_active or self.runout_origin != slot
                or saved is None):
            return None
        epoch, owner, material, color = saved
        if (epoch != self.change_engine._print_epoch()
                or owner.slot != slot
                or self.runout_key != (owner.address, owner.epoch)):
            return None
        return saved

    def _runout_profile_editable_slots(self):
        # Only the newly inserted inlet is editable; the consumed tail
        # retains its verified print identity and its current operation.
        engine = self.change_engine
        stats = self.printer.lookup_object("print_stats", None)
        slot = self.runout_origin
        if (stats is None or stats.state != "printing"
                or self.printer.is_shutdown()
                or self.pause_resume.cancel_request_pending
                or not self.snapshot.data_ready or self.snapshot.conflict
                or self.startup_blocker() or self.api.active is not None
                or not self.is_physical_slot(slot)):
            return []
        source = self._consumed_runout_source(slot)
        hotend = self.hotend_filament()
        pending = engine.pending
        operation = engine.running_operation()
        if (source is None or self._runout_refill != source
                or hotend is None or hotend["slot"] != slot
                or hotend["temperature"] is None
                or self._print_locked_slots() is None
                or not self._box_online(self._address_slot(slot)[0])
                or not self.snapshot.slot_mask & (1 << slot)
                or not self._presence_mask() & (1 << slot)
                or (pending is not None and
                    (not pending.print_context or pending.target == slot
                     or pending.source != slot))
                or (operation is not None and
                    (operation.target == slot or operation.source != slot))
                or (engine.resume_recovery is not None
                    and engine.resume_recovery.target == slot)
                or slot in self.rfid_identified
                or self.rfid_percent.get(slot) is not None
                or slot in self.rfid_busy
                or slot in self.rfid_forced):
            return []
        return [slot]

    def _paused_profile_editable_slots(self):
        # Profile metadata can be restored during a settled pause without
        # altering print assignments or authorizing a filament operation.
        stats = self.printer.lookup_object("print_stats", None)
        pause = self.pause_resume
        if (stats is None or stats.state != "paused" or not pause.is_paused
                or pause.cancel_request_pending or not self.snapshot.data_ready
                or self.startup_blocker() or self.operation_depth
                or self.change_engine.running_operation()):
            return []
        locked = self._print_locked_slots()
        if locked is None:
            return []
        toolhead = self.printer.lookup_object("toolhead")
        end, now, empty = toolhead.check_busy(self.reactor.monotonic())
        if not empty or end > now:
            return []
        editable = [
            slot for slot in locked if self.is_physical_slot(slot)
            and self._box_online(self._address_slot(slot)[0])
            and self.snapshot.slot_mask & (1 << slot)
            and slot not in self.rfid_identified
            and self.rfid_percent.get(slot) is None
            and slot not in self.rfid_pending
            and slot not in self.rfid_busy
            and slot not in self.rfid_forced
        ]
        if (self.external_slot in locked
                and self._paused_external_profile_editable()):
            editable.append(self.external_slot)
        return editable

    def _paused_external_profile_editable(self):
        # The mapped external slot may describe the replacement, while the
        # hotend and active spool still describe the consumed filament.
        # Only allow the metadata save during the same settled service window.
        if (self.printer.is_shutdown() or self.path_conflict is not None
                or self.snapshot.filament_detected is None
                or self.snapshot.filament_sensor_error
                or self.api.active is not None):
            return False
        engine = self.change_engine
        relevant = {engine.active_slot, self.snapshot.loaded_slot,
                    self.path_owner}
        if engine.pending is not None and engine.pending.print_context:
            relevant.add(engine.pending.target)
        if engine.resume_recovery is not None:
            relevant.add(engine.resume_recovery.target)
        if self.external_slot not in relevant:
            return False
        homing = self.printer.lookup_object("homing", None)
        check = getattr(homing, "has_active_homing_session", None)
        if callable(check) and check():
            return False
        watch = self.printer.lookup_object("print_watch", None)
        return (watch is not None
                and watch._paused_service(self.reactor.monotonic()) == "motion")

    def _check_slot_edit(self, gcmd, slot, allow_paused_save=False):
        if not gcmd.get_int("GUARD_PRINT", 0, minval=0, maxval=1):
            return
        blocker = self.slot_print_edit_blocker(slot)
        if blocker and not (allow_paused_save
                            and slot in self._paused_profile_editable_slots()):
            raise gcmd.error(blocker)
        if self.operation_depth or self.change_engine.running_operation():
            raise gcmd.error("Wait for the filament operation to finish")

    def save_manual_profile(self, slot, profile, refill=False):
        previous = self.profile(slot)
        external_changed = slot == self.external_slot and any(
            profile[field] != previous[field]
            for field in ("material", "color", "brand", "name", "spoolman_id")
        )
        if external_changed:
            profile.pop("rfid_identified", None)
            profile.pop("rfid_reserve", None)
        self.set_profile(slot, profile)
        self._invalidate_spoolman(slot)
        if refill:
            # This explicit metadata CAS supersedes a queued insertion read.
            # The generation above invalidates a result already in flight.
            self._clear_rfid_watch(slot)
            self.rfid_manual_refill.add(slot)
        if self.is_physical_slot(slot) or external_changed:
            # An explicitly saved profile supersedes unmapped RFID metadata.
            self.unknown_rfid.pop(self._runtime_slot_key(slot), None)

    def cmd_slot_set(self, gcmd):
        slot = gcmd.get_int(
            "SLOT", None, minval=0, maxval=MAX_ADDRESSES * SLOTS_PER_BOX
        )
        if slot is None:
            raise gcmd.error("SLOT is required")
        if not self.is_valid_slot(slot):
            raise gcmd.error("%s is not online" % self.slot_label(slot))
        self._check_slot_edit(gcmd, slot, allow_paused_save=True)
        material = self._param(gcmd, "MATERIAL")
        if not material:
            raise gcmd.error("MATERIAL is required")
        color = self._normal_color(self._param(gcmd, "COLOR"))
        if color is None:
            raise gcmd.error("COLOR must be #RRGGBB")
        profile = self.profile(slot)
        params = gcmd.get_command_parameters()
        material = str(material).strip().upper()
        target = gcmd.get_int("TARGET_TEMP", None, minval=170, maxval=350)
        # A spool-specific service temperature must not affect other slots.
        if target is not None or material != profile["material"]:
            profile["target_temp"] = target
        profile["material"] = material
        profile["color"] = color
        for field in ("BRAND", "NAME"):
            if field in params:
                profile[field.lower()] = str(
                    self._param(gcmd, field) or ""
                ).strip()
        if "SPOOLMAN_ID" in params:
            try:
                spool = int(self._param(gcmd, "SPOOLMAN_ID"))
            except (TypeError, ValueError):
                raise gcmd.error("SPOOLMAN_ID must be an integer")
            profile["spoolman_id"] = None if spool < 0 else spool
        self.save_manual_profile(slot, profile)
        self._info(gcmd, "Saved %s profile" % self.slot_label(slot))

    def cmd_slot_clear(self, gcmd):
        slot = gcmd.get_int(
            "SLOT", None, minval=0, maxval=MAX_ADDRESSES * SLOTS_PER_BOX
        )
        if slot is None:
            raise gcmd.error("SLOT is required")
        if not self.is_valid_slot(slot):
            raise gcmd.error("%s is not online" % self.slot_label(slot))
        self._check_slot_edit(gcmd, slot)
        self.clear_profile(slot)
        self._invalidate_spoolman(slot)
        if slot == self.external_slot:
            self.unknown_rfid.pop(EXTERNAL_PROFILE_KEY, None)
        self._info(gcmd, "Cleared %s profile" % self.slot_label(slot))

    def cmd_material_set(self, gcmd):
        material = self._param(gcmd, "MATERIAL")
        target = gcmd.get_int("TARGET_TEMP", None, minval=170, maxval=350)
        if not material or target is None:
            raise gcmd.error("MATERIAL and TARGET_TEMP are required")
        key = self.store.set_material(material, target)
        self._info(gcmd, "Saved material %s: %dC" % (key, target))

    def cmd_runout_swap(self, gcmd):
        enabled = bool(gcmd.get_int("ENABLE", 1, minval=0, maxval=1))
        self.store.set_setting("runout_swap_enabled", enabled)
        self._info(
            gcmd, "Runout swap %s" % ("enabled" if enabled else "disabled")
        )

    def cmd_unload_after_print(self, gcmd):
        enabled = bool(gcmd.get_int("ENABLE", 0, minval=0, maxval=1))
        self.store.set_setting("unload_after_print_enabled", enabled)
        self._info(
            gcmd,
            "Unload after print %s" % ("enabled" if enabled else "disabled"),
        )

    def _set_rfid_policy(self, address, driver, enabled):
        context = "box %d RFID insertion policy" % address
        reply = self._native_mutation(
            address, 0, driver.set_rfid_insert_reading, enabled, timeout=1.0)
        # A missing ACK is an unresolved write, not authority for replay.
        self._require_reply(reply, context)
        _klog("%s acknowledged: %s", context, "on" if enabled else "off")

    def _restore_rfid_policy(self, attempted, previous):
        # set_setting updates memory before writing the file atomically.
        self.store.data["runtime"]["rfid_insert_reading_enabled"] = previous
        errors = []
        for address, driver in attempted.items():
            try:
                self._set_rfid_policy(address, driver, previous)
            except Exception as err:
                errors.append("box %d rollback unconfirmed: %s"
                              % (address, err))
        return errors

    def cmd_rfid_insert(self, gcmd):
        enabled = bool(gcmd.get_int("ENABLE", 0, minval=0, maxval=1))
        if not self.drivers:
            raise BoxError("No CFS unit is connected")
        previous = self.rfid_insert_reading_enabled
        attempted = {}
        context = "CFS"
        try:
            for address, driver in sorted(self.drivers.items()):
                context = "box %d" % address
                self._set_rfid_policy(address, driver, enabled)
                # Only a positively acknowledged policy change can be safely
                # reversed after a later failure. Do not replay
                # uncertain writes.
                attempted[address] = driver
            context = "settings file"
            self.store.set_setting("rfid_insert_reading_enabled", enabled)
        except Exception as exc:
            errors = ["RFID insertion setting failed at %s: %s"
                      % (context, exc)]
            if previous != enabled:
                errors.extend(self._restore_rfid_policy(attempted, previous))
            raise BoxError("; ".join(errors))
        if not enabled:
            self.rfid_pending.clear()
            self.rfid_busy.clear()
            self.rfid_snapshot.clear()
            self.rfid_seen_invalid.clear()
        self._info(
            gcmd,
            "RFID insertion reading %s"
            % ("enabled" if enabled else "disabled"),
        )

    def cmd_rfid_startup(self, gcmd):
        enabled = bool(gcmd.get_int("ENABLE", 0, minval=0, maxval=1))
        self.store.set_setting("rfid_startup_reading_enabled", enabled)
        self._info(
            gcmd,
            "RFID startup reading %s" % ("enabled" if enabled else "disabled"),
        )

    def cmd_rfid_map_set(self, gcmd):
        code = self._param(gcmd, "CODE")
        material = self._param(gcmd, "MATERIAL")
        brand = self._param(gcmd, "BRAND")
        name = self._param(gcmd, "NAME")
        if not all((code, material, brand, name)):
            raise gcmd.error(
                "CODE, MATERIAL, BRAND, and NAME are required"
            )
        target = self._param(gcmd, "TARGET_TEMP")
        if target not in (None, ""):
            try:
                target = int(target)
            except (TypeError, ValueError):
                raise gcmd.error("TARGET_TEMP must be an integer")
            if not 170 <= target <= 350:
                raise gcmd.error("TARGET_TEMP must be 170..350")
        else:
            target = None
        try:
            normalized = self.store.set_rfid_mapping(
                code,
                {
                    "material": material,
                    "brand": brand,
                    "name": name,
                    "target_temp": target,
                },
            )
        except (BoxError, ValueError, OSError) as exc:
            raise gcmd.error("RFID mapping failed: %s" % exc)
        try:
            self._apply_new_mapping(normalized)
        except (BoxError, OSError) as exc:
            raise gcmd.error(
                "Mapping saved; slot update failed: %s" % exc)
        self._info(gcmd, "Saved RFID mapping %s" % normalized)

    def cmd_rfid_map_delete(self, gcmd):
        code = self._param(gcmd, "CODE")
        if not code:
            raise gcmd.error("CODE is required")
        try:
            normalized = self.store.delete_rfid_mapping(code)
        except (ValueError, OSError) as exc:
            raise gcmd.error("RFID mapping failed: %s" % exc)
        self._info(gcmd, "Deleted RFID mapping %s" % normalized)

    @staticmethod
    def _param(gcmd, name):
        value = gcmd.get_command_parameters().get(name)
        if isinstance(value, str) and value.startswith("="):
            value = value[1:]
        if (
            isinstance(value, str)
            and len(value) >= 2
            and value[0] == value[-1] == '"'
        ):
            try:
                value = json.loads(value)
            except ValueError:
                pass
        return value

    @staticmethod
    def _normal_color(value):
        if value is None:
            return None
        text = str(value).strip().upper()
        if text.startswith("#"):
            text = text[1:]
        elif len(text) == 7:
            # Creality/K2-RFID stores 0RRGGBB; RGB starts at the second nibble.
            text = text[1:]
        if len(text) != 6:
            return None
        try:
            int(text, 16)
        except ValueError:
            return None
        return "#" + text

    # ------------------------------------------------------------------
    # RFID metadata and optional Spoolman association
    # ------------------------------------------------------------------

    def _initialize_rfid(self, evidence):
        """Apply persisted reader policy and establish presence baselines.

        With startup reading on, present spools are read, but only when
        no box's hub and not the printhead hold filament: a read spins
        filament out toward the shared path, and CFS boxes don't know about
        each other, so it could hit what another box or the External spool
        has loaded.
        """
        generation = self._connection_generation
        self.rfid_identified.clear()
        self.rfid_percent.clear()
        reading = self.rfid_startup_reading_enabled
        startup_masks = {}
        clear = True
        for address, driver in sorted(self.drivers.items()):
            try:
                fact = evidence.get(address)
                observed = k2_hardware_bus_cfs.FACT_OBSERVED
                if (fact is None or fact.policy != observed
                        or fact.presence != observed):
                    raise BoxError(
                        "native policy or inlet baseline not verified")
                local_mask = fact.slot_mask
                self.rfid_presence[address] = local_mask
                self._restore_rfid_percentages(address, local_mask)
                if generation != self._connection_generation:
                    return
                if reading:
                    if fact.hub != observed:
                        raise BoxError("native hub baseline not verified")
                    clear = clear and not fact.hub_mask
                    if local_mask:
                        if fact.cache != observed:
                            raise BoxError("native RFID cache not verified")
                        cached = self._require_reply(
                            box_protocol.decode_rfid_records(
                                fact.cache_frame, address),
                            "box %d cached RFID query" % address,
                        )
                        startup_masks[address] = self._startup_rfid_mask(
                            address, driver, local_mask, cached=cached
                        )
            except Exception as exc:
                if generation != self._connection_generation:
                    return
                clear = False
                self._warn(
                    "RFID initialization failed on box %d: %s" % (address, exc)
                )
        if generation != self._connection_generation:
            return
        startup_masks = {
            address: mask for address, mask in startup_masks.items() if mask
        }
        if startup_masks:
            detected, error = self.get_filament_sensor_state()
            if not clear or detected is not False or error:
                _klog(
                    "startup RFID reads skipped: filament may be in the "
                    "path (hubs clear=%s printhead=%s %s)",
                    clear,
                    detected,
                    error or "",
                    level=logging.info,
                )
                startup_masks = {}
        for address, mask in sorted(startup_masks.items()):
            if generation != self._connection_generation:
                return
            try:
                self._force_rfid_results(
                    address, self.drivers[address], mask, "startup"
                )
            except Exception as exc:
                self._warn(
                    "RFID initialization failed on box %d: %s" % (address, exc)
                )
        if generation == self._connection_generation:
            self.snapshot = replace(
                self.snapshot, slot_mask=self._presence_mask())

    def _initialize_box_rfid(self, address, driver):
        """Send the reader policy and take the presence baseline.

        At startup and when a box reconnects. Returns the inlet mask.
        """
        generation = self._connection_generation
        self._set_rfid_policy(address, driver, self.rfid_insert_reading_enabled)
        if generation != self._connection_generation:
            raise BoxError("CFS connection changed during RFID initialization")
        slots = self._require_reply(
            driver.query_slot_mask(timeout=0.5),
            "box %d RFID presence baseline" % address,
        )
        if generation != self._connection_generation:
            raise BoxError("CFS connection changed during RFID initialization")
        local_mask = slots.value & 0x0F
        self.rfid_presence[address] = local_mask
        if not self.drivers_ready:
            self.snapshot = replace(
                self.snapshot, slot_mask=self._presence_mask())
        self._restore_rfid_percentages(address, local_mask)
        return local_mask

    def _restore_rfid_percentages(self, address, present):
        # Publish the last reading without trusting the controller's cache
        # for live percentage updates until a new scan identifies the slot.
        for local in range(SLOTS_PER_BOX):
            slot = self._global_slot(address, local)
            if not present & (1 << local):
                self._save_rfid_percentage(slot, None)
                continue
            value = self.store.rfid_percentage(self._profile_key(slot))
            if value is not None:
                self.rfid_percent[slot] = value

    def _save_rfid_percentage(self, slot, value):
        key = self._profile_key(slot)
        # Only identified CFS units have a stable key across restarts.
        if not isinstance(key, str) or key == EXTERNAL_PROFILE_KEY:
            return
        try:
            self.store.set_rfid_percentage(key, value)
        except OSError as exc:
            self._warn("Unable to save RFID status for %s: %s"
                       % (self.slot_label(slot), exc))

    def _startup_rfid_mask(self, address, driver, local_mask, cached=None):
        """Present slots with no RFID read already in progress."""
        if cached is None:
            cached = self._require_reply(
                driver.query_rfid_records(local_mask, timeout=0.5),
                "box %d cached RFID query" % address,
            )
        mask = local_mask
        # A complete cached record can belong to a previous spool.
        for local, name in enumerate(box_protocol.RFID_SLOT_NAMES):
            record = cached.records.get(name, "").strip("\x00")
            if local_mask & (1 << local) and record.lower() == "busy":
                self.rfid_busy.add(self._global_slot(address, local))
                mask &= ~(1 << local)
        return mask

    def _presence_mask(self):
        mask = 0
        for address, local_mask in self.rfid_presence.items():
            if self._box_online(address):
                mask |= (local_mask & 0x0F) << ((address - 1) * SLOTS_PER_BOX)
        return mask

    def _clear_rfid_watch(self, slot):
        self.rfid_busy.discard(slot)
        self.rfid_pending.discard(slot)
        self.rfid_snapshot.pop(slot, None)
        self.rfid_seen_invalid.discard(slot)

    def _snapshot_rfid_cache(self, slot):
        key = self._runtime_slot_key(slot)
        token = self.spoolman_tokens.get(key)
        generation = self.spoolman_generation
        try:
            sample = self._query_rfid_sample(slot)
        except Exception:
            return
        if (sample is None or slot in self.rfid_manual_refill
                or generation != self.spoolman_generation
                or token != self.spoolman_tokens.get(key)):
            return
        if sample[0].lower() == "busy":
            self.rfid_busy.add(slot)
        self.rfid_snapshot[slot] = self._rfid_cache_key(sample)
        if not self._rfid_record_ready(sample):
            self.rfid_seen_invalid.add(slot)

    def _forget_rfid_identity(self, slot):
        self.rfid_identified.discard(slot)
        self.rfid_percent.pop(slot, None)

    def _invalidate_rfid_identity(self, slot):
        self._forget_rfid_identity(slot)
        self._save_rfid_percentage(slot, None)

    def _rfid_inserted(self, slot):
        self.rfid_insertions.add(slot)
        self.rfid_manual_refill.discard(slot)
        self._invalidate_rfid_identity(slot)
        self._invalidate_spoolman(slot)
        self._clear_rfid_watch(slot)
        # Keep the outgoing profile through runout for matching. A new
        # insertion owns no profile until a tag or a manual edit supplies it.
        self.unknown_rfid.pop(self._runtime_slot_key(slot), None)
        self.clear_profile(slot)
        consumed = self._consumed_runout_source(slot)
        if consumed is not None:
            self._runout_refill = consumed
        if self.rfid_insert_reading_enabled:
            self.rfid_pending.add(slot)
            self._snapshot_rfid_cache(slot)

    def _rfid_removed(self, slot, physical=True):
        if physical:
            self.rfid_insertions.discard(slot)
        self.rfid_manual_refill.discard(slot)
        self._clear_rfid_watch(slot)
        self._invalidate_rfid_identity(slot)
        self._invalidate_spoolman(slot)

    def _reconcile_presence(self, address, current):
        current &= 0x0F
        previous = self.rfid_presence.get(address, current)
        self.rfid_presence[address] = current
        changed = previous ^ current
        for local in range(SLOTS_PER_BOX):
            bit = 1 << local
            if not changed & bit:
                continue
            slot = self._global_slot(address, local)
            if current & bit:
                self._rfid_inserted(slot)
            else:
                self._rfid_removed(slot)

    def _query_presence(self, address, driver):
        generation = self._connection_generation
        try:
            reply = driver.query_slot_mask(timeout=0.5)
        except BusDeferred:
            raise
        except (BusReadAmbiguous, BusReadFenced):
            if generation == self._connection_generation:
                self._presence_fenced.add(address)
                self.rfid_presence.pop(address, None)
                for local in range(SLOTS_PER_BOX):
                    slot = self._global_slot(address, local)
                    self._forget_rfid_identity(slot)
                    self._invalidate_spoolman(slot)
            raise
        if generation != self._connection_generation:
            return None
        if reply is not None and reply.status == box_protocol.STATUS_OK:
            self._presence_fenced.discard(address)
            self._reconcile_presence(address, reply.value)
        return reply

    def _handle_slot_events(self, address, events):
        # Without current inlet evidence, a cached event or delayed result
        # cannot establish a new physical insertion or its material identity.
        if address in self._presence_fenced:
            return
        for local, event in enumerate(events):
            if event == 0:
                continue
            slot = self._global_slot(address, local)
            # The state queue can outlive a removal. Do not revive a
            # reader or apply a cached result to a known-empty inlet.
            if (event in (1, 3) and address in self.rfid_presence
                    and not self.rfid_presence[address] & (1 << local)):
                continue
            # Ignore duplicate insertion/results after a manual save.
            # A removal event may reveal a real swap between mask samples
            # and must still invalidate this physical insertion.
            if slot in self.rfid_manual_refill and event in (1, 3):
                continue
            if event == 1:
                # Presence polling can see this insertion before its event,
                # even with RFID disabled or after a read has finished.
                if slot not in self.rfid_insertions:
                    self._rfid_inserted(slot)
            elif event == 2:
                self._rfid_removed(slot)
            elif event == 3 and self.rfid_insert_reading_enabled:
                self._read_rfid_result(slot)

    def _pending_rfid_slots(self, address):
        first = (address - 1) * SLOTS_PER_BOX
        return tuple(
            slot
            for slot in self.rfid_pending
            if first <= slot < first + SLOTS_PER_BOX
        )

    @staticmethod
    def _rfid_cache_key(sample):
        if not sample:
            return None
        return (sample[0] or "").strip("\x00")

    @staticmethod
    def _rfid_record_ready(sample):
        if not sample:
            return False
        record, fields = sample
        return len((record or "").strip("\x00")) == 40 and bool(fields)

    def _rfid_should_apply(self, slot, sample):
        if not self._rfid_record_ready(sample):
            return False
        if slot in self.rfid_seen_invalid:
            return True
        if slot not in self.rfid_snapshot:
            return False
        return self._rfid_cache_key(sample) != self.rfid_snapshot[slot]

    def _fence_rfid_cache(self, address):
        """Invalidate live cache evidence, not the saved spool profile."""
        self._rfid_cache_fenced.add(address)
        for local in range(SLOTS_PER_BOX):
            slot = self._global_slot(address, local)
            self._forget_rfid_identity(slot)
            self._invalidate_spoolman(slot)

    def _watch_pending_rfid(self, address, driver):
        if (address in self._presence_fenced or
                address in self._rfid_cache_fenced):
            return
        # Startup can discover an existing read. Observe it without
        # queueing an insertion or applying its cached profile.
        slots = {slot for slot in self.rfid_pending | self.rfid_busy
                 if self._address_slot(slot)[0] == address}
        if not slots:
            return
        generation = self.spoolman_generation
        tokens = dict(self.spoolman_tokens)
        try:
            reply = driver.query_rfid_records(timeout=0.5)
        except (BusReadAmbiguous, BusReadFenced):
            self._fence_rfid_cache(address)
            return
        except Exception:
            return
        if reply is None or reply.status != box_protocol.STATUS_OK:
            return
        for slot in slots:
            key = self._runtime_slot_key(slot)
            if (slot in self.rfid_manual_refill
                    or generation != self.spoolman_generation
                    or tokens.get(key) != self.spoolman_tokens.get(key)):
                continue
            _, local = self._address_slot(slot)
            name = box_protocol.RFID_SLOT_NAMES[local]
            if name not in reply.records:
                continue
            sample = (
                reply.records[name].strip("\x00"),
                reply.fields.get(name),
            )
            if sample[0].lower() == "busy":
                self.rfid_busy.add(slot)
            else:
                self.rfid_busy.discard(slot)
            if (slot in self.rfid_pending
                    and not self._rfid_record_ready(sample)):
                self.rfid_seen_invalid.add(slot)

    def _finish_pending_rfid(self, address, state_reply):
        if (address in self._presence_fenced or
                address in self._rfid_cache_fenced):
            return
        slots = self._pending_rfid_slots(address)
        if state_reply.box_state == box_protocol.BOX_STATE_PRELOAD:
            # Preload identifies the unit only. With several pending tags
            # rely on the per-slot busy records from the watch above.
            if len(slots) == 1:
                self.rfid_busy.add(slots[0])
            return
        for slot in slots:
            self._read_rfid_result(slot)

    def _stalled_motors(self, address, driver):
        """Sent once, in the next state reply after the stall."""
        try:
            reply = self._query_box_snapshot(address, driver, False)
        except Exception as exc:
            _klog("box %d stalled-motor query failed: %s", address, exc)
            return 0
        if reply is None or reply is _DRAINING:
            return 0
        return box_protocol.stalled_motors(reply)

    def _query_box_snapshot(self, address, driver, include_topology):
        """The box's state reply, None when it did not answer, or _DRAINING.

        Presence and RFID work is contained: its failure never discards a
        reply the box sent, which would count the box as missed.
        """
        generation = self._connection_generation
        if include_topology:
            self._contained(
                "box %d presence" % address,
                self._query_presence,
                address,
                driver,
            )
        for _attempt in range(STATE_EVENT_DRAIN):
            if generation != self._connection_generation:
                return None
            self._contained(
                "box %d rfid watch" % address,
                self._watch_pending_rfid,
                address,
                driver,
            )
            if generation != self._connection_generation:
                return None
            reply = driver.query_box_state(timeout=0.5)
            if generation != self._connection_generation:
                return None
            if reply is None:
                return None
            if reply.slot_events is None:
                self._contained(
                    "box %d rfid result" % address,
                    self._finish_pending_rfid,
                    address,
                    reply,
                )
                return reply
            self._contained(
                "box %d presence" % address,
                self._query_presence,
                address,
                driver,
            )
            if generation != self._connection_generation:
                return None
            self._contained(
                "box %d slot events" % address,
                self._handle_slot_events,
                address,
                reply.slot_events,
            )
        _klog(
            "box %d slot events did not drain after %d reads",
            address,
            STATE_EVENT_DRAIN,
            level=logging.warning,
        )
        return _DRAINING

    @staticmethod
    def _clean_rfid(value):
        return str(value or "").strip().strip("\x00")

    @staticmethod
    def _rfid_map_command(code):
        return (
            '_BOX_RFID_MAP_SET CODE=%s MATERIAL=PLA BRAND="Brand" '
            'NAME="Name" TARGET_TEMP=220' % code
        )

    def _resolve_rfid(self, raw_code):
        catalog = self.store.catalog
        code = catalog.normalize_code(raw_code)
        mapping = self.store.rfid_mapping(code)
        if mapping:
            return code, mapping
        product = catalog.resolve_rfid(code)
        return code, None if product is None else dict(product)

    def _record_unknown_rfid(self, slot, code, raw_code, record, fields):
        if not code:
            return
        slot_key = self._runtime_slot_key(slot)
        previous = self.unknown_rfid.get(slot_key)
        self.unknown_rfid[slot_key] = {
            "code": code,
            "raw_code": raw_code,
            "record": record,
            "fields": dict(fields),
        }
        if previous and previous.get("code") == code:
            return
        self._warn(
            "Unknown RFID tag in %s: CODE=%s"
            % (self.slot_label(self._runtime_slot(slot_key)), code)
        )
        self._warn("Map it with: %s" % self._rfid_map_command(code))

    def _ensure_material(self, material, target=None):
        material = str(material or "").strip().upper()
        if material and material not in self.store.materials:
            fallback = target is None
            target = self.change_engine.default_temp if fallback else target
            self.store.set_material(material, target)
            if fallback:
                self._info(
                    self.gcode,
                    "New material %s: flush temperature defaulted to %dC. "
                    "Update it in the slot UI or run _BOX_MATERIAL_SET "
                    'MATERIAL="%s" TARGET_TEMP=230'
                    % (material, target, material),
                )

    def _rfid_profile(self, fields):
        raw_code = self._clean_rfid(fields["mat_id"]).upper()
        code, resolved = self._resolve_rfid(raw_code)
        reserve = self._clean_rfid(fields["reserve"]).upper()
        color = self._normal_color(fields["color"]) or ""
        if resolved:
            material = str(resolved["material"]).strip().upper()
            brand = str(resolved.get("brand", "")).strip()
            name = str(resolved.get("name", "")).strip()
            target = resolved.get("target_temp")
        else:
            material = raw_code
            brand = self._clean_rfid(fields["supplier"])
            name = ""
            target = None
        return (
            {
                "material": material,
                "color": color,
                "brand": brand,
                "name": name,
                "spoolman_id": None,
                "rfid_reserve": reserve,
            },
            code,
            raw_code,
            target,
            resolved is not None,
        )

    @staticmethod
    def _profile_summary(profile):
        title = " ".join(
            part
            for part in (profile.get("brand"), profile.get("name"))
            if part
        )
        details = ", ".join(
            part
            for part in (profile.get("material"), profile.get("color"))
            if part
        )
        if title and details:
            return "%s (%s)" % (title, details)
        return title or details

    def _apply_rfid_profile(self, slot, fields):
        """Save the profile the tag's code maps to; returns it, or None."""
        profile, _code, _raw_code, target, resolved = self._rfid_profile(
            fields
        )
        if not resolved:
            return None
        if self._runtime_slot_key(slot) == EXTERNAL_PROFILE_KEY:
            if self.external_rfid_context(self.reactor.monotonic()) is None:
                return None
            profile["rfid_identified"] = True
        self._ensure_material(profile["material"], target)
        self.set_profile(slot, profile)
        self.unknown_rfid.pop(self._runtime_slot_key(slot), None)
        return profile

    def _invalidate_spoolman(self, slot):
        slot_key = self._runtime_slot_key(slot)
        self.spoolman_tokens[slot_key] = (
            self.spoolman_tokens.get(slot_key, 0) + 1
        )
        self.spoolman_unresolved.discard(slot_key)

    def _apply_rfid_record(self, slot, record, fields, on_resolved=None):
        record = record.rstrip("\x00")
        if len(record) != 40 or not record.strip():
            return False
        display_slot = self._runtime_slot(slot)
        requested_id = _spool_id_from_reserve(fields.get("reserve"))
        if requested_id is not None:
            self._request_spoolman_profile(
                slot, requested_id, record, dict(fields), on_resolved
            )
            if on_resolved is not None:
                on_resolved("pending")
            return True
        self._invalidate_spoolman(slot)
        raw_code = self._clean_rfid(fields.get("mat_id")).upper()
        normalized, resolved = self._resolve_rfid(raw_code)
        if not resolved:
            self._record_unknown_rfid(
                slot, normalized, raw_code, record, fields
            )
            if on_resolved is not None:
                on_resolved("unmapped")
            return True
        profile = self._apply_rfid_profile(slot, fields)
        if profile is not None:
            self._info(
                self.gcode,
                "%s: RFID %s applied, code %s"
                % (
                    self.slot_label(display_slot),
                    self._profile_summary(profile),
                    self._clean_rfid(fields.get("mat_id")),
                ),
            )
        if on_resolved is not None:
            on_resolved("applied" if profile is not None else "invalid")
        return True

    def _apply_new_mapping(self, code):
        mapping = self.store.rfid_mapping(code)
        if not mapping:
            return
        self._ensure_material(mapping["material"], mapping.get("target_temp"))
        for slot, unknown in list(self.unknown_rfid.items()):
            if unknown.get("code") != code:
                continue
            fields = unknown.get("fields")
            if not isinstance(fields, dict):
                continue
            display_slot = self._runtime_slot(slot)
            if self.slot_print_edit_blocker(display_slot):
                continue
            self._invalidate_spoolman(slot)
            self._apply_rfid_profile(slot, fields)

    def _query_rfid_sample(self, slot):
        address, local = self._address_slot(slot)
        driver = self.drivers.get(address)
        if (driver is None or address in self._presence_fenced
                or address in self._rfid_cache_fenced):
            return None
        name = box_protocol.RFID_SLOT_NAMES[local]
        try:
            reply = driver.query_rfid_records(1 << local, timeout=0.5)
        except (BusReadAmbiguous, BusReadFenced):
            self._fence_rfid_cache(address)
            return None
        if (reply is None or reply.status != box_protocol.STATUS_OK
                or name not in reply.records):
            return None
        return (
            reply.records[name].strip("\x00"),
            reply.fields.get(name),
        )

    def _read_rfid_result(self, slot):
        if slot in self.rfid_manual_refill:
            return "stale"
        generation = self.spoolman_generation
        token = self.spoolman_tokens.get(self._runtime_slot_key(slot))
        sample = self._query_rfid_sample(slot)
        if (generation != self.spoolman_generation
                or token != self.spoolman_tokens.get(
                    self._runtime_slot_key(slot))):
            return "stale"
        if sample is None:
            return "error"
        self.rfid_busy.discard(slot)
        record, fields = sample
        if record.lower() == "busy":
            if slot in self.rfid_pending:
                self.rfid_busy.add(slot)
            self.rfid_seen_invalid.add(slot)
            return "busy"
        if record.lower() == "none":
            # No readable tag is not proof that the inlet is empty.
            self._rfid_removed(slot, physical=False)
            return "none"
        if not self._rfid_record_ready(sample):
            self.rfid_seen_invalid.add(slot)
            self._invalidate_rfid_identity(slot)
            return record.lower() or "unknown"
        if not self._rfid_should_apply(slot, sample):
            return "stale"
        self._clear_rfid_watch(slot)
        if not self._apply_rfid_record(slot, record, fields):
            self._invalidate_rfid_identity(slot)
            return "invalid"
        address, local = self._address_slot(slot)
        self.rfid_identified.add(slot)
        self._mirror_rfid_remaining(address, self.drivers[address], 1 << local)
        return "record"

    def _force_rfid_results(
        self, address, driver, mask, reason, on_result=None, validate=None
    ):
        selected = tuple(
            local for local in range(SLOTS_PER_BOX) if mask & (1 << local)
        )
        tools = tuple(self._global_slot(address, local) for local in selected)
        self._info(
            self.gcode,
            "Reading the spool tag in CFS unit %d, slot %s (%s)."
            % (
                address,
                ", ".join(str(local + 1) for local in selected),
                reason,
            ),
        )
        # A startup command can select several slots before the first poll.
        generation = self._connection_generation
        self._authority_transition("operation")
        self.rfid_forced = tools
        try:
            self._authority_commit("operation")
            self.printer.send_event("box:operation_started")
            reply = self._native_mutation(
                address, mask, driver.force_rfid_read, mask)
        finally:
            if self.rfid_forced is tools:
                try:
                    self._authority_transition("operation")
                finally:
                    self.rfid_forced = ()
                    self._authority_commit("operation")
                    self.printer.send_event("box:operation_ended")
        if generation != self._connection_generation:
            raise BoxError("CFS connection changed during RFID read")
        if validate is not None:
            validate()
        self._require_reply(reply, "box %d forced RFID read" % address)
        after = driver.query_rfid_records(mask, timeout=0.5)
        if generation != self._connection_generation:
            raise BoxError("CFS connection changed during RFID read")
        if validate is not None:
            validate()
        after = self._require_reply(after, "box %d post-RFID query" % address)
        applied = set()
        for local, slot in zip(selected, tools):
            name = box_protocol.RFID_SLOT_NAMES[local]
            record = after.records.get(name, "").strip("\x00")
            self._invalidate_rfid_identity(slot)
            fields = after.fields.get(name)
            if not self._rfid_record_ready((record, fields)):
                _klog(
                    "%s forced RFID result was invalid", self.slot_label(slot)
                )
                if on_result is not None:
                    outcome = (
                        "no_tag" if record.lower() == "none" else "invalid"
                    )
                    on_result(slot, outcome)
                continue
            resolved = (None if on_result is None else
                        lambda outcome, slot=slot: on_result(slot, outcome))
            if self._apply_rfid_record(slot, record, fields, resolved):
                self.rfid_identified.add(slot)
                applied.add(slot)
            elif on_result is not None:
                on_result(slot, "invalid")
            self._clear_rfid_watch(slot)
        if applied:
            self._mirror_rfid_remaining(
                address,
                driver,
                sum(1 << self._address_slot(slot)[1] for slot in applied),
            )
        return applied

    def _refresh_rfid_remaining(self, addresses=None):
        """Update percentages only for tags read during this occupancy.

        The controller can retain a previous spool's record and percentage
        after replacement. Polling that cache cannot identify a new spool.
        """
        if self.operation_depth:
            return
        for address, driver in sorted(self.drivers.items()):
            if addresses is not None and address not in addresses:
                continue
            if not self._box_online(address):
                continue
            present = self.rfid_presence.get(address, 0) & 0x0F
            identified = 0
            for local in range(SLOTS_PER_BOX):
                slot = self._global_slot(address, local)
                if not present & (1 << local):
                    self._invalidate_rfid_identity(slot)
                elif slot in self.rfid_identified:
                    identified |= 1 << local
            try:
                self._mirror_rfid_remaining(address, driver, identified)
            except Exception as exc:
                _klog(
                    "RFID remaining query failed on box %d: %s", address, exc
                )

    def _mirror_rfid_remaining(self, address, driver, present):
        """The % of the slots in the local mask present, from the CFS."""
        names = box_protocol.RFID_SLOT_NAMES
        if (not present or address in self._presence_fenced
                or address in self._rfid_cache_fenced
                or address in self._rfid_remaining_fenced):
            return
        generation = self.spoolman_generation
        tokens = dict(self.spoolman_tokens)

        def current(local):
            slot = self._global_slot(address, local)
            key = self._runtime_slot_key(slot)
            return (generation == self.spoolman_generation
                    and tokens.get(key) == self.spoolman_tokens.get(key))

        try:
            records = driver.query_rfid_records(present, timeout=0.5)
        except (BusReadAmbiguous, BusReadFenced):
            self._fence_rfid_cache(address)
            return
        if records is None or records.status != box_protocol.STATUS_OK:
            return
        held = 0
        for local in range(SLOTS_PER_BOX):
            bit = 1 << local
            if (not present & bit or names[local] not in records.records
                    or not current(local)):
                continue
            record = records.records[names[local]].strip("\x00")
            if len(record) == 40:
                held |= bit
            elif record.lower() != "busy":
                self._invalidate_rfid_identity(
                    self._global_slot(address, local)
                )
        if not held:
            return
        try:
            reply = driver.query_rfid_remaining(held, timeout=0.5)
        except (BusReadAmbiguous, BusReadFenced):
            self._rfid_remaining_fenced.add(address)
            for local in range(SLOTS_PER_BOX):
                self.rfid_percent.pop(self._global_slot(address, local), None)
            return
        if (address in self._rfid_remaining_fenced
                or address in self._presence_fenced
                or address in self._rfid_cache_fenced):
            return
        if reply is None or reply.status != box_protocol.STATUS_OK:
            return
        for local in range(SLOTS_PER_BOX):
            if not held & (1 << local) or not current(local):
                continue
            slot = self._global_slot(address, local)
            value = reply.values.get(names[local])
            if type(value) is int and 0 <= value <= 100:
                self.rfid_percent[slot] = value
                self._save_rfid_percentage(slot, value)
            else:
                self.rfid_percent.pop(slot, None)
                self._save_rfid_percentage(slot, None)

    def _external_rfid_cfs_slots(self):
        """Known CFS participants, or None if ownership is unclear."""
        engine = self.change_engine
        snap = self.snapshot
        if (not snap.data_ready or snap.conflict or self.path_conflict
                or self.startup_blocker() or self.address_errors
                or snap.filament_sensor_error):
            return None
        locked = self._print_locked_slots()
        if locked is None:
            return None
        slots = set(locked)
        slots.update(slot for slot in (
            engine.active_slot, snap.loaded_slot, self.path_owner,
            self.tail_slot,
            self.tracking_owner.slot if self.tracking_owner else None)
                     if slot is not None and slot >= 0)
        if snap.filament_detected is not False and not any(
                self.is_valid_slot(slot) for slot in
                (snap.loaded_slot, self.path_owner)):
            return None
        operation = engine.running_operation()
        active_api = self.api.records.get(self.api.active)
        if self.api.active is not None:
            if active_api is None or not self.is_physical_slot(
                    active_api["slot"]):
                return None
            slots.add(active_api["slot"])
            recovery_slot = active_api.get("partial_recovery_slot")
            if recovery_slot is not None:
                slots.add(recovery_slot)
        if self.operation_depth and operation is None and active_api is None:
            return None
        for request in (operation, engine.pending):
            if request is None:
                continue
            participants = (request.source, request.target)
            if any(slot is not None and not isinstance(slot, int)
                   for slot in participants):
                return None
            involved = {slot for slot in participants
                        if slot is not None and slot >= 0}
            if not involved:
                return None
            slots.update(involved)
        if engine.resume_recovery is not None:
            slots.add(engine.resume_recovery.target)
        if (not slots or self.external_slot in slots
                or not all(self.is_physical_slot(slot)
                           and self._box_online(self._address_slot(slot)[0])
                           for slot in slots)):
            return None
        return slots

    def external_rfid_context(self, eventtime):
        """Eligible scan context; changes invalidate an in-flight cache read."""
        engine = self.change_engine
        stats = self.printer.lookup_object("print_stats", None)
        if (self.printer.is_shutdown() or not self.drivers_ready
                or self.pause_resume.cancel_request_pending):
            return None
        # Both consumers share the RS-485 worker but their startup protocols
        # are independent. Do not spend a side-reader scan window until both
        # have settled. The CFS print-admission stability check is separate.
        motor = self.printer.lookup_object("motor_control", None)
        motor_epoch = None
        if motor is not None:
            motor_epoch = motor.startup_completion_token()
            if motor_epoch is None:
                return None
        homing = self.printer.lookup_object("homing", None)
        check = getattr(homing, "has_active_homing_session", None)
        if callable(check) and check():
            return None
        busy = (self.operation_depth or self.api.active is not None
                or engine.running_operation() or engine.pending
                or engine.resume_recovery)
        printing = engine._is_print_active()
        if (busy or printing) and self._external_rfid_cfs_slots() is not None:
            # Metadata for an unrelated spool does not require stopping XY
            # or taking the bus from the CFS operation.
            phase = "cfs"
        elif busy:
            return None
        elif printing:
            watch = self.printer.lookup_object("print_watch", None)
            if (stats is None or stats.state != "paused" or watch is None
                    or watch.no_extrusion_prompt_active
                    or watch._paused_service(eventtime) != "motion"):
                return None
            phase = "paused"
        else:
            toolhead = self.printer.lookup_object("toolhead")
            end, now, empty = toolhead.check_busy(eventtime)
            if not empty or end > now:
                return None
            phase = "idle"
        return (phase, getattr(stats, "print_start_time", None),
                getattr(stats, "last_pause_time", None),
                self.spoolman_generation,
                self.spoolman_tokens.get(EXTERNAL_PROFILE_KEY, 0),
                self._connection_generation, motor_epoch)

    def _external_rfid_record(self, event, on_resolved):
        if self.external_rfid_context(self.reactor.monotonic()) is None:
            on_resolved("stale")
            return
        accepted = self._apply_rfid_record(
            EXTERNAL_PROFILE_KEY, event["record_ascii"], event["fields"],
            on_resolved
        )
        if not accepted:
            on_resolved("invalid")

    def _request_spoolman_profile(
        self, slot, requested_id, record, fields, on_resolved=None
    ):
        slot_key = self._runtime_slot_key(slot)
        display_slot = self._runtime_slot(slot_key)
        token = self.spoolman_tokens.get(slot_key, 0) + 1
        self.spoolman_tokens[slot_key] = token
        # A tag is detected before its linked material/color is resolved.
        # An automatic replacement must not trust an older slot profile.
        self.spoolman_unresolved.add(slot_key)
        generation = self.spoolman_generation
        external_context = None
        if slot_key == EXTERNAL_PROFILE_KEY:
            external_context = self.external_rfid_context(
                self.reactor.monotonic())
        self._info(
            self.gcode,
            "%s: RFID spool ID %d, fetching from Spoolman"
            % (self.slot_label(display_slot), requested_id),
        )

        def worker():
            try:
                spool = _fetch_spoolman_spool(requested_id)
            except Exception:
                spool = None

            def resolve(eventtime):
                display_slot = self._runtime_slot(slot_key)
                if (
                    generation != self.spoolman_generation
                    or self.spoolman_tokens.get(slot_key) != token
                ):
                    self._info(
                        self.gcode,
                        "%s: Spoolman ID %d result discarded; slot changed"
                        % (self.slot_label(display_slot), requested_id),
                    )
                    return "stale"

                if not self.is_valid_slot(display_slot):
                    return "stale"
                if slot_key == EXTERNAL_PROFILE_KEY:
                    if (external_context is None or external_context !=
                            self.external_rfid_context(eventtime)):
                        return "stale"
                elif self.slot_print_edit_blocker(display_slot):
                    return "stale"

                try:
                    spool_id = int(spool["id"])
                except (KeyError, TypeError, ValueError):
                    spool_id = None
                filament = (
                    spool.get("filament") if isinstance(spool, dict) else None
                )
                filament = filament if isinstance(filament, dict) else {}
                material = str(filament.get("material") or "").strip().upper()
                color = self._normal_color(filament.get("color_hex"))
                if spool_id != requested_id or not material or color is None:
                    applied = self._apply_rfid_profile(slot_key, fields)
                    if applied is None:
                        raw_code = self._clean_rfid(
                            fields.get("mat_id")
                        ).upper()
                        code, _resolved = self._resolve_rfid(raw_code)
                        self._record_unknown_rfid(
                            slot_key, code, raw_code, record, fields
                        )
                    self._info(
                        self.gcode,
                        "%s: Spoolman ID %d unavailable or incomplete; %s"
                        % (
                            self.slot_label(display_slot),
                            requested_id,
                            (
                                "RFID %s applied"
                                % self._profile_summary(applied)
                                if applied is not None
                                else "RFID mapping required"
                            ),
                        ),
                    )
                    return "applied" if applied is not None else "unmapped"
                if (slot_key == EXTERNAL_PROFILE_KEY
                        and (external_context[0] == "cfs"
                             or self.change_engine._is_print_active())):
                    # Spoolman links are unique: never unlink a spool from
                    # an assigned print slot or an active physical operation.
                    locked = (self._external_rfid_cfs_slots()
                              if external_context[0] == "cfs"
                              else self._print_locked_slots())
                    candidates = (self.physical_slots if locked is None
                                  else locked)
                    if any(self.is_physical_slot(other)
                           and self.profile(other)["spoolman_id"] == spool_id
                           for other in candidates):
                        self._warn(
                            "Side RFID: Spoolman ID %d is assigned to "
                            "the current filament operation or print"
                            % spool_id)
                        return "locked"
                vendor = filament.get("vendor")
                vendor = vendor if isinstance(vendor, dict) else {}
                reserve = self._clean_rfid(fields.get("reserve")).upper()
                profile = {
                    "spoolman_id": spool_id,
                    "material": material,
                    "color": color,
                    "brand": str(vendor.get("name") or "").strip(),
                    "name": str(filament.get("name") or "").strip(),
                    "rfid_reserve": reserve,
                }
                if slot_key == EXTERNAL_PROFILE_KEY:
                    profile["rfid_identified"] = True
                self._ensure_material(material)
                self.set_profile(slot_key, profile)
                self.unknown_rfid.pop(slot_key, None)
                raw_code = self._clean_rfid(fields.get("mat_id")).upper()
                code, resolved = self._resolve_rfid(raw_code)
                summary = self._profile_summary(profile)
                if resolved:
                    message = "Spoolman ID %d %s applied" % (spool_id, summary)
                else:
                    message = (
                        "unknown RFID code %s resolved via Spoolman ID %d: %s"
                        % (code, spool_id, summary)
                    )
                self._info(
                    self.gcode,
                    "%s: %s" % (self.slot_label(display_slot), message),
                )
                if (self.snapshot.loaded_slot == display_slot and not (
                        slot_key == EXTERNAL_PROFILE_KEY
                        and self.change_engine._is_print_active())):
                    self.activate_spool(display_slot)
                return "applied"

            def complete(eventtime):
                outcome = "failed"
                try:
                    outcome = resolve(eventtime)
                except (BoxError, OSError) as exc:
                    self._warn("RFID metadata could not be saved: %s" % exc)
                    _klog("RFID metadata failed", level=logging.exception)
                finally:
                    if (outcome == "applied"
                            and generation == self.spoolman_generation
                            and self.spoolman_tokens.get(slot_key) == token):
                        self.spoolman_unresolved.discard(slot_key)
                    if on_resolved is not None:
                        on_resolved(outcome)

            self.reactor.register_async_callback(complete)

        threading.Thread(
            target=worker, name="box-spoolman-rfid", daemon=True
        ).start()

    # ------------------------------------------------------------------
    # User-facing diagnostics
    # ------------------------------------------------------------------

    def cmd_debug(self, gcmd):
        raw = bool(gcmd.get_int("RAW", 0, minval=0, maxval=1))
        self._info(gcmd, "=== BOX DEBUG DUMP ===")
        self._info(
            gcmd,
            "drivers=%s known=%s errors=%s"
            % (
                sorted(self.drivers),
                sorted(self.store.known_addresses),
                list(self.address_errors) or "none",
            ),
        )
        self._info(
            gcmd,
            "operation_depth=%d tracking=%s path=%s runout=%s origin=%s"
            " tail=%s faults=%d"
            % (
                self.operation_depth,
                self.tracking_owner,
                self.path_owner,
                self.runout_active,
                self.runout_origin,
                self.tail_slot,
                self.fault_generation,
            ),
        )
        try:
            live = self.read_live_state(include_topology=True, strict=False)
            self._info(
                gcmd,
                "live loaded=%s present=0x%04x tracking=%s"
                % (live.loaded_slot, live.slot_mask, live.tracking),
            )
            if live.conflict:
                self._info(
                    gcmd,
                    "conflict lanes=0x%04x: %s"
                    % (live.loaded_mask, live.conflict),
                )
            self._info(
                gcmd,
                "sensor=%s sensor_error=%s cut_sensor=%s"
                % (
                    live.filament_detected,
                    live.filament_sensor_error,
                    self.get_cut_sensor_state(),
                ),
            )
            self._info(
                gcmd,
                "status=%s state=%s temp=%sC humidity=%s%%"
                % (
                    box_protocol.status_name(live.status_code),
                    box_protocol.state_name(live.state_code),
                    live.temp_c,
                    live.humidity_pct,
                ),
            )
        except Exception as exc:
            self._info(gcmd, "live state FAILED: %s" % exc)

        self._info(
            gcmd,
            "hotend=%s feed_pending=%s"
            % (
                self.hotend_filament(),
                self._runtime_slot(self.store.setting("hotend_feed_pending")),
            ),
        )
        self._info(gcmd, "change=%s" % self.change_engine.debug_status())
        self._info(gcmd, "clog=%s" % self._clog_status())
        for address, driver in sorted(self.drivers.items()):
            self._info(
                gcmd,
                "--- Box %d (slot indices %d-%d) ---"
                % (
                    address,
                    self._global_slot(address, 0),
                    self._global_slot(address, 3),
                ),
            )
            queries = (
                ("slots", driver.query_slot_mask),
                ("hub", driver.query_hub_mask),
                ("buffer", driver.query_buffer),
                ("encoder", driver.query_encoder),
                ("state", driver.query_box_state),
                ("rfid", driver.query_rfid_records),
                ("remaining", driver.query_rfid_remaining),
            )
            for label, query in queries:
                try:
                    reply = query(timeout=0.5)
                    if reply is None:
                        detail = "NO RESPONSE"
                    elif label == "state" and reply.slot_events is not None:
                        detail = "status=%s events=%s" % (
                            box_protocol.status_name(reply.status),
                            reply.slot_events,
                        )
                    elif label == "state":
                        detail = "status=%s state=%s temp=%s humidity=%s" % (
                            box_protocol.status_name(reply.status),
                            box_protocol.state_name(reply.box_state),
                            reply.temp_c,
                            reply.humidity_pct,
                        )
                    elif label == "rfid":
                        detail = "status=%s records=%s" % (
                            box_protocol.status_name(reply.status),
                            reply.records,
                        )
                    elif label == "remaining":
                        detail = "status=%s values=%s" % (
                            box_protocol.status_name(reply.status),
                            reply.values,
                        )
                    else:
                        detail = "status=%s value=%s" % (
                            box_protocol.status_name(reply.status),
                            reply.value,
                        )
                    if raw and reply is not None:
                        detail += " raw=" + reply.raw.hex()
                except Exception as exc:
                    detail = "FAILED: %s" % exc
                self._info(gcmd, "%s: %s" % (label, detail))
        if self.unknown_rfid:
            for slot, item in sorted(
                self.unknown_rfid.items(),
                key=lambda entry: self._runtime_slot(entry[0]),
            ):
                self._info(
                    gcmd,
                    "unknown RFID in %s CODE=%s"
                    % (
                        self.slot_label(self._runtime_slot(slot)),
                        item["code"],
                    ),
                )
                self._info(
                    gcmd, "map: %s" % self._rfid_map_command(item["code"])
                )
        else:
            self._info(gcmd, "unknown RFID: none")
        self._info(gcmd, "=== END DEBUG DUMP ===")

    def _info(self, responder, message):
        responder.respond_info(str(message))

    def _warn(self, message):
        for line in str(message).splitlines():
            self.gcode.respond_raw("!! " + line)

    # ------------------------------------------------------------------
    # Box-owned cutter, cleaning, and wastebin motion
    # ------------------------------------------------------------------

    def _cut_sensor_callback(self, eventtime, state):
        self.cut_sensor_state = bool(state)

    @contextmanager
    def part_fan_override(self, speed, restore=None):
        fan = self.printer.lookup_object("fan")
        saved = fan.get_status(self.reactor.monotonic())["speed"]
        restore = saved if restore is None else restore
        def set_speed(value):
            fan.fan.set_speed_from_command(max(0.0, min(float(value), 1.0)))
        try:
            set_speed(speed)
            yield set_speed
        finally:
            set_speed(restore)

    def _zone(self):
        return self.service_zone

    @contextmanager
    def _clean_motion(self, name):
        with saved_motion(self.printer, self.gcode, name):
            set_service_motion(
                self.gcode,
                CLEAN_LIMIT_VELOCITY,
                CLEAN_LIMIT_ACCEL,
                CLEAN_MINIMUM_CRUISE_RATIO,
                CLEAN_LIMIT_SCV,
            )
            yield

    @staticmethod
    def _wipe_phase():
        """Random zig-zag phase, so the turnarounds don't land on the same
        spots of the pad every clean."""
        return random.uniform(0.0, 2.0 * math.pi)

    def _exit_chute(self, zone):
        # Reverse the approach to clear the scraper before moving forward.
        zone.service_move(x=self.wastebin_approach_x,
                          velocity=self.clean_velocity)
        zone.service_move(y=self.wastebin_approach_y,
                          velocity=self.clean_velocity)

    def nozzle_clean(self, scrub_pad=True, *, exit_chute=False, shake=False):
        toolhead = self.printer.lookup_object("toolhead")
        zone = self._zone()
        with self._clean_motion("_box_clean_limits"):
            self.move_to_wastebin()
            self.gcode.respond_info("Cleaning the nozzle.")
            if self.clean_brush_y is not None:
                self._wipe_chute_and_brush(zone, scrub_pad, shake)
                if exit_chute:
                    self._exit_chute(zone)
                toolhead.wait_moves()
                return
            left = self.clean_pad_left_x
            right = self.clean_pad_right_x
            front = self.clean_pad_front_y
            back = self.wastebin_y
            y_steps = max(
                1, int(round((back - front) / CLEAN_SERPENTINE_Y_STEP))
            )
            center_x = (left + right) / 2.0
            amplitude_x = (right - left) / 2.0
            segments = y_steps * 8
            zone.service_move(y=back, velocity=self.travel_velocity)
            zone.service_move(x=left, velocity=self.clean_velocity)
            for index in range(CLEAN_SCRAPER_PASSES):
                zone.service_move(
                    x=self.wastebin_x, velocity=self.clean_velocity
                )
                if shake and index == 0:
                    self._shake_over_chute(zone)
                zone.service_move(x=left, velocity=self.clean_velocity)
            if not scrub_pad:
                self.move_to_wastebin(announce=False)
                toolhead.wait_moves()
                return
            # The scraper leaves the nozzle at the left edge; slide along the
            # back row to wherever this clean's zig-zag starts.
            phase = self._wipe_phase()
            zone.service_move(
                x=center_x + amplitude_x * math.cos(phase),
                velocity=self.clean_velocity,
            )
            for pass_index in range(self.clean_pad_passes):
                direction = -1.0 if (pass_index * y_steps) % 2 else 1.0
                for index in range(1, segments + 1):
                    progress = index / float(segments)
                    x = center_x + direction * amplitude_x * math.cos(
                        math.pi * y_steps * progress + phase
                    )
                    y = back + (front - back) * progress
                    zone.service_move(x=x, y=y, velocity=self.clean_velocity)
                zone.service_move(x=center_x, velocity=self.clean_velocity)
                zone.service_move(y=back, velocity=self.clean_velocity)
            self.move_to_wastebin(announce=False)
            toolhead.wait_moves()

    def _shake_over_chute(self, zone):
        """Drop a loose strand with hard reversals at the purge position.

        This stays on the wastebin row, inside the stroke every scraper pass
        makes. It moves in X only because the flapper must not be pushed in Y.
        The raised limits end with the shake. The velocity limit also stops
        M220 from speeding it up. The caller wipes across the scraper
        afterwards."""
        limits = self.printer.lookup_object("configfile").get_status(
            self.reactor.monotonic())["settings"]["printer"]
        velocity = min(CLEAN_SHAKE_VELOCITY, limits["max_velocity"])
        # The legacy serpentine wipe uses the pad's left edge for its stroke.
        right = min(self.wastebin_x + CLEAN_SHAKE_WIDTH,
                    self.clean_chute_right_x)
        if self.clean_brush_y is None:
            right = min(right, self.clean_pad_left_x)
        if right <= self.wastebin_x:
            raise BoxError("No room to shake within the scraper stroke")
        # Start every shake from the purge position at the cleaning speed.
        zone.service_move(x=self.wastebin_x, velocity=self.clean_velocity)
        with saved_motion(self.printer, self.gcode, "_box_shake_limits"):
            set_service_motion(
                self.gcode, velocity, limits["max_accel"], 0.0,
                CLEAN_LIMIT_SCV,
            )
            for _index in range(CLEAN_SHAKE_ROUND_TRIPS):
                zone.service_move(
                    x=right, velocity=velocity * 60.0)
                zone.service_move(x=self.wastebin_x, velocity=velocity * 60.0)

    def _wipe_chute_and_brush(self, zone, scrub_pad, shake=False):
        right = self.clean_chute_right_x
        velocity = self.clean_velocity
        zone.service_move(x=right, y=self.wastebin_y, velocity=velocity)
        zone.service_move(x=self.clean_chute_left_x, velocity=velocity)
        if shake:
            # The first scraper pass has parted the strand from the purged
            # blob. Drop it before it can be dragged onto the pad.
            self._shake_over_chute(zone)
        if scrub_pad:
            # Creality Print uses two 4 mm radius circles in opposite
            # directions. Segment them through service_move so they use
            # the same rear-zone routing as the rest of the wipe.
            for start_x, inward in (
                (self.clean_pad_left_x, 1), (self.clean_pad_right_x, -1)
            ):
                zone.service_move(
                    x=start_x, y=self.clean_brush_y, velocity=velocity
                )
                for step in range(1, 25):
                    angle = math.tau * step / 24
                    zone.service_move(
                        x=start_x + inward * 4.0 * (1.0 - math.cos(angle)),
                        y=self.clean_brush_y + 4.0 * math.sin(angle),
                        velocity=velocity,
                    )
        for _index in range(CLEAN_SCRAPER_PASSES):
            zone.service_move(x=right, y=self.wastebin_y, velocity=velocity)
            zone.service_move(x=self.wastebin_x, velocity=velocity)

    def flush_clean_snap(
        self, fan_after=None, final_chunk=True, scrub_intermediate=True
    ):
        # The final wipe can keep a longer cooling dwell even when an
        # intermediate blob releases reliably with a shorter pulse.
        dwell = self.snap_fan_dwell_ms
        if not final_chunk and self.intermediate_release_dwell_ms is not None:
            dwell = self.intermediate_release_dwell_ms
        toolhead = self.printer.lookup_object("toolhead")
        toolhead.wait_moves()
        self.gcode.run_script_from_command(
            "SAVE_GCODE_STATE NAME=_box_snap_clean"
        )
        try:
            with self.part_fan_override(
                self.snap_fan_speed, restore=fan_after
            ) as set_fan_speed:
                self.gcode.run_script_from_command(
                    "G4 P%d" % dwell
                )
                self.gcode.run_script_from_command("M83\nM220 S100\nM221 S100")
                self.gcode.run_script_from_command(
                    "G1 E-%.1f F%.0f"
                    % (SNAP_RETRACT_MM, self.retract_velocity)
                )
                toolhead.wait_moves()
                # Cool the blob at full speed, then lower the airflow for
                # release across the scraper. The fan guard restores the
                # caller's requested speed after the wipe (including full
                # cooling before a lower final print temperature).
                set_fan_speed(min(self.snap_fan_speed, SNAP_WIPE_FAN_SPEED))
                # Automatic shaking belongs only to the final purge chunk.
                self.nozzle_clean(
                    scrub_pad=final_chunk or (
                        scrub_intermediate and self.scrub_between_purge_chunks
                    ),
                    exit_chute=final_chunk,
                    shake=final_chunk and self.clean_shake,
                )
                toolhead.wait_moves()
        finally:
            self.gcode.run_script_from_command(
                "RESTORE_GCODE_STATE NAME=_box_snap_clean MOVE=0"
            )

    def move_to_wastebin(self, *, announce=True):
        toolhead = self.printer.lookup_object("toolhead")
        homed = toolhead.get_status(self.reactor.monotonic()).get(
            "homed_axes", ""
        )
        sequence = self.printer.lookup_object("k2_homing_sequence", None)
        if sequence is not None:
            sequence.ensure_service_clearance()
        # Cleaning may run inside HOME_IF_NEEDED during Z homing.
        if "x" not in homed or "y" not in homed:
            self.gcode.run_script_from_command("HOME_IF_NEEDED AXIS=XY")
        zone = self._zone()
        position = zone.service_position()
        if (
            abs(position[0] - self.wastebin_x) < 1.0e-6
            and abs(position[1] - self.wastebin_y) < 1.0e-6
        ):
            return
        if announce:
            self.gcode.respond_info("Moving the toolhead to the waste bin.")
        with self._clean_motion("_box_wastebin_limits"):
            # The flapper must be struck in X. It reaches forward to about
            # Y355 left of about X140, so stage diagonally at the approach
            # point (clear at any X), climb Y in the clear X column, then
            # make the X stroke. Already at wastebin Y, only the X stroke is
            # needed. Like every flapper or pad contact, the stroke uses
            # clean_velocity.
            if abs(position[1] - self.wastebin_y) >= 1.0e-6:
                approach_x = self.wastebin_approach_x
                if abs(position[0] - approach_x) >= 1.0e-6:
                    zone.service_move(
                        x=approach_x,
                        y=self.wastebin_approach_y,
                        velocity=self.travel_velocity,
                    )
                zone.service_move(
                    y=self.wastebin_y, velocity=self.travel_velocity
                )
            zone.service_move(x=self.wastebin_x, velocity=self.clean_velocity)

    def filament_retry_motion(self, message):
        toolhead = self.printer.lookup_object("toolhead")
        homed = toolhead.get_status(self.reactor.monotonic()).get(
            "homed_axes", ""
        )
        if "x" not in homed or "y" not in homed:
            return False
        self._info(self.gcode, message)
        zone = self._zone()
        with self._clean_motion("_box_filament_retry"):
            self.move_to_wastebin()
            for move in self.filament_retry_moves:
                zone.service_move(velocity=self.travel_velocity, **move)
            self.move_to_wastebin()
            toolhead.wait_moves()
        return True

    def cut_filament(self, force=False):
        detected, sensor_error = self.get_filament_sensor_state()
        if not force and sensor_error is None and not detected:
            self._info(self.gcode, "No filament loaded; skipping cut")
            return False
        if not force and sensor_error is not None:
            raise BoxError("Printhead filament sensor is unavailable: %s"
                           % sensor_error)
        if self.cut_x is None:
            raise BoxError("cut_pos_x is not defined in [box]")

        toolhead = self.printer.lookup_object("toolhead")
        zone = self._zone()
        with saved_motion(self.printer, self.gcode, "_box_cut_limits"):
            sequence = self.printer.lookup_object("k2_homing_sequence", None)
            guarded = (sequence is not None
                       and sequence.ensure_service_clearance())
            lifted_z = None if guarded else self._lift_for_cut(toolhead)
            try:
                self.gcode.run_script_from_command("HOME_IF_NEEDED AXIS=XY")
                with zone.widened_x_min(self.cut_x - 5.0):
                    set_service_motion(
                        self.gcode,
                        CUT_LIMIT_VELOCITY,
                        self.cut_accel,
                        CUT_LIMIT_CRUISE,
                        CUT_LIMIT_SCV,
                    )
                    self._cut_strokes(toolhead, zone)
            finally:
                if lifted_z is not None:
                    try:
                        self.gcode.run_script_from_command("G90")
                        self.gcode.run_script_from_command(
                            "G0 Z%.3f F%.0f" % (lifted_z, self.z_velocity)
                        )
                        toolhead.wait_moves()
                    except Exception:
                        _klog(
                            "failed restoring cut Z", level=logging.exception
                        )
                        raise
        return True

    def _cut_strokes(self, toolhead, zone):
        zone.service_move(
            x=self.pre_cut_x, y=self.cut_y, velocity=self.travel_velocity
        )
        toolhead.wait_moves()
        if not self.get_cut_sensor_state():
            raise BoxError("Cut sensor is not in standby")

        self._info(self.gcode, "Cutting filament")
        returned = False
        for attempt in range(3):
            if attempt:
                self._info(self.gcode, "Cut retry %d/3" % (attempt + 1))
            zone.service_move(x=self.cut_x, velocity=self.cut_velocity)
            toolhead.wait_moves()
            zone.service_move(x=self.pre_cut_x, velocity=self.travel_velocity)
            toolhead.wait_moves()
            self._wait_cut_return(1.0)
            self._cut_extruder_jog(
                toolhead, -CUT_POST_RETRACT_MM, self.retract_velocity
            )
            if self._wait_cut_return(CUT_RETURN_WAIT):
                returned = True
                break
            if attempt < 2:
                self._cut_extruder_jog(
                    toolhead, CUT_POST_RETRACT_MM, self.retract_velocity
                )
                self.reactor.pause(self.reactor.monotonic() + CUT_RETRY_SETTLE)

        if not returned:
            raise BoxError("Cutter did not return to standby after 3 attempts")

    def _lift_for_cut(self, toolhead):
        status = toolhead.get_status(self.reactor.monotonic())
        if "z" not in status.get("homed_axes", ""):
            return None
        current = toolhead.get_position()[2]
        if current >= CUT_SAFE_Z:
            return None
        gcode_move = self.printer.lookup_object("gcode_move")
        gcode_z = gcode_move.get_status()["gcode_position"][2]
        clearance_z = gcode_z + CUT_SAFE_Z - current
        self.gcode.run_script_from_command("G90")
        self.gcode.run_script_from_command(
            "G0 Z%.3f F%.0f" % (clearance_z, self.z_velocity)
        )
        toolhead.wait_moves()
        return gcode_z

    def _wait_cut_return(self, timeout):
        deadline = self.reactor.monotonic() + timeout
        while self.reactor.monotonic() < deadline:
            if self.get_cut_sensor_state():
                return True
            self.reactor.pause(self.reactor.monotonic() + 0.05)
        return False

    def _cut_extruder_jog(self, toolhead, distance, feed):
        extruder = self.printer.lookup_object("extruder")
        temperature = extruder.get_heater().get_status(
            self.reactor.monotonic())["temperature"]
        if temperature <= 170:
            return False
        self.gcode.run_script_from_command("G92 E0")
        self.gcode.run_script_from_command("G1 E%.4f F%.0f" % (distance, feed))
        toolhead.wait_moves()
        return True

    def pause_print(
        self,
        synchronous=False,
        skip_retract_wipe=False,
        release_extruder=False,
        after_pause=None,
    ):
        if self.pause_resume.cancel_request_pending:
            return False
        if synchronous:
            if not self.pause_resume.is_paused:
                command = (
                    "PAUSE SKIP_RETRACT_WIPE=1"
                    if skip_retract_wipe
                    else "PAUSE"
                )
                self.gcode.run_script_from_command(command)
            if self.pause_resume.is_paused and after_pause is not None:
                after_pause()
            return self.pause_resume.is_paused
        script = "PAUSE"
        if release_extruder:
            # The nozzle is empty and the user pulls the filament out by
            # hand, so nothing is retracted and the gears are let go.
            script = (
                "PAUSE SKIP_RETRACT_WIPE=1\n"
                "SET_STEPPER_ENABLE STEPPER=extruder ENABLE=0"
            )
        return self.pause_resume.request_fault_pause(script, after_pause)

    def _clear_runout_state(self):
        self._runout_refill = None
        self.runout_active = False
        self.runout_origin = None
        self.runout_key = None

    # ------------------------------------------------------------------
    # Runout tail (see TAIL_SETTING)
    # ------------------------------------------------------------------

    @property
    def tail_slot(self):
        key = self.store.setting(TAIL_SETTING)
        if key is None:
            return None
        for slot in self.physical_slots:
            if self._profile_key(slot) == key:
                return slot
        return None

    def _note_tail(self, slot, ran_out_now=False):
        key = self._profile_key(slot)
        saved = self.store.setting(TAIL_SETTING)
        if saved != key:
            self.store.set_setting(TAIL_SETTING, key)
            self.tail_baseline = None
            # Only a runout seen as it happened starts with a full tail; a
            # tail saved under another key is an older one renamed.
            self.tail_travel = 0.0 if ran_out_now and saved is None else None

    def _forget_tail(self):
        self.store.clear_settings(TAIL_SETTING)
        self.tail_baseline = None
        self.tail_travel = None

    def _printhead_cleared(self):
        """The printhead sensor's own edge, so no poll can miss it."""
        tail = self.tail_slot
        self._forget_tail()
        if tail is not None and self.path_owner == tail:
            self.path_owner = None
        self.change_engine.printhead_cleared()

    def _restore_tail(self, detected, loaded):
        if self.store.setting(TAIL_SETTING) is None:
            return
        if detected is False:
            self._forget_tail()
            return
        tail = self.tail_slot
        if tail is None or not detected:
            return
        if self.path_owner is None and loaded < 0:
            # After a restart the CFS reports nothing loaded for a tail.
            self.path_owner = tail
        if self.path_owner == tail and not self.runout_active:
            self.runout_active = True
            self.runout_origin = tail
            self.runout_key = (
                self._address_slot(tail)[0],
                self.tracking_epoch,
            )

    def snapped_slot(self, live):
        """The loaded slot when only a broken-off piece is left of it.

        The CFS still sees filament in the slot's hub lane, but the slot's
        inlet and the printhead sensor see none. The CFS refuses to pull that
        piece back and the extruder cannot reach it.
        """
        if live.filament_detected is not False:
            return None
        return self._inlet_dark(live)

    def _inlet_dark(self, live):
        """The loaded slot when its own inlet reads empty, else None.

        Only a box that answers and has a presence reading counts.
        """
        slot = live.loaded_slot
        if not self.is_physical_slot(slot) or live.slot_mask & (1 << slot):
            return None
        address, _local = self._address_slot(slot)
        if not self._box_online(address) or address not in self.rfid_presence:
            return None
        return slot

    def _snapped_text(self, slot):
        _address, local = self._address_slot(slot)
        return (
            "Filament snapped",
            "A piece of slot %d's filament is stuck between the slot and "
            "the hub. Pull it out by hand." % (local + 1),
        )

    def _snapped_detail(self, slot):
        return "%s. %s" % self._snapped_text(slot)

    def _watch_snapped(self, live):
        current = self.snapped
        if current is not None:
            address = self._address_slot(current)[0]
            if self._box_online(address) and address not in (
                self.box_replies or {}
            ):
                return  # One missed reply says nothing about the piece.
        slot = self.snapped_slot(live)
        if slot is not None and slot != self.snapped:
            self._warn(
                "Box %d: %s"
                % (self._address_slot(slot)[0], self._snapped_detail(slot))
            )
        self.snapped = slot

    def _snapped_in_retract(self, address, driver, local):
        """After a retract that never cleared the hub: did the filament snap?

        The inlet is dark but the slot's hub lane still sees filament.
        """
        bit = 1 << local
        try:
            inlet = self._query_presence(address, driver)
            hub = driver.query_hub_mask(timeout=0.5)
        except Exception as exc:
            _klog(
                "box %d snap check failed: %s",
                address,
                exc,
                level=logging.warning,
            )
            return False
        ok = box_protocol.STATUS_OK
        return bool(
            inlet is not None
            and inlet.status == ok
            and hub is not None
            and hub.status == ok
            and not (inlet.value or 0) & bit
            and (hub.value or 0) & bit
        )

    def tail_loaded(self, live, note=True):
        """True when the loaded filament is a tail.

        A loaded slot with an empty inlet is one as well: the CFS refuses to
        pull that back. note=False only asks, saving nothing.
        """
        slot = live.loaded_slot
        if not self.is_physical_slot(slot):
            return False
        if self.tail_slot == slot:
            return True
        if not live.filament_detected or self._inlet_dark(live) is None:
            return False
        if note:
            self._note_tail(slot)
        return True

    def tail_budget(self):
        """Extruder travel left before a tail must have run out.

        Counted from when this session first saw the tail. At zero the
        loaded filament cannot be that tail, so it is dropped.
        """
        tail = self.tail_slot
        if tail is None:
            return 0.0
        mcu = self.printer.lookup_object("mcu")
        extruder = self.printer.lookup_object("toolhead").get_extruder()
        position = extruder.find_past_position(
            mcu.estimated_print_time(self.reactor.monotonic())
        )
        if self.tail_baseline is None:
            self.tail_baseline = position
        travel = position - self.tail_baseline
        if self.tail_travel is not None:
            self.tail_travel = travel
        remaining = TAIL_MAX_MM - travel
        if remaining > 0.0:
            return remaining
        self.drop_tail()
        return 0.0

    def tail_ejection_budget(self):
        """Bound an identified tail's ejection, independent of load estimates.

        Load samples need not cover the whole inlet-to-printhead path.
        The printhead switch determines when ejection is complete.
        """
        return TAIL_MAX_MM if self.tail_slot is not None else 0.0

    def tail_remaining(self):
        """Roughly how much tail is still to come, in mm, or None.

        Known only for a runout this session saw happen, on a box whose load
        path length is known.
        """
        tail = self.tail_slot
        if tail is None or self.tail_travel is None:
            return None
        length = self.path_length(self._address_slot(tail)[0])
        if length is None:
            return None
        return int(round(max(0.0, length - self.tail_travel)))

    def drop_tail(self, ejection_failed=False):
        """Stop treating the loaded filament as a tail; it reads as External."""
        tail = self.tail_slot
        if tail is None:
            return
        self._forget_tail()
        if self.path_owner == tail:
            self.path_owner = None
        self._release_box(self._address_slot(tail)[0])
        self._clear_runout_state()
        self.clear_active_spool(tail)
        self.last_loaded_slot = self.external_slot
        if ejection_failed:
            reason = "still detected after the allowed tail ejection distance"
        else:
            reason = "did not run out within %.0f m" % (TAIL_MAX_MM / 1000.0)
        self._info(
            self.gcode,
            "%s leftover filament %s; treating the loaded filament as the "
            "external spool" % (self.slot_label(tail), reason),
        )

    def release_tail(self, slot):
        """Idle the tail's box so its hub feeds nothing in behind the tail."""
        with self._operation():
            if not self._release_box(self._address_slot(slot)[0]):
                raise BoxError("Unable to confirm CFS tail feed is idle")

    @contextmanager
    def tail_ejection_feed(self, slot, fault_generation):
        """Temporarily cooperate with the old, empty CFS lane only."""
        with self._operation():
            driver, address, local = self._driver_for_slot(slot)
            connection = self._connection_generation
            bit = 1 << local
            armed = False

            def check_connection():
                self.check_operation_abort(fault_generation)
                if (connection != self._connection_generation
                        or self.drivers.get(address) is not driver):
                    raise BoxError("CFS changed during tail ejection")

            def inlet_mask():
                check_connection()
                reply = self._require_reply(
                    self._query_presence(address, driver),
                    "check tail inlet")
                check_connection()
                if reply.value is None:
                    raise BoxError("CFS tail inlet state is unknown")
                return reply.value

            def check_feed():
                check_connection()
                if armed and inlet_mask() & bit:
                    raise BoxError("CFS tail inlet was refilled during purge")
                for unit, unit_driver in sorted(self.drivers.items()):
                    reply = self._query_box_snapshot(unit, unit_driver, False)
                    check_connection()
                    if unit != address:
                        if (reply is not None and reply is not _DRAINING
                                and reply.downstream_mask):
                            raise BoxError("Another CFS occupied the tail path")
                        continue
                    if reply is _DRAINING:
                        raise BoxError("CFS tail feed state is unverified")
                    reply = self._require_reply(
                        reply, "verify tail feed",
                        allowed=(box_protocol.STATUS_OK,
                                 box_protocol.STATUS_RUNOUT))
                    if (reply.downstream_mask not in (0, bit)
                            or reply.box_state == box_protocol.BOX_STATE_ERROR):
                        raise BoxError(
                            "CFS tail feed path changed during purge")

            try:
                check_connection()
                if self.filament_detected():
                    live = self.read_live_state(include_topology=False)
                    check_connection()
                    if live.filament_detected is not False and (
                            live.loaded_slot != slot or self.tail_slot != slot
                            or live.filament_detected is not True):
                        raise BoxError("CFS tail path changed before purge")
                    # A refilled inlet must not feed a replacement behind
                    # the uncleared tail.
                    if (live.filament_detected is True
                            and not inlet_mask() & bit
                            and self.filament_detected()):
                        # PRINT for the original empty lane lets its drive
                        # cooperate while the toolhead draws out the tail.
                        # Do not create a new steady-print tracking owner.
                        self._require_reply(
                            self._native_mutation(address, 1 << local,
                                                  driver.set_tracking,
                                                  local, timeout=1.0),
                            "enable CFS tail feed")
                        armed = True
                yield check_feed
                check_connection()
                self.finish_tail(slot)
            except BaseException:
                # A lost acknowledgement can still have changed the box
                # mode. Always attempt to idle the same connected unit.
                if (connection != self._connection_generation
                        or self.drivers.get(address) is not driver
                        or not self._release_box(address)):
                    _klog("Unable to confirm CFS tail feed stopped",
                          level=logging.warning)
                raise

    def finish_tail(self, slot):
        """The tail has left the printhead; its path is empty."""
        with self._operation():
            self.release_tail(slot)
            live = self.read_live_state(include_topology=False)
            if live.filament_detected is not False:
                raise BoxError("The printhead sensor still detects filament")
            self._clear_runout_state()
            self.clear_hotend_feed_pending(slot)

    def _release_box(self, address):
        """Return a CFS that feeds nothing to idle, clearing its error.

        The host stops tracking it either way. A busy box is prefeeding and
        the poll releases it later.
        """
        self._clear_tracking_owner(address)
        driver = self.drivers.get(address)
        if driver is None:
            return False
        try:
            reply = self._stop_tracking_wire(driver, address)
        except Exception as exc:
            _klog(
                "box %d release failed: %s",
                address,
                exc,
                level=logging.warning,
            )
            return False
        return reply is not None and reply.status == box_protocol.STATUS_OK

    def _stop_tracking_wire(self, driver, address):
        """Mark only the exact stop command, including normal motion cleanup."""
        if getattr(self, "_transport_release_address", None) is not None:
            raise BoxError("Another CFS stop is already pending")
        self._authority_transition("operation")
        self._transport_release_address = address
        try:
            self._authority_commit("operation")
            self.printer.send_event("box:operation_started")
            return self._native_mutation(
                address, 0, driver.set_tracking, None, timeout=1.0)
        finally:
            try:
                self._authority_transition("operation")
            finally:
                self._transport_release_address = None
                self._authority_commit("operation")
                self.printer.send_event("box:operation_ended")

    def _release_unused_boxes(self):
        """Idle every box left in an error or print state off the path.

        In either state a CFS starts no prefeed or RFID read for a spool
        that is inserted, and shows its error until something clears it.
        """
        path_address = (
            None
            if self.path_owner is None
            else self._address_slot(self.path_owner)[0]
        )
        snapshot = self.snapshot
        if (path_address in self._state_defer_since
                or path_address in self._state_fenced):
            # Do not issue even background stop commands while the retained
            # feeding owner's state is unknown; ownership is not proven.
            return
        for address, reply in sorted((self.box_replies or {}).items()):
            if (self.operation_depth or not self.drivers_ready
                    or self.snapshot is not snapshot):
                return
            if address != path_address and reply.box_state in (
                box_protocol.BOX_STATE_PRINT,
                box_protocol.BOX_STATE_ERROR,
            ):
                self._release_box(address)

    def _report_tail_after_print(self, completed):
        tail = self.tail_slot
        if tail is None or (completed and self.unload_after_print_enabled):
            return
        self._info(
            self.gcode,
            "%s ran out and its leftover filament is still loaded. The next "
            "print will use it or purge it. To pull it out by hand, run "
            "BOX_UNLOAD MANUAL=1"
            % self.slot_label(tail),
        )

    def _set_tracking_owner(self, address, slot, renew=False):
        owner = self.tracking_owner
        if (
            not renew
            and owner is not None
            and owner.address == address
            and owner.slot == slot
        ):
            return owner
        self.tracking_epoch += 1
        owner = TrackingOwner(int(address), int(slot), self.tracking_epoch)
        self.tracking_owner = owner
        self.path_owner = owner.slot
        self.fault_episodes.pop(owner.address, None)
        self._clear_runout_state()
        return owner

    def _clear_tracking_owner(self, address=None, clear_runout=False):
        owner = self.tracking_owner
        if owner is not None and (address is None or owner.address == address):
            self.tracking_epoch += 1
            self.tracking_owner = None
            self.fault_episodes.pop(owner.address, None)
        if clear_runout:
            self._clear_runout_state()

    def _invalidate_tracking_session(self, preserve_path=False):
        self.tracking_epoch += 1
        self.tracking_owner = None
        self.fault_episodes.clear()
        if not preserve_path:
            self.path_owner = None
            self._clear_runout_state()

    def _set_tracking(self, driver, address, local, context):
        generation = self._connection_generation
        reply = (self._stop_tracking_wire(driver, address) if local is None
                 else self._native_mutation(
                     address, 1 << local, driver.set_tracking, local,
                     timeout=1.0))
        if generation != self._connection_generation:
            raise BoxError("CFS connection changed while setting tracking")
        reply = self._require_reply(reply, context)
        # The CFS cleared its error, so a detailed message is stale now.
        self.fault_messages.pop(address, None)
        if local is None:
            self._clear_tracking_owner(address)
        else:
            self._set_tracking_owner(
                address, self._global_slot(address, local), renew=True
            )
        return reply

    def note_external_source(self):
        if self.tracking_owner is None:
            self.tracking_epoch += 1
            self.fault_episodes.clear()
        self._clear_tracking_owner(clear_runout=True)
        self.path_owner = None
        self._forget_tail()

    def _reconcile_tracking_owner(self, replies):
        candidates = []
        for address, reply in replies.items():
            if (
                reply.status != box_protocol.STATUS_OK
                or reply.box_state != box_protocol.BOX_STATE_PRINT
            ):
                continue
            local = self._local_from_mask(reply.downstream_mask or 0)
            if local >= 0:
                candidates.append((address, self._global_slot(address, local)))

        owner = self.tracking_owner
        if owner is not None:
            reply = replies.get(owner.address)
            if (reply is None and candidates) or (
                reply is not None
                and reply.status == box_protocol.STATUS_OK
                and reply.box_state in (
                    box_protocol.BOX_STATE_IDLE,
                    box_protocol.BOX_STATE_PRELOAD,
                    box_protocol.BOX_STATE_RELOAD,
                    box_protocol.BOX_STATE_TEST,
                )
            ):
                self._clear_tracking_owner(owner.address)
                owner = None

        if len(candidates) != 1:
            return
        address, slot = candidates[0]
        if owner is not None and (owner.address, owner.slot) != (
            address,
            slot,
        ):
            # The CFS's own loaded path is what it feeds and reports faults
            # for; tracking a slot it isn't feeding would misattribute both.
            self._warn(
                "The CFS is feeding %s, not %s as expected. "
                "Box follows the CFS."
                % (self.slot_label(slot), self.slot_label(owner.slot))
            )
        self._set_tracking_owner(address, slot)

    def _fault_key(self, status, category):
        print_epoch = self.printer.lookup_object(
            "print_stats"
        ).print_start_time
        return int(status), self.tracking_epoch, print_epoch, category

    def _fatal_episode(self, address, status=None):
        episode = self.fault_episodes.get(address)
        return bool(
            episode is not None
            and episode[-1] == "fatal"
            and (status is None or episode[0] == status)
        )

    def _latch_fatal_fault(self, address, status, reason, detail=None):
        key = self._fault_key(status, "fatal")
        if self.fault_episodes.get(address) == key:
            if detail:
                self.fault_messages[address] = (
                    self.fault_episodes[address],
                    detail,
                )
            return False
        self.fault_episodes[address] = key
        self.fault_messages[address] = (key, detail)
        self.fault_generation += 1
        # Operations prefix their own label: "<slot> load failed (CODE): ..."
        self.last_fatal_reason = detail or box_protocol.status_detail(status)
        stats = self.printer.lookup_object("print_stats")
        if stats.state in ("printing", "paused"):
            pending = self.change_engine.pending
            self.change_engine.block_resume(
                reason,
                target=self.path_owner,
                automatic=(
                    None
                    if pending is not None
                    else self.is_physical_slot(self.path_owner)
                ),
            )
        if stats.state == "printing":
            self.pause_print()
        return True

    def _record_command_fault(self, reply, context, detail=None):
        if reply is None or reply.status not in CFS_COMMAND_FATAL_STATUSES:
            return False
        reason = (
            "Box %d: %s" % (reply.address, detail)
            if detail
            else box_protocol.status_line(reply.address, reply.status)
        )
        latched = self._latch_fatal_fault(
            reply.address, reply.status, reason, detail
        )
        if latched:
            _klog(
                "CFS command fault address=%d command=0x%02x status=%s "
                "context=%s raw=%s",
                reply.address,
                reply.command,
                box_protocol.status_name(reply.status),
                context,
                reply.raw.hex() if reply.raw else "none",
                level=logging.warning,
            )
        return latched

    def check_operation_abort(self, generation):
        if self.printer.is_shutdown() or not self.drivers_ready:
            raise BoxError("CFS is not ready")
        if generation != self.fault_generation:
            raise BoxError(
                self.last_fatal_reason or "CFS fault detected during operation"
            )
        if (
            self.pause_resume.pause_command_sent
            and not self.pause_resume.is_paused
        ):
            raise BoxError("Pause requested during box operation")

        api = getattr(self, "api", None)
        if api is not None:
            api.check_cancelled()

    # ------------------------------------------------------------------
    # Coherent live state and budgeted polling
    # ------------------------------------------------------------------

    def native_wire_scope(self):
        """Exact scope of this reactor caller's current mutation only."""
        return self._native_wire_scopes.get(greenlet.getcurrent())

    def _native_mutation(self, address, mask, command, *args, **kwargs):
        caller = greenlet.getcurrent()
        previous = self._native_wire_scopes.get(caller)
        uid = self.box_ids.get(address)
        # Missing local identity cannot authorize the native peer. It gets
        # no scope; its typed mutation gate rejects the request.
        scope = (address, uid, mask) if uid is not None else None
        self._native_wire_scopes[caller] = scope
        try:
            return command(*args, **kwargs)
        finally:
            if previous is None:
                self._native_wire_scopes.pop(caller, None)
            else:
                self._native_wire_scopes[caller] = previous

    def _authority_transition(self, kind):
        if self.serial is not None:
            self.serial.authority_transition(kind)

    def _authority_commit(self, kind):
        if self.serial is not None:
            self.serial.authority_commit(kind)

    @property
    def path_owner(self):
        return getattr(self, "_path_owner", None)

    @path_owner.setter
    def path_owner(self, value):
        previous = getattr(self, "_path_owner", None)
        self._path_owner = value
        serial = getattr(self, "serial", None)
        if previous != value and serial is not None:
            # State publication must not yield: this value comes from an
            # actual observed path or an explicitly revoked operation.
            serial.authority_observed("path")

    @contextmanager
    def _operation(self):
        outer = self.operation_depth == 0
        if outer:
            self._authority_transition("operation")
        self.operation_depth += 1
        try:
            if outer:
                self._authority_commit("operation")
                self.printer.send_event("box:operation_started")
            yield
        finally:
            if outer:
                try:
                    self._authority_transition("operation")
                finally:
                    self.operation_depth -= 1
                    self.clog_baseline = None
                    # Ordinary polling is not owed while an explicitly
                    # owned path operation runs. Resume its existing
                    # freshness budget without asserting new wire evidence.
                    self._active_poll_since = self.reactor.monotonic()
                    for address, observed in self._state_defer_since.items():
                        self._state_defer_since[address] = max(
                            observed, self._active_poll_since)
                    self.next_idle_snapshot = 0.0
                    self._authority_commit("operation")
                    self.printer.send_event("box:operation_ended")
            else:
                self.operation_depth -= 1

    def _require_reply(self, reply, context, allowed=(0x00,)):
        if reply is None:
            raise BoxError("CFS did not respond during %s" % context)
        if reply.status not in allowed:
            self._record_command_fault(reply, context)
            raise BoxError(box_protocol.status_detail(reply.status))
        return reply

    @staticmethod
    def _local_from_mask(mask):
        if mask == 0:
            return -1
        if mask & (mask - 1):
            raise BoxError(
                "CFS reports multiple loaded paths (mask=0x%02x)" % mask
            )
        return mask.bit_length() - 1

    @staticmethod
    def _global_slot(address, local_slot):
        return (address - 1) * SLOTS_PER_BOX + local_slot

    @staticmethod
    def _address_slot(global_slot):
        return global_slot // SLOTS_PER_BOX + 1, global_slot % SLOTS_PER_BOX

    def read_live_state(self, include_topology=True, strict=True, retry=True):
        """Read one coherent safety snapshot; callers never mix cache epochs.

        The snapshot is always published. With filament at more than one hub
        lane the loaded slot is unknown: strict callers, the operations, then
        get a BoxError; the poll passes strict=False and carries on.

        A superseded snapshot can be sampled again from the beginning,
        but only while the original connection, fault and operation context
        are unchanged. The poll passes retry=False and runs again soon.
        """
        attempts = STATE_READ_ATTEMPTS if retry else 1
        connection = self._connection_generation
        fault = self.fault_generation
        depth = self.operation_depth

        def current():
            return (self.drivers_ready
                    and self._connection_generation == connection
                    and self.fault_generation == fault
                    and self.operation_depth == depth)

        for attempt in range(1, attempts + 1):
            if attempt > 1 and not current():
                raise StaleBoxRead("CFS state changed during read; try again")
            try:
                snap = self._read_live_state(include_topology, strict)
            except NewerBoxState as exc:
                if not current():
                    # A newer snapshot alone is retryable; a real change
                    # to the read's original context is not.
                    raise StaleBoxRead(str(exc)) from exc
                if attempt == attempts:
                    raise
                _klog("%s (read %d of %d)", exc, attempt, attempts)
            else:
                # A retry may itself observe and publish a real CFS fault.
                # Keep that information, but do not let the command carry on.
                if attempt > 1 and not current():
                    raise StaleBoxRead(
                        "CFS state changed during read; try again")
                return snap

    def _read_live_state(self, include_topology, strict):
        generation = self._connection_generation
        fault_generation = self.fault_generation
        previous_snapshot = self.snapshot
        depth = self.operation_depth

        def validate(check_fault=True):
            # RS-485 waits yield to the reactor. A newer state read, an
            # operation, or a disconnect can invalidate the sampled path.
            message = "CFS state changed during read; try again"
            if (generation != self._connection_generation
                    or not self.drivers_ready
                    or self.operation_depth != depth
                    or (check_fault and self.fault_generation
                        != fault_generation)):
                raise StaleBoxRead(message)
            if self.snapshot is not previous_snapshot:
                raise NewerBoxState(message)

        validate()
        detected, sensor_error = self.get_filament_sensor_state()
        if detected is False:
            # The external spool can be pulled and replaced while idle.
            self.change_engine.external_confirmed = False
            if not self.drivers:
                self.change_engine.external_seen_empty = True
        loaded = -1
        loaded_mask = 0
        replies = {}
        responded = set()
        deferred = set()
        fenced = set()
        admitted_ambiguous = set()
        verified_at = {}
        lanes = {}
        for address, driver in sorted(self.drivers.items()):
            try:
                reply = self._query_box_snapshot(
                    address, driver, include_topology
                )
            except BusDeferred:
                deferred.add(address)
                validate()
                continue
            except BusReadFenced:
                fenced.add(address)
                validate()
                continue
            except BusReadAmbiguous:
                # This request actually owned a transmitted lease. The
                # fence is scope-specific; later no-TX rejections are not
                # additional device misses.
                fenced.add(address)
                admitted_ambiguous.add(address)
                validate()
                continue
            except Exception as exc:
                _klog(
                    "box %d status query failed: %s",
                    address,
                    exc,
                    level=logging.warning,
                )
                validate()
                continue
            validate()
            if reply is None:
                continue
            responded.add(address)
            if reply is _DRAINING:
                continue
            replies[address] = reply
            if (reply.box_state is not None
                    and reply.downstream_mask is not None):
                verified_at[address] = self.reactor.monotonic()
            mask = (reply.downstream_mask or 0) & 0x0F
            if mask:
                lanes[address] = mask
        unverified = set(self.drivers).difference(
            address for address, reply in replies.items()
            if (reply.box_state is not None
                and reply.downstream_mask is not None))
        self.box_replies = replies
        self._state_deferred = deferred
        self._state_fenced.update(fenced)
        sampled_at = self.reactor.monotonic()
        for address in deferred:
            self._state_defer_since.setdefault(
                address, max(self._active_poll_since,
                             self._state_verified_at.get(address, sampled_at)))
        for address, observed_at in verified_at.items():
            self._state_verified_at[address] = observed_at
            self._state_defer_since.pop(address, None)
        for address in self.drivers:
            if address in responded:
                self.box_misses[address] = 0
                if address in replies:
                    self.box_last[address] = replies[address]
                    if address not in unverified:
                        self._state_fenced.discard(address)
                if (address not in unverified and
                        address not in self._state_fenced):
                    self.offline_handled.discard(address)
            elif (address in deferred or
                    (address in self._state_fenced and
                     address not in admitted_ambiguous)):
                # No transmitted failed observation: don't increment or
                # reset the prior real miss count.
                continue
            else:
                self.box_misses[address] = self.box_misses.get(address, 0) + 1
                if self.box_misses[address] == OFFLINE_POLLS:
                    self._warn("CFS unit %d disconnected." % address)
        conflict = self._update_path_conflict(lanes, replies)
        if conflict is not None:
            # Nothing is inferred from an ambiguous path: ownership, tail
            # and tracking keep what they had until it clears.
            for address, mask in lanes.items():
                loaded_mask |= mask << ((address - 1) * SLOTS_PER_BOX)
            for address, reply in replies.items():
                self._observe_fault(address, reply)
        else:
            # A deferred/fenced sample cannot transfer a retained path to
            # another responding box. The current owner remains evidence
            # for protective pause, but its live state is unverified.
            retained = self.path_owner
            retained_address = (self._address_slot(retained)[0]
                                if self.is_physical_slot(retained) else None)
            owner_unknown = (retained_address in self._state_defer_since
                             or retained_address in self._state_fenced)
            for address, mask in lanes.items():
                loaded = self._global_slot(address, mask.bit_length() - 1)
                loaded_mask = 1 << loaded
            if owner_unknown:
                loaded = retained
                loaded_mask = 1 << retained if detected is not False else 0
            elif loaded >= 0:
                self.path_owner = loaded
            elif detected is False and not unverified:
                self.path_owner = None
            self._restore_tail(detected, loaded)
            if not owner_unknown:
                self._reconcile_tracking_owner(replies)
            for address, reply in replies.items():
                self._observe_fault(address, reply)
            if (
                detected
                and self.runout_active
                and self.path_owner is not None
                and self.path_owner == self.runout_origin
            ):
                self._note_tail(self.path_owner, ran_out_now=True)

            path_owner = self.path_owner
            if (
                loaded < 0
                and detected is not False
                and self.is_physical_slot(path_owner)
            ):
                # The box feeding the path missed this reply: keep its slot.
                loaded = path_owner
                loaded_mask = 1 << path_owner

            if loaded < 0 and detected is True:
                loaded = self.external_slot

        validate(check_fault=False)
        fault_generation = self.fault_generation
        topology = self._presence_mask()

        path_address = None
        if self.is_physical_slot(loaded):
            path_address, _local = self._address_slot(loaded)
        # The buffer is shared, so any responding CFS can report it. The same
        # box feeds the legacy top-level temp/RH and status.
        relay_address = path_address
        if relay_address is None and replies:
            relay_address = min(replies)
        state_reply = replies.get(path_address)
        relay_reply = replies.get(relay_address)
        encoder_reply = None
        encoder_request_time = encoder_reply_time = None
        buffer_reply = None
        # Like the state reads above, a failed query leaves its value unknown
        # rather than keeping the previous snapshot.
        if relay_address in self.drivers:
            try:
                buffer_reply = self.drivers[relay_address].query_buffer(
                    timeout=0.5
                )
            except Exception as exc:
                _klog(
                    "box %d buffer query failed: %s",
                    relay_address,
                    exc,
                    level=logging.warning,
                )
            validate()
        if (
            state_reply is not None
            and state_reply.box_state == box_protocol.BOX_STATE_PRINT
        ):
            try:
                encoder_request_time = self.reactor.monotonic()
                encoder_reply = self.drivers[path_address].query_encoder(
                    timeout=0.5
                )
                encoder_reply_time = self.reactor.monotonic()
            except Exception as exc:
                _klog(
                    "box %d encoder query failed: %s",
                    path_address,
                    exc,
                    level=logging.warning,
                )
            validate()

        validate()
        status_code = state_reply.status if state_reply else None
        state_code = state_reply.box_state if state_reply else None
        owner = self.tracking_owner
        tracking = (
            owner is not None
            and owner.address == path_address
            and state_code == box_protocol.BOX_STATE_PRINT
            and not self._fatal_episode(path_address, status_code)
        )
        snap = BoxSnapshot(
            data_ready=(self.drivers_ready and not unverified
                        and sensor_error is None),
            status_code=status_code,
            state_code=state_code,
            temp_c=relay_reply.temp_c if relay_reply else None,
            humidity_pct=relay_reply.humidity_pct if relay_reply else None,
            loaded_slot=None if unverified or sensor_error else loaded,
            loaded_mask=loaded_mask,
            slot_mask=topology,
            tracking=tracking,
            filament_detected=detected,
            filament_sensor_error=sensor_error,
            path_box=path_address,
            encoder_mm=encoder_reply.value if encoder_reply else None,
            encoder_request_time=encoder_request_time,
            encoder_reply_time=encoder_reply_time,
            buffer_status=buffer_reply.status if buffer_reply else None,
            buffer_state=buffer_reply.value if buffer_reply else None,
            relay_status_code=relay_reply.status if relay_reply else None,
            relay_state_code=relay_reply.box_state if relay_reply else None,
            conflict=None if conflict is None else conflict[1],
        )
        self.snapshot = snap
        self._observe_startup(snap)
        if strict and sensor_error:
            raise BoxError(
                "Unable to verify printhead sensor: %s" % sensor_error)
        if strict and unverified:
            raise BoxError("Unable to verify fresh CFS state for box %s" %
                           ", ".join(map(str, sorted(unverified))))
        if strict and conflict is not None:
            raise BoxError(conflict[1])
        return snap

    def _update_path_conflict(self, lanes, replies):
        """Filament at more than one hub lane, across every box.

        Returns (addresses, message) or None and keeps it in path_conflict.
        A box in the conflict that missed this reply says nothing about it,
        so the conflict holds until every box in it answers.
        """
        previous = self.path_conflict
        # Boxes in the conflict that missed this reply keep their last lanes.
        held = (
            ()
            if previous is None
            else tuple(
                address
                for address in previous[0]
                if address not in replies and (self._box_online(address)
                                               or address in self._state_fenced)
            )
        )
        for address in held:
            last = self.box_last.get(address)
            mask = 0 if last is None else (last.downstream_mask or 0) & 0x0F
            if mask:
                lanes[address] = mask
        lit = sorted(lanes.items())
        conflict = None
        if len(lit) > 1 or (lit and lit[0][1] & (lit[0][1] - 1)):
            conflict = (
                tuple(address for address, _mask in lit),
                self._path_conflict_message(lit),
            )
        elif held:
            conflict = previous
        self.path_conflict = conflict
        if conflict is not None and (
            previous is None or previous[1] != conflict[1]
        ):
            self._warn(
                "%s Loads and unloads are refused until then." % conflict[1]
            )
        elif conflict is None and previous is not None:
            _klog("hub lane conflict cleared", level=logging.info)
            # Its pause changed no slot: RESUME primes what is loaded.
            recovery = self.change_engine.resume_recovery
            if recovery is not None and recovery.reason == PATH_CONFLICT_TITLE:
                self.change_engine.clear_resume_recovery()
        if conflict is None:
            self.conflict_paused = None
        return conflict

    @staticmethod
    def _path_conflict_message(lit):
        def slots(mask):
            return _join_and([
                str(local + 1)
                for local in range(SLOTS_PER_BOX)
                if mask & (1 << local)
            ])

        if len(lit) == 1:
            address, mask = lit[0]
            return (
                "Box %d sees filament at the hub in slots %s. Pull out "
                "the filament that shouldn't be there."
                % (address, slots(mask))
            )
        return (
            "Filament is at the hub in %s. Pull out the filament that "
            "shouldn't be there."
            % _join_and([
                "Box %d slot%s %s"
                % (address, "s" if mask & (mask - 1) else "", slots(mask))
                for address, mask in lit
            ])
        )

    def _required_poll_owed(self):
        # An unknown sample must not silently switch the active source to
        # the five-second idle cadence: retained ownership still matters.
        if not self.is_physical_slot(self.path_owner):
            return False
        address, _local = self._address_slot(self.path_owner)
        return (address in self._state_defer_since
                and self.printer.lookup_object("print_stats").state
                in ("printing", "paused"))

    def _poll(self, eventtime):
        if self.operation_depth:
            self.next_idle_snapshot = 0.0
            return eventtime + 0.25
        if not self.drivers_ready:
            return eventtime + IDLE_POLL
        # Use the existing timer so inlet queries never overlap a full poll.
        # Keep the safety snapshot coherent: publish changes via a full read.
        if (not self.snapshot.tracking and not self._required_poll_owed()
                and eventtime < self.next_idle_snapshot):
            for address, driver in sorted(self.drivers.items()):
                if self._box_online(address):
                    self._contained("box %d presence" % address,
                                    self._query_presence, address, driver)
                if self.operation_depth or not self.drivers_ready:
                    self.next_idle_snapshot = 0.0
                    return eventtime + 0.25
            if self._presence_mask() == self.snapshot.slot_mask:
                return min(self.next_idle_snapshot, eventtime + PRESENCE_POLL)
        include_topology = (
            not self.snapshot.tracking
            or eventtime - self.last_topology_refresh >= TOPOLOGY_POLL
        )
        try:
            snap = self.read_live_state(
                include_topology=include_topology, strict=False, retry=False
            )
        except StaleBoxRead:
            self.next_idle_snapshot = 0.0
            return eventtime + 0.25
        except Exception as exc:
            if self._startup_pending and not self.address_errors:
                self._stable_since = None
                self._startup_error = "Unable to read CFS startup status"
            self._log_contained("status poll", exc)
            return eventtime + ERROR_BACKOFF
        self._clear_contained("status poll")
        if self.operation_depth or self.snapshot is not snap:
            self.next_idle_snapshot = 0.0
            return eventtime + 0.25
        self.printer.send_event("box:poll_sample", self, snap)
        if include_topology:
            self.last_topology_refresh = eventtime
        # Recheck ownership after any poll step that can yield.
        def current():
            return (not self.operation_depth and self.drivers_ready
                    and self.snapshot is snap)

        # Each step on its own: one failing never starves the rest.
        if snap.conflict is not None:
            self._contained("conflict watch", self.pause_for_path_conflict)
        else:
            # These infer from the loaded slot, unknown during a conflict.
            self._contained("release", self._release_unused_boxes)
            if current():
                self._contained(
                    "offline watch", self._watch_loaded_box_offline, snap
                )
            if current():
                self._contained("snapped watch", self._watch_snapped, snap)
            if (current() and snap.filament_detected
                    and self.tail_slot is not None):
                self._contained("tail budget", self.tail_budget)
        if current():
            self._contained("clog check", self._poll_clog, eventtime, snap)
        if current() and eventtime - self.last_rfid_refresh >= RFID_REFRESH:
            self.last_rfid_refresh = eventtime
            self._contained("rfid refresh", self._refresh_rfid_remaining)
        if current() and eventtime - self.last_reconnect >= RECONNECT_INTERVAL:
            self._contained("reconnect", self._reconnect_lost_boxes, eventtime)
        if not current():
            self.next_idle_snapshot = 0.0
            return eventtime + 0.25
        if self.snapshot.tracking or self._required_poll_owed():
            self.next_idle_snapshot = 0.0
            return eventtime + ACTIVE_POLL
        self.next_idle_snapshot = eventtime + IDLE_POLL
        return eventtime + PRESENCE_POLL

    def _poll_clog(self, eventtime, snap):
        if self.clog_detection and snap.tracking and not self.runout_active:
            self._check_clog(eventtime, snap)
        else:
            self.clog_baseline = None

    def _contained(self, key, func, *args):
        """Run one poll step; a failure is logged, never raised."""
        try:
            result = func(*args)
        except BusDeferred:
            return None
        except Exception as exc:
            self._log_contained(key, exc)
            return None
        self._clear_contained(key)
        return result

    def _log_contained(self, key, exc, repeat=True):
        """The traceback once per distinct error, then one line each time."""
        message = "%s: %s" % (type(exc).__name__, exc)
        if self.contained_errors.get(key) != message:
            self.contained_errors[key] = message
            _klog("%s failed", key, level=logging.exception)
        elif repeat:
            _klog("%s still failing: %s", key, message, level=logging.warning)

    def _clear_contained(self, key):
        if self.contained_errors.pop(key, None) is not None:
            _klog("%s recovered", key, level=logging.info)

    def pause_for_path_conflict(self):
        """Pause a print while filament is at more than one hub lane.

        A tool change would refuse and end the print. Once the conflict
        clears, RESUME primes the loaded slot as after any pause. Once per
        print and conflict; returns whether the print is held.
        """
        stats = self.printer.lookup_object("print_stats")
        if self.path_conflict is None or stats.state not in (
            "printing",
            "paused",
        ):
            return False
        job = (stats.print_start_time,)
        if self.conflict_paused == job:
            return True
        self.conflict_paused = job
        # A recovery already waiting keeps its own instructions. This one
        # clears with the conflict; nothing is retried.
        if self.change_engine.resume_recovery is None:
            self.change_engine.block_resume(
                PATH_CONFLICT_TITLE,
                automatic=False,
                action=(
                    "Pull out the filament that shouldn't be there, "
                    "then resume."
                ),
            )
            self._warn(self.change_engine.recovery_notice())
        if stats.state == "printing":
            self.pause_print()
        return True

    def _watch_loaded_box_offline(self, snap):
        """Pause when the box feeding a print goes offline.

        Nothing feeds the filament or watches for clogs while it is gone.
        Resume retries the slot, which needs the box back online.
        """
        if self.operation_depth or not self.drivers_ready:
            return
        slot = snap.loaded_slot
        if not self.is_physical_slot(slot):
            # Ownership survives an unverified read; it identifies the box
            # whose loss needs recovery, without claiming live filament state.
            slot = self.path_owner
        if not self.is_physical_slot(slot):
            return
        address, _local = self._address_slot(slot)
        # Once an outage: other reads can count the miss that takes the box
        # offline, so this poll may not be the one that did.
        # A pre-TX deferral is not a missed device reply. However, the
        # required active path must still be observed within the same
        # freshness budget as the existing active-poll offline policy.
        deferred_since = self._state_defer_since.get(address)
        stale = (deferred_since is not None
                 and self.reactor.monotonic() - deferred_since
                 >= ACTIVE_POLL * OFFLINE_POLLS)
        if ((self._box_online(address) and not stale)
                or address in self.offline_handled):
            return
        stats = self.printer.lookup_object("print_stats")
        if stats.state not in ("printing", "paused"):
            return
        self.offline_handled.add(address)
        unverified = stale or address in self._state_fenced
        # A recovery already waiting keeps its own instructions.
        if self.change_engine.resume_recovery is None:
            self.change_engine.block_resume(
                ("Required CFS path unverified: unit %d with %s loaded."
                 if unverified else "CFS unit %d went offline with %s loaded.")
                % (address, self.slot_label(slot)),
                target=slot,
                automatic=True,
                action=(("Wait for verified recovery of CFS unit %d, "
                         "then resume."
                         if unverified else "Wait for CFS unit %d "
                         "to reconnect, then resume.")
                        % address),
            )
            self._warn(self.change_engine.recovery_notice())
        if stats.state == "printing":
            self.pause_print()

    def _homing(self):
        homing = self.printer.lookup_object("homing", None)
        return homing is not None and (
            homing.has_active_homing_session()
            or homing.is_homing_abort_in_progress()
        )

    def _reconnect_lost_boxes(self, eventtime):
        """Re-address a box that lost power, without a Klipper restart.

        A CFS that keeps power keeps its address and the poll finds it again
        by itself; one that was power-cycled answers only discovery. Not
        while homing, where a motor fault must not wait behind the broadcast.
        """
        lost = {
            address: self.box_ids[address]
            for address in self.drivers
            if address in self.box_ids and not self._box_online(address)
        }
        if (not self.drivers_ready or self.operation_depth or not lost
                or self.serial is None or self._homing()):
            return
        if self._blocked_reclaim == lost:
            if not self.serial.cfs_global_reclaim_available():
                return
        self._blocked_reclaim = None
        self.last_reconnect = eventtime
        generation = self._connection_generation
        addresses, errors = self._native_reclaim(lost)
        if (generation != self._connection_generation
                or not self.drivers_ready
                or (self.operation_depth and not addresses)):
            return
        if k2_hardware_bus_cfs.LOADER_BLOCKED in errors:
            self._blocked_reclaim = dict(lost)
        for error in errors:
            if error in self.reconnect_noted:
                continue
            self.reconnect_noted.add(error)
            _klog("box reconnect: %s", error, level=logging.warning)
            if error in (ADDRESS_WEDGE_WARNING,
                         k2_hardware_bus_cfs.LOADER_BLOCKED):
                self._warn(error)
        for address in addresses:
            # Native recovery only returns verified identities at their
            # retained address. Invalidate stale operations for each unit.
            self._box_reconnected(address)

    def _box_reconnected(self, address):
        """Re-establish only exact retained identities in the new generation."""
        if not self.drivers_ready or self.printer.is_shutdown():
            return
        candidates = {
            unit: self.box_ids[unit] for unit in self.drivers
            if unit in self.box_ids and
            (unit == address or self._box_online(unit))
        }
        # Revoke the old operation/identity authority before incrementing the
        # CFS generation. Every formerly online address must be revalidated,
        # not only the newly recovered target.
        self._authority_transition("identity")
        try:
            self._connection_generation += 1
            self.fault_generation += 1
            self.last_fatal_reason = "CFS unit %d reconnected" % address
            self._begin_startup()
            generation = self._connection_generation
            self.snapshot = replace(self.snapshot, data_ready=False)
            self.drivers_ready = False
            for unit in candidates:
                self.box_misses[unit] = OFFLINE_POLLS
        finally:
            self._authority_commit("identity")
        target_ready = False
        try:
            verified, changed, errors = self._native_revalidate(candidates)
            if (generation != self._connection_generation
                    or self.printer.is_shutdown()):
                return
            for error in errors:
                self._warn(error)
            if changed:
                message = "CFS identity changed during reconnection: %s" % (
                    ", ".join(str(unit) for unit in changed))
                self._warn(message)
                stats = self.printer.lookup_object("print_stats", None)
                if (self.path_owner is not None or
                        self.change_engine.mapping_filename is not None or
                        (stats is not None and
                         stats.state in ("printing", "paused"))):
                    self.printer.invoke_shutdown(message)
                    return
            for unit in verified:
                self.box_misses[unit] = 0
            if address not in verified:
                return
            target_ready = True
            self._presence_fenced.discard(address)
            self._rfid_cache_fenced.discard(address)
            self._rfid_remaining_fenced.discard(address)
            # The state fence remains until an actual new full state reply.
            self.offline_handled.discard(address)
            self.fault_episodes.pop(address, None)
            self.advised.pop(address, None)
            self.crc_errors.pop(address, None)
            self.crc_warned.discard(address)
            self.reconnect_noted.clear()
            self._clear_tracking_owner(address)
            # A restarted unit lost its RFID cache and prior policy. Restore
            # only after exact identity revalidation in the new generation.
            first = (address - 1) * SLOTS_PER_BOX
            for slot in range(first, first + SLOTS_PER_BOX):
                self.rfid_insertions.discard(slot)
                self.rfid_manual_refill.discard(slot)
                self._clear_rfid_watch(slot)
                self._forget_rfid_identity(slot)
                self._invalidate_spoolman(slot)
            self.rfid_presence.pop(address, None)
            self._initialize_box_rfid(address, self.drivers[address])
        except Exception as exc:
            self._warn("RFID initialization failed on box %d: %s"
                       % (address, exc))
        finally:
            if (generation == self._connection_generation
                    and not self.printer.is_shutdown()):
                self.drivers_ready = True
        if (not target_ready or generation != self._connection_generation
                or self.printer.is_shutdown()):
            return
        self.snapshot = replace(self.snapshot, slot_mask=self._presence_mask())
        self._refresh_rfid_remaining((address,))
        if generation == self._connection_generation:
            self._info(self.gcode, "CFS unit %d reconnected." % address)

    def _observe_fault(self, address, reply):
        status = reply.status
        if status is None:
            return
        if status == box_protocol.STATUS_OK:
            self.fault_episodes.pop(address, None)
            shown = self.advised.get(address)
            if (
                shown is not None
                and self.reactor.monotonic() - shown[1] >= ADVISORY_REPEAT
            ):
                del self.advised[address]
            return
        if status == box_protocol.STATUS_INVALID_PARAM:
            _klog(
                "box %d rejected a status query as invalid",
                address,
                level=logging.warning,
            )
            return
        if status in CFS_LOG_ONLY_STATUSES:
            _klog(
                "box %d reported %s",
                address,
                box_protocol.status_name(status),
                level=logging.debug,
            )
            return
        if status == box_protocol.STATUS_BAD_CRC:
            return  # Counted by the driver for every reply.

        tracking_owner = self.tracking_owner
        tracking_owned = (
            tracking_owner is not None and tracking_owner.address == address
        )
        path_address = (
            None
            if self.path_owner is None
            else self._address_slot(self.path_owner)[0]
        )
        path_owned = path_address == address

        if status == box_protocol.STATUS_RUNOUT:
            runout_slot = None
            if (
                tracking_owned
                and reply.box_state == box_protocol.BOX_STATE_PRINT
            ):
                runout_slot = tracking_owner.slot
            elif path_owned and self.path_owner == self.tail_slot:
                # A tail restored after a restart has no tracking owner yet.
                runout_slot = self.path_owner
            valid_runout = runout_slot is not None
            key = self._fault_key(
                status, "runout" if valid_runout else "advisory"
            )
            is_new = self.fault_episodes.get(address) != key
            if valid_runout:
                self.runout_active = True
                self.runout_origin = runout_slot
                self.runout_key = (address, self.tracking_epoch)
                if is_new:
                    self._report_runout(runout_slot)
            elif not path_owned:
                self._advise_unused(address, status)
            elif is_new:
                self._warn(box_protocol.status_line(address, status))
            self.fault_episodes[address] = key
            return

        if (
            status == box_protocol.STATUS_BUFFER_REFILL_STALLED
            and self.runout_key is not None
            and self.runout_key[0] == address
        ):
            key = self._fault_key(status, "runout")
            is_new = self.fault_episodes.get(address) != key
            if is_new:
                _klog("box %d BUFFER_REFILL_STALLED during runout", address)
            self.fault_episodes[address] = key
            return

        fatal = path_owned
        key = self._fault_key(status, "fatal" if fatal else "advisory")
        if self.fault_episodes.get(address) == key:
            return
        _klog(
            "box %d %s status=%s state=%s",
            address,
            "fault" if fatal else "advisory",
            box_protocol.status_name(status),
            box_protocol.state_name(reply.box_state),
            level=logging.warning,
        )
        if not fatal:
            self.fault_episodes[address] = key
            self._advise_unused(address, status)
            return
        detail = box_protocol.status_line(address, status)

        if self._latch_fatal_fault(address, status, detail):
            if self.change_engine.resume_recovery is not None:
                detail = self.change_engine.recovery_notice()
            self._warn(detail)

    def _report_runout(self, slot):
        message = "%s ran out." % self.slot_label(slot)
        if self.printer.lookup_object("print_stats").state == "printing":
            message += (
                " The print carries on with the filament left in the tube."
            )
        self._info(self.gcode, message)

    def _advise_unused(self, address, status):
        """One line per status: the poll idles this box, clearing it."""
        shown = self.advised.get(address)
        if shown is None or shown[0] != status:
            self.advised[address] = (status, self.reactor.monotonic())
            self._info(
                self.gcode,
                box_protocol.status_line(address, status, note="not in use"),
            )

    def _recent_crc_errors(self, address):
        now = self.reactor.monotonic()
        recent = [
            stamp
            for stamp in self.crc_errors.get(address, ())
            if now - stamp < CRC_FAULT_WINDOW
        ]
        self.crc_errors[address] = recent
        return recent

    def _observe_crc_error(self, address):
        # Shown by _fault_status while the window holds enough errors, so it
        # needs no episode and survives tracking changes.
        # Warn once per run of errors less than a window apart.
        recent = self._recent_crc_errors(address)
        if not recent:
            self.crc_warned.discard(address)
        recent.append(self.reactor.monotonic())
        _klog(
            "box %d rejected a corrupted message (%d in %ds)",
            address,
            len(recent),
            CRC_FAULT_WINDOW,
            level=logging.warning,
        )
        if (
            len(recent) >= CRC_FAULT_COUNT
            and address not in self.crc_warned
            and not self._fatal_episode(address)
        ):
            self.crc_warned.add(address)
            self._warn(
                box_protocol.status_line(address, box_protocol.STATUS_BAD_CRC)
            )

    def _check_clog(self, eventtime, snap):
        if snap.encoder_mm is None:
            return
        toolhead = self.printer.lookup_object("toolhead")
        mcu = self.printer.lookup_object("mcu")
        extruder = toolhead.get_extruder()
        position = extruder.find_past_position(
            mcu.estimated_print_time(eventtime)
        )
        if self.clog_baseline is None:
            self.clog_baseline = {
                "extruder": position,
                "encoder": snap.encoder_mm,
                "last_extruder": position,
                "last_encoder": snap.encoder_mm,
            }
            return
        self.clog_baseline["last_extruder"] = position
        self.clog_baseline["last_encoder"] = snap.encoder_mm
        extruder_delta = position - self.clog_baseline["extruder"]
        encoder_delta = abs(snap.encoder_mm - self.clog_baseline["encoder"])
        if encoder_delta > CLOG_ENCODER_RESET_MM:
            self.clog_baseline = {
                "extruder": position,
                "encoder": snap.encoder_mm,
                "last_extruder": position,
                "last_encoder": snap.encoder_mm,
            }
            return
        if extruder_delta <= self.clog_extruder_length:
            return
        self.clog_event_count += 1
        self.last_clog = {
            "extruder_mm": extruder_delta,
            "encoder_mm": encoder_delta,
        }
        detail = (
            "Likely clog: extruder moved %.1fmm while CFS encoder moved %.1fmm"
            % (extruder_delta, encoder_delta)
        )
        self.clog_baseline = {
            "extruder": position,
            "encoder": snap.encoder_mm,
            "last_extruder": position,
            "last_encoder": snap.encoder_mm,
        }
        stats = self.printer.lookup_object("print_stats")
        if stats.state == "printing":
            target = snap.loaded_slot
            automatic = self.is_valid_slot(target)
            self.change_engine.block_resume(
                detail,
                target=target if automatic else None,
                automatic=automatic,
            )
            self._warn(self.change_engine.recovery_notice())
            self.pause_print()
        else:
            self._warn(detail)

    # ------------------------------------------------------------------
    # Physical CFS operations
    # ------------------------------------------------------------------

    def _driver_for_slot(self, slot):
        address, local = self._address_slot(slot)
        driver = self.drivers.get(address)
        if driver is None:
            raise BoxError(
                "CFS unit %d is offline (%s)" % (address, self.slot_label(slot))
            )
        return driver, address, local

    @contextmanager
    def _cleanup_failed_load(self, driver, local):
        try:
            yield
        except Exception:
            # Stage 4 may already be feeding even when its ACK was lost.
            # Stop inside the caller's transport session before releasing it.
            try:
                reply = self._native_mutation(driver.address, 1 << local,
                                              driver.load_stage, local, 6,
                                              timeout=1.0)
                if reply is None or reply.status != 0:
                    self._warn("Unable to verify CFS feed stop after failure")
            except Exception:
                _klog("failed stopping CFS feed", level=logging.exception)
                self._warn("Unable to deliver CFS feed stop after failure")
            raise

    def _verify_runout_replacement(self, slot, identity, presence):
        _address, local = self._address_slot(slot)
        if not presence & (1 << local):
            raise BoxError("Matching replacement %s is no longer present"
                           % self.slot_label(slot))
        if (slot in self.rfid_pending or slot in self.rfid_busy
                or slot in self.rfid_forced
                or self._runtime_slot_key(slot) in self.spoolman_unresolved
                or self._runtime_slot_key(slot) in self.unknown_rfid
                or not all(identity)
                or self.filament_identity(slot) != identity):
            raise BoxError("Matching replacement %s filament identity changed"
                           " or could not be verified" % self.slot_label(slot))

    def physical_load(self, slot, fault_generation=None,
                      replacement_identity=None):
        if not self.is_physical_slot(slot):
            raise BoxError("Physical load requires an online CFS slot")
        if fault_generation is None:
            fault_generation = self.fault_generation
        self.check_operation_abort(fault_generation)
        driver, address, local = self._driver_for_slot(slot)
        if not self._box_online(address):
            raise BoxError(
                "CFS unit %d is not responding (%s)"
                % (address, self.slot_label(slot))
            )
        with self._operation():
            live = self.read_live_state(include_topology=False)
            self.check_operation_abort(fault_generation)
            if live.loaded_slot == self.external_slot:
                raise BoxError(
                    "External filament is loaded; unload it before loading %s"
                    % self.slot_label(slot)
                )
            if (
                self.is_physical_slot(live.loaded_slot)
                and live.loaded_slot != slot
            ):
                raise BoxError(
                    "%s is already loaded; unload it before loading %s"
                    % (
                        self.slot_label(live.loaded_slot),
                        self.slot_label(slot),
                    )
                )
            if (
                live.loaded_slot == slot
                and live.filament_detected
                and self._fatal_episode(address, live.status_code)
            ):
                return self._recover_loaded_path(
                    slot, driver, address, local, fault_generation
                )
            if live.loaded_slot == slot and live.filament_detected:
                self.activate_tracking(slot)
                return True

            # Persist before any feed can partially succeed. A later timeout
            # must not turn sensor arrival into a fully primed hotend.
            if replacement_identity is None:
                self.mark_hotend_feed_pending(slot)
            # Only a load into an empty path measures the whole path.
            clean_load = live.loaded_slot == -1
            self._set_tracking(driver, address, None, "disable CFS tracking")
            self.check_operation_abort(fault_generation)
            slots = self._require_reply(
                self._query_presence(address, driver), "slot-presence query"
            )
            self.check_operation_abort(fault_generation)
            self._info(self.gcode, "Loading %s" % self.slot_label(slot))
            if slot in self.rfid_pending:
                outcome = []
                try:
                    # Read the state again: the clear above ends the error
                    # or print state that kept the CFS from reading the tag.
                    state = self._query_box_snapshot(address, driver, False)
                    if (
                        slot in self.rfid_pending
                        and live.loaded_slot == -1
                        and slots.value & (1 << local)
                        and state is not None
                        and state.box_state == box_protocol.BOX_STATE_IDLE
                        and not state.downstream_mask
                    ):
                        sample = self._query_rfid_sample(slot)
                        if sample is not None and sample[0].lower() != "busy":
                            on_result = None
                            if replacement_identity is not None:
                                def on_result(resolved_slot, result):
                                    outcome.append(result)
                                    if result == "applied":
                                        self._clear_rfid_watch(resolved_slot)
                            self._force_rfid_results(
                                address, driver, 1 << local,
                                "deferred insertion", on_result=on_result,
                            )
                except Exception as exc:
                    if replacement_identity is not None:
                        self.rfid_pending.add(slot)
                        raise BoxError("Matching replacement RFID identity"
                                       " could not be verified: %s" % exc)
                    self._warn(
                        "%s deferred RFID read failed: %s; loading without"
                        " metadata" % (self.slot_label(slot), exc)
                    )
                if replacement_identity is not None:
                    # State-query draining can complete a tag read before
                    # the forced-read branch runs. Accept the verified
                    # result, not an unresolved lookup or stale profile.
                    key = self._runtime_slot_key(slot)
                    drained = (not outcome and slot not in self.rfid_pending
                               and slot in self.rfid_identified
                               and key not in self.spoolman_unresolved
                               and key not in self.unknown_rfid)
                    if not drained and outcome[-1:] != ["applied"]:
                        self.rfid_pending.add(slot)
                        raise BoxError("Matching replacement RFID identity"
                                       " could not be verified")
                if replacement_identity is None:
                    self._clear_rfid_watch(slot)
            load_encoder_start = self._optional_encoder(driver)
            path_total = self.path_length(address)
            self.change_engine.op_progress(0.0, path_total)
            if replacement_identity is not None:
                # Ejecting the tail and resolving deferred RFID can both
                # yield. Reconcile the current inlet at the feed boundary.
                slots = self._require_reply(
                    self._query_presence(address, driver),
                    "replacement slot-presence query")
                self.check_operation_abort(fault_generation)
                self._verify_runout_replacement(
                    slot, replacement_identity, slots.value)
                self.mark_hotend_feed_pending(slot)
            self._require_reply(
                self._native_mutation(address, 1 << local, driver.load_stage,
                                      local, 0, timeout=45.0), "load stage 0"
            )
            self.check_operation_abort(fault_generation)

            with (
                driver.load_session() as load_driver,
                self._cleanup_failed_load(load_driver, local),
            ):
                if replacement_identity is not None:
                    slots = self._require_reply(
                        load_driver.query_slot_mask(timeout=0.5),
                        "replacement slot-presence query")
                    self.check_operation_abort(fault_generation)
                    self._verify_runout_replacement(
                        slot, replacement_identity, slots.value)
                stage4 = self._native_mutation(address, 1 << local,
                                               load_driver.load_stage, local, 4,
                                               timeout=1.0)
                if stage4 is not None and stage4.status != 0x00:
                    raise BoxError(box_protocol.status_detail(stage4.status))
                self.check_operation_abort(fault_generation)

                deadline = self.reactor.monotonic() + LOAD_TIMEOUT
                sensor_confirmed = False
                stall_retried = False
                while self.reactor.monotonic() < deadline:
                    self.check_operation_abort(fault_generation)
                    detected, error = self.get_filament_sensor_state()
                    if error:
                        raise BoxError(
                            "Printhead filament sensor is unavailable during"
                            " load: %s" % error
                        )
                    if detected:
                        sensor_confirmed = True
                        break

                    stage5 = self._native_mutation(address, 1 << local,
                                                   load_driver.load_stage,
                                                   local, 5, timeout=1.0)
                    if stage5 is None:
                        self.reactor.pause(
                            self.reactor.monotonic() + STAGE5_POLL
                        )
                        continue
                    if stage5.status in (0x0A, 0x0B):
                        self._record_command_fault(stage5, "load stage 5")
                        raise BoxError(
                            box_protocol.status_detail(stage5.status)
                        )
                    if stage5.status == box_protocol.STATUS_ODOMETER_STALLED:
                        detected, error = self.get_filament_sensor_state()
                        if not error and detected:
                            sensor_confirmed = True
                            break
                        if not stall_retried and self.filament_retry_motion(
                            "CFS odometer stalled; moving toolhead and"
                            " retrying load"
                        ):
                            stall_retried = True
                            clean_load = False
                            self.check_operation_abort(fault_generation)
                            stage4 = self._native_mutation(
                                address, 1 << local, load_driver.load_stage,
                                local, 4, timeout=1.0
                            )
                            if stage4 is not None and stage4.status != 0x00:
                                raise BoxError(
                                    box_protocol.status_detail(stage4.status)
                                )
                            continue
                        self._record_command_fault(stage5, "load stage 5")
                        raise BoxError(
                            box_protocol.status_detail(stage5.status)
                        )
                    if stage5.status != 0x00:
                        self._record_command_fault(stage5, "load stage 5")
                        raise BoxError(
                            box_protocol.status_detail(stage5.status)
                        )
                    # The feed reply carries the odometer: live progress
                    # without another request on the bus.
                    odometer = box_protocol.stage_odometer(stage5)
                    if odometer is not None:
                        self.snapshot = replace(
                            self.snapshot, encoder_mm=odometer
                        )
                        if load_encoder_start is not None:
                            self.change_engine.op_progress(
                                abs(odometer - load_encoder_start), path_total
                            )
                    self.reactor.pause(self.reactor.monotonic() + STAGE5_POLL)

                if not sensor_confirmed:
                    raise BoxError(
                        "Load timed out before printhead sensor arrival"
                    )

                self.check_operation_abort(fault_generation)
                self._require_reply(
                    self._native_mutation(address, 1 << local,
                                          load_driver.load_stage,
                                          local, 6, timeout=5.0),
                    "load stage 6",
                )
                self.check_operation_abort(fault_generation)
            stage7 = self._native_mutation(address, 1 << local,
                                           driver.load_stage, local, 7,
                                           timeout=2.0)
            if stage7 is None:
                _klog(
                    "box %d did not respond to the final load nudge; "
                    "printhead sensor was already confirmed",
                    address,
                    level=logging.warning,
                )
            elif stage7.status == box_protocol.STATUS_STAGE7_NO_MOTION:
                _klog(
                    "box %d final load nudge moved under 1.5 mm; printhead "
                    "sensor was already confirmed",
                    address,
                )
            elif stage7.status != 0x00:
                raise BoxError(box_protocol.status_detail(stage7.status))

            self.check_operation_abort(fault_generation)
            self.activate_tracking(slot)
            final = self._wait_for_state(
                slot, True, True, fault_generation=fault_generation
            )
            if not (
                final.loaded_slot == slot
                and final.filament_detected
                and final.tracking
            ):
                raise BoxError(
                    "%s did not reach verified loaded state"
                    % self.slot_label(slot)
                )
            self.runout_active = False
            self.runout_origin = None
        fed = self._report_encoder_delta(driver, load_encoder_start, "fed")
        if fed is not None:
            self.change_engine.op_progress(fed, max(fed, path_total or 0.0))
        if clean_load and fed is not None:
            self._save_path_length(address, fed)
        return False

    def _recover_loaded_path(
        self, slot, driver, address, local, fault_generation
    ):
        self._set_tracking(
            driver, address, None, "disable CFS tracking for recovery"
        )
        self.check_operation_abort(fault_generation)
        self._require_reply(
            self._native_mutation(address, 1 << local, driver.load_stage,
                                  local, 6, timeout=5.0),
            "loaded-path recovery buffer validation",
        )
        self.check_operation_abort(fault_generation)
        self.activate_tracking(slot)
        final = self._wait_for_state(
            slot, True, True, fault_generation=fault_generation
        )
        if (
            final.status_code != box_protocol.STATUS_OK
            or final.loaded_slot != slot
            or not final.filament_detected
            or not final.tracking
        ):
            raise BoxError(
                "%s recovery did not reach verified loaded state"
                % self.slot_label(slot)
            )
        return True

    def physical_unload(
        self, allow_extruder_retract=True, fault_generation=None,
        extruder_released=None, partial_recovery_slot=None,
    ):
        if fault_generation is None:
            fault_generation = self.fault_generation
        self.check_operation_abort(fault_generation)
        saved_gcode = False
        retract_toolhead = None
        with self._operation(), self.printhead_sensor_off():
            try:
                if partial_recovery_slot is None:
                    live = self.read_live_state(include_topology=False)
                else:
                    live = self._verify_partial_unload(
                        partial_recovery_slot, fault_generation)
                self.check_operation_abort(fault_generation)
                if live.loaded_slot in (-1, self.external_slot):
                    return
                if not self.is_physical_slot(live.loaded_slot):
                    raise BoxError("The loaded filament source is unknown")
                if live.filament_detected is None:
                    raise BoxError(
                        "Printhead filament sensor state is unavailable"
                    )
                slot = live.loaded_slot
                driver, address, local = self._driver_for_slot(slot)
                if self.snapped_slot(live) == slot:
                    self.snapped = slot
                    raise BoxError(self._snapped_detail(slot))
                # Only filament that reached the printhead spans the path.
                full_unload = bool(live.filament_detected)
                self._info(self.gcode, "Unloading %s" % self.slot_label(slot))
                self._set_tracking(
                    driver, address, None, "disable CFS tracking"
                )
                self.check_operation_abort(fault_generation)
                unload_encoder_start = self._optional_encoder(driver)
                self._require_reply(
                    self._query_presence(address, driver), "unload slot query"
                )
                self.check_operation_abort(fault_generation)

                if allow_extruder_retract and full_unload:
                    if not self._extruder_can_move():
                        raise BoxError(
                            "Heat the extruder before releasing CFS filament")
                    self.gcode.run_script_from_command(
                        "SAVE_GCODE_STATE NAME=_box_unload_retract"
                    )
                    saved_gcode = True
                    self.gcode.run_script_from_command(
                        "M83\nM220 S100\nM221 S100")
                    retract_toolhead = self.printer.lookup_object("toolhead")
                    self._buffer_retract(driver, "before extruder retract")
                    total = 0.0
                    previous_encoder = self._encoder(driver)
                    for attempt in range(UNLOAD_RETRIES + 1):
                        self.check_operation_abort(fault_generation)
                        amount = (
                            UNLOAD_RETRACT_MM
                            if attempt == 0
                            else UNLOAD_RETRY_MM
                        )
                        self.gcode.run_script_from_command(
                            "G1 E-%.0f F%.0f" % (amount, self.retract_velocity)
                        )
                        retract_toolhead.wait_moves()
                        self.check_operation_abort(fault_generation)
                        total += amount
                        self._buffer_retract(driver, "after extruder retract")
                        current = self._encoder(driver)
                        detected, error = self.get_filament_sensor_state()
                        if error is None and detected is False:
                            break
                        if (
                            previous_encoder is not None
                            and current is not None
                        ):
                            delta = abs(current - previous_encoder)
                            threshold = min(ENCODER_CLEAR_MM, amount * 0.8)
                            if (
                                total >= UNLOAD_CLEAR_MIN_MM
                                and delta < threshold
                            ):
                                break
                        previous_encoder = current
                    self.check_operation_abort(fault_generation)
                    self.gcode.run_script_from_command(
                        "G1 E-%.0f F%.0f"
                        % (UNLOAD_RETRACT_MM, self.retract_velocity)
                    )
                    retract_toolhead.flush_step_generation()
                    self.gcode.run_script_from_command(
                        "RESTORE_GCODE_STATE NAME=_box_unload_retract MOVE=0"
                    )
                    saved_gcode = False
                    retract_toolhead.wait_moves()
                    self.check_operation_abort(fault_generation)
                    if extruder_released is not None:
                        extruder_released()
                path_total = self.path_length(address)
                for attempt in range(2):
                    operation = self.change_engine.running_operation()
                    if operation is not None and path_total:
                        # Nothing answers until the pull ends: estimate it.
                        operation.step("unload", total_mm=path_total)
                        operation.moving(
                            0.0,
                            path_total * UNLOAD_ESTIMATE_CAP,
                            UNLOAD_ESTIMATE_RATE,
                            estimated=True,
                        )
                    if partial_recovery_slot is not None:
                        self._verify_partial_unload(
                            partial_recovery_slot, fault_generation,
                            cleared=True)
                    try:
                        path_reply = self._native_mutation(
                            address, 1 << local, driver.unload_path,
                            local, timeout=PATH_RETRACT_TIMEOUT
                        )
                    finally:
                        if retract_toolhead is not None:
                            retract_toolhead.wait_moves()
                    stalled = (
                        path_reply is not None
                        and path_reply.status
                        == box_protocol.STATUS_UNLOAD_MOTOR_BLOCKED
                    )
                    if stalled:
                        motors = self._stalled_motors(address, driver)
                        stall_detail = box_protocol.motor_stall_detail(
                            address, motors
                        )
                    if (not stalled or attempt
                            or partial_recovery_slot is not None):
                        break
                    if not self.filament_retry_motion(
                        "%s stalled; moving the toolhead and trying again"
                        % (
                            box_protocol.stalled_motor_names(address, motors)
                            or "Box motor"
                        )
                    ):
                        break
                    self.check_operation_abort(fault_generation)
                    self._set_tracking(
                        driver,
                        address,
                        None,
                        "disable CFS tracking for unload retry",
                    )
                    self.check_operation_abort(fault_generation)
                    self._require_reply(
                        self._query_presence(address, driver),
                        "unload retry slot query",
                    )
                    self.check_operation_abort(fault_generation)
                if (
                    path_reply is not None
                    and path_reply.status
                    == box_protocol.STATUS_UNLOAD_HUB_PE_TIMEOUT
                    and self._snapped_in_retract(address, driver, local)
                ):
                    detail = self._snapped_detail(slot)
                    self._record_command_fault(
                        path_reply, "loaded-path retract", detail
                    )
                    self.snapped = slot
                    raise BoxError(detail)
                if stalled:
                    self._record_command_fault(
                        path_reply, "loaded-path retract", stall_detail
                    )
                    raise BoxError(stall_detail)
                self._require_reply(path_reply, "loaded-path retract")
                self.check_operation_abort(fault_generation)
                final = self._wait_for_state(
                    -1, False, False, fault_generation=fault_generation
                )
                if final.filament_sensor_error:
                    raise BoxError(
                        "Unable to verify unload: %s"
                        % final.filament_sensor_error
                    )
                if final.filament_detected:
                    raise BoxError(
                        "CFS retracted the path but the printhead sensor still"
                        " detects filament"
                    )
                if final.loaded_slot != -1:
                    raise BoxError(
                        "CFS retracted the path but still reports loaded"
                        " slot %s"
                        % final.loaded_slot
                    )
                self.check_operation_abort(fault_generation)
                if partial_recovery_slot is not None:
                    reply = self.box_replies.get(address)
                    if (reply is None or reply.status != box_protocol.STATUS_OK
                            or reply.box_state != box_protocol.BOX_STATE_IDLE
                            or reply.downstream_mask != 0 or final.tracking):
                        raise BoxError("CFS fault did not clear after unload")
                self.snapshot = replace(
                    final, loaded_slot=-1, loaded_mask=0, tracking=False
                )
                self.path_owner = None
                self._clear_runout_state()
                self.clear_hotend_feed_pending(slot)
            finally:
                if saved_gcode:
                    self.gcode.run_script_from_command(
                        "RESTORE_GCODE_STATE NAME=_box_unload_retract MOVE=0"
                    )
        retracted = self._report_encoder_delta(
            driver, unload_encoder_start, "retracted"
        )
        if retracted is not None:
            self.change_engine.op_progress(
                retracted, max(retracted, path_total or 0.0)
            )
        if full_unload and retracted is not None:
            self._check_retraction(address, retracted)

    def retract_for_cut(self, distance, fault_generation=None):
        if fault_generation is None:
            fault_generation = self.fault_generation
        self.check_operation_abort(fault_generation)
        live = self.read_live_state(include_topology=False)
        self.check_operation_abort(fault_generation)
        if not self.is_physical_slot(live.loaded_slot):
            raise BoxError("No physical CFS slot is loaded")
        driver, address, _local = self._driver_for_slot(live.loaded_slot)
        remaining = float(distance)
        with self._operation():
            self.gcode.run_script_from_command(
                "SAVE_GCODE_STATE NAME=_box_retract_cut"
            )
            try:
                self.gcode.run_script_from_command("M83\nM220 S100\nM221 S100")
                self._set_tracking(
                    driver, address, None, "disable CFS tracking"
                )
                while remaining > 0:
                    self.check_operation_abort(fault_generation)
                    self._buffer_retract(driver, "cut retract")
                    amount = min(15.0, remaining)
                    self.gcode.run_script_from_command(
                        "G1 E-%.4f F%.0f" % (amount, self.retract_velocity)
                    )
                    self.printer.lookup_object("toolhead").wait_moves()
                    self.check_operation_abort(fault_generation)
                    remaining -= amount
            finally:
                self.gcode.run_script_from_command(
                    "RESTORE_GCODE_STATE NAME=_box_retract_cut MOVE=0"
                )

    def _buffer_retract(self, driver, context):
        self._require_reply(
            self._native_mutation(driver.address, 0, driver.unload_buffer,
                                  timeout=BUFFER_RETRACT_TIMEOUT),
            "buffer retract (%s)" % context,
        )

    def activate_tracking(self, slot, prepared_source=False):
        driver, address, local = self._driver_for_slot(slot)
        source = self._runout_print_source if prepared_source else None
        if source is not None:
            epoch, owner, material, color = source
            # Only the no-op change of a verified prepared path can carry
            # the already consumed material across a tracking renewal.
            if (epoch != self.change_engine._print_epoch()
                    or not self.change_engine._is_print_active()
                    or self.runout_active or self.tracking_owner != owner
                    or owner.address != address or owner.slot != slot
                    or self.path_owner != slot):
                source = None
        self._set_tracking(driver, address, local, "enable CFS tracking")
        if (source is not None and self._runout_print_source == source
                and epoch == self.change_engine._print_epoch()
                and self.change_engine._is_print_active()
                and self.tracking_owner is not None
                and self.tracking_owner.address == address
                and self.tracking_owner.slot == self.path_owner == slot):
            self._runout_print_source = (
                epoch, self.tracking_owner, material, color)
        self.enable_filament_sensor()
        self.snapshot = replace(
            self.snapshot,
            loaded_slot=slot,
            loaded_mask=1 << slot,
            tracking=True,
            filament_detected=True,
            filament_sensor_error=None,
        )

    def _wait_for_state(
        self, loaded_slot, detected, tracking, fault_generation=None
    ):
        if fault_generation is None:
            fault_generation = self.fault_generation
        deadline = self.reactor.monotonic() + STATE_TIMEOUT
        last = self.read_live_state(include_topology=False)
        while True:
            self.check_operation_abort(fault_generation)
            episode = self.fault_episodes.get(last.path_box)
            if episode is not None and episode[-1] == "fatal":
                raise BoxError(box_protocol.status_detail(episode[0]))
            if (
                last.loaded_slot == loaded_slot
                and last.filament_detected == detected
                and last.tracking == tracking
            ):
                return last
            if self.reactor.monotonic() >= deadline:
                return last
            self.reactor.pause(self.reactor.monotonic() + STATE_POLL)
            last = self.read_live_state(include_topology=False)

    def _encoder(self, driver):
        reply = driver.query_encoder(timeout=0.5)
        return (
            reply.value if reply is not None and reply.status == 0x00 else None
        )

    def _optional_encoder(self, driver):
        try:
            return self._encoder(driver)
        except Exception:
            return None

    def _report_encoder_delta(self, driver, start, action):
        """Print what the CFS moved and return it in mm, or None."""
        try:
            end = self._encoder(driver)
        except Exception:
            return None
        if start is None or end is None:
            return None
        travel = abs(end - start)
        self._info(
            self.gcode,
            "CFS %s %.2f m of filament." % (action, travel / 1000.0),
        )
        return travel

    def _path_key(self, address):
        """Path lengths follow the CFS, like its slot profiles."""
        uniid = self.box_ids.get(address)
        return str(address) if uniid is None else bytes(uniid).hex()

    def _path_samples(self, address):
        saved = self.store.setting(PATH_SETTING)
        samples = (
            saved.get(self._path_key(address))
            if isinstance(saved, dict)
            else None
        )
        if not isinstance(samples, list):
            return []
        return [
            float(value)
            for value in samples
            if isinstance(value, (int, float)) and not isinstance(value, bool)
        ]

    def path_length(self, address):
        """The box's usual load path length in mm, or None until it is known."""
        samples = sorted(self._path_samples(address))
        if len(samples) < PATH_MIN_SAMPLES:
            return None
        return samples[len(samples) // 2]

    def _save_path_length(self, address, fed):
        if not PATH_MIN_MM <= fed <= TAIL_MAX_MM:
            return
        saved = self.store.setting(PATH_SETTING)
        lengths = dict(saved) if isinstance(saved, dict) else {}
        samples = self._path_samples(address) + [round(fed, 1)]
        lengths[self._path_key(address)] = samples[-PATH_SAMPLES:]
        self.store.set_setting(PATH_SETTING, lengths)

    def _check_retraction(self, address, retracted):
        normal = self.path_length(address)
        # A cut unload retracts this much before the measurement starts.
        allowed = PATH_SHORT_MM + self.change_engine.retract_length
        if normal is None or retracted >= normal - allowed:
            return
        self._warn(
            "Your retraction path is normally %.2f m but this retraction was "
            "only %.2f m.\nFilament may have broke in the tube."
            % (normal / 1000.0, retracted / 1000.0)
        )

    def _extruder_can_move(self):
        try:
            return (
                self.printer.lookup_object("extruder").get_heater().can_extrude
            )
        except Exception:
            return False


def load_config(config):
    return Box(config)

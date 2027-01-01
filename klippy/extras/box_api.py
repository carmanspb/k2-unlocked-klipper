# Shared CFS request and result interface.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
"""Generic CFS webhooks; printer-specific execution stays in the box backend."""

import collections
import copy
import hashlib
import json
import math
import uuid

API_VERSION = 1
API_REVISION = 1
RESULT_LIMIT = 32
PROFILE_FIELDS = {"material": 64, "color": 9, "brand": 128, "name": 128}
READ_ONLY_FIELDS = (
    "spoolman_id", "rfid_reserve", "rfid_identified", "target_temperature",
)
UNSUPPORTED_FIELDS = ("temperature_min", "temperature_max", "pressure_advance")
TERMINAL = frozenset(("succeeded", "failed", "cancelled", "waiting_for_user"))


class APIError(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


class RequestCancelled(RuntimeError):
    pass


class CFSAPI:
    def __init__(self, box):
        self.box = box
        self.printer = box.printer
        self.reactor = self.printer.get_reactor()
        self.gcode = box.gcode
        self.session = uuid.uuid4().hex
        self.sequence = 1
        self.records = collections.OrderedDict()
        self.active = None
        self.printer.add_object("box_api", self)
        webhooks = self.printer.lookup_object("webhooks", None)
        if webhooks is not None:
            self.register_endpoints(webhooks)
        for event in (
            "serial_485:disconnect",
            "klippy:disconnect",
            "klippy:shutdown",
        ):
            self.printer.register_event_handler(event, self._connection_lost)

    def register_endpoints(self, webhooks):
        for name, handler in (
            ("info", self.info),
            ("profile", self.profile),
            ("submit", self.submit),
            ("result", self.result),
            ("cancel", self.cancel),
        ):
            webhooks.register_endpoint(
                "box/api/" + name,
                lambda request, handler=handler: self._handle(
                    request, handler
                ),
            )

    def _handle(self, request, handler):
        try:
            data = handler(request.get_dict("request", {}))
            response = {"ok": True, "api_version": API_VERSION, **data}
        except APIError as exc:
            response = {
                "ok": False,
                "api_version": API_VERSION,
                "error": {"code": exc.code, "message": str(exc)},
            }
        request.send(response)

    def _schema(self, request, fields):
        if type(request) is not dict:
            raise APIError("invalid_request", "Expected a request object")
        if type(request.get("api_version")) is not int or (
            request["api_version"] != API_VERSION
        ):
            raise APIError("unsupported_version", "Use api_version 1")
        if set(request).difference(set(fields) | {"api_version"}):
            raise APIError("unknown_argument", "Unexpected request fields")

    def _topology(self):
        identities = sorted(
            (address, uid.hex()) for address, uid in self.box.box_ids.items()
        )
        data = [self.box._connection_generation, identities]
        return hashlib.sha256(json.dumps(data).encode()).hexdigest()

    def _check_topology(self, value):
        if type(value) is not str or value != self._topology():
            raise APIError("stale_topology", "Refresh the box_api topology")

    def _slot(self, value, loaded=False):
        if value == "external":
            return self.box.external_slot
        if loaded and value == "loaded":
            return None
        if type(value) is not int or not 0 <= value < 16:
            raise APIError("invalid_slot", "Use a physical index or external")
        if not self.box.is_physical_slot(value):
            raise APIError("unknown_slot", "Physical slot is not identified")
        address, unused = self.box._address_slot(value)
        if address not in self.box.box_ids:
            raise APIError(
                "unknown_slot", "Controller identity is unavailable"
            )
        return value

    def require_manual_operation(self, unload=False, slot=None):
        """Shared readiness gate for API and G-code filament controls."""
        if self.printer.is_shutdown():
            raise APIError(
                "not_ready", "The printer has shut down. Check its alert."
            )
        if not self.box.drivers_ready:
            raise APIError(
                "not_ready",
                "The printer is still checking the CFS. Wait for the slots to "
                "appear.",
            )
        reason = self.box.startup_blocker()
        recovery_slot = (self.box.partial_unload_slot()
                         if reason and unload else None)
        if reason and (recovery_slot is None
                       or slot is not None and slot != recovery_slot):
            raise APIError("not_ready", reason)
        stats = self.printer.lookup_object("print_stats", None)
        if stats is not None and stats.state == "printing":
            raise APIError(
                "printing",
                "Pause the print before changing filament or scanning RFID.",
            )
        engine = self.box.change_engine
        if (stats is not None and stats.state == "paused"
                and engine.resume_recovery is not None
                and engine.pending is not None
                and engine.pending.print_context
                and engine.operation is not None
                and engine.operation.state == "failed"):
            # A failed print change retains its source/target checkpoint.
            # Manual nozzle inspection does not grant another automatic
            # load/unload owner while that retry is outstanding.
            raise APIError(
                "busy", "Resolve the interrupted filament change first.")
        homing = self.printer.lookup_object("homing", None)
        check = getattr(homing, "has_active_homing_session", None)
        if callable(check) and check():
            raise APIError(
                "busy",
                "The printer is homing. Wait for it to finish and try again.",
            )
        if (
            self.box.operation_depth
            or self.box.change_engine.running_operation() is not None
        ):
            raise APIError(
                "busy",
                "The CFS is busy. Wait for the current operation to finish and "
                "try again.",
            )
        return recovery_slot

    def info(self, request=None):
        if request:
            self._schema(request, ())
        return self.get_status(self.reactor.monotonic())

    def _profile(self, slot, refill=False):
        values = self.box.profile(slot)
        # Re-insertion can clear the profile to identical values. Bind
        # physical slot revisions to the existing insertion/removal token,
        # whether editing an ordinary or a refilled source slot.
        revision_values = values
        if refill or slot != self.box.external_slot:
            revision_values = [
                values, self.box.spoolman_tokens.get(
                    self.box._runtime_slot_key(slot), 0)]
        revision = hashlib.sha256(
            json.dumps(revision_values, sort_keys=True,
                       separators=(",", ":")).encode()
        ).hexdigest()
        values = dict(values)
        values.pop("target_temp", None)
        values["target_temperature"] = self.box.slot_target_temp(slot)
        values.update({name: None for name in UNSUPPORTED_FIELDS})
        return {
            "slot": "external" if slot == self.box.external_slot else slot,
            "identity": str(self.box._profile_key(slot)),
            "topology": self._topology(),
            "revision": revision,
            "source": "stored",
            "profile": values,
        }

    def profile(self, request):
        self._schema(request, ("slot", "changes", "if_revision", "topology",
                               "refill"))
        slot = self._slot(request.get("slot"))
        refill = request.get("refill", False)
        if type(refill) is not bool:
            raise APIError("invalid_request", "refill must be a boolean")
        if refill:
            self._require_refill_profile(slot)
        if "changes" not in request:
            return self._profile(slot, refill)
        if not refill and (
            self.active is not None
            or self.gcode.get_mutex().test()
            or self.box.operation_depth
            or self.box.change_engine.running_operation() is not None
        ):
            raise APIError(
                "busy",
                "The printer is busy. Wait for the current operation to finish "
                "before editing filament details.",
            )
        self._check_topology(request.get("topology"))
        changes = request["changes"]
        if type(changes) is not dict or not changes:
            raise APIError(
                "invalid_profile", "Provide nonempty profile changes"
            )
        normalized = {}
        for key, value in changes.items():
            if type(key) is not str:
                raise APIError(
                    "invalid_profile", "Field names must be strings"
                )
            if key in UNSUPPORTED_FIELDS:
                raise APIError("unsupported_field", key + " is unavailable")
            if key == "target_temp":
                if value is not None:
                    heaters = self.printer.lookup_object("heaters")
                    heater = heaters.lookup_heater("extruder")
                    if (type(value) is not int
                            or not max(170, heater.min_extrude_temp)
                            <= value <= min(350, heater.max_temp)):
                        raise APIError("invalid_temperature",
                                       "Unsafe slot service temperature")
                normalized[key] = value
                continue
            if key not in PROFILE_FIELDS:
                raise APIError("read_only_field", key + " is not writable")
            if type(value) is not str or len(value) > PROFILE_FIELDS[key]:
                raise APIError("invalid_profile", "Invalid " + key)
            value = value.strip()
            if any(ord(char) < 32 for char in value):
                raise APIError(
                    "invalid_profile", "Control characters rejected"
                )
            if key == "color" and value:
                if len(value.lstrip("#")) != 6:
                    raise APIError("invalid_profile", "Use an RGB hex color")
                value = self.box._normal_color(value)
                if value is None:
                    raise APIError("invalid_profile", "Use an RGB hex color")
            normalized[key] = value.upper() if key == "material" else value
        if refill:
            # This path does no motion or controller I/O. The reactor's
            # synchronous profile CAS/save can run while the print owns
            # the G-code mutex, without waiting behind a tail flush.
            self._require_refill_profile(slot)
            self._check_topology(request.get("topology"))
            return self._save_profile(slot, normalized, request, refill=True)
        with self.gcode.get_mutex():
            stats = self.printer.lookup_object("print_stats", None)
            if (slot == self.box.external_slot
                    or (stats is not None and stats.state == "paused")):
                blocker = self.box.slot_print_edit_blocker(slot)
                if (blocker and slot not in
                        self.box._paused_profile_editable_slots()):
                    raise APIError("print_slot_locked", blocker)
            return self._save_profile(slot, normalized, request)

    def _require_refill_profile(self, slot):
        if slot not in self.box._runout_profile_editable_slots():
            raise APIError("print_slot_locked",
                           "This refilled slot is no longer available to edit")

    def _save_profile(self, slot, normalized, request, refill=False):
        if (request.get("if_revision")
                != self._profile(slot, refill)["revision"]):
            raise APIError("profile_conflict", "Stored profile changed")
        values = self.box.profile(slot)
        # Legacy clients changing material must not inherit a previous
        # spool's service temperature.
        if normalized.get("material", values["material"]) != (
            values["material"]
        ):
            values["target_temp"] = None
        values.update(normalized)
        try:
            self.box.save_manual_profile(slot, values, refill=refill)
        except OSError as exc:
            raise APIError("persistence_failed", str(exc)) from exc
        return self._profile(slot, refill)

    def _record(self, request_id):
        if type(request_id) is not str or len(request_id) > 64:
            raise APIError("invalid_request_id", "Invalid request identifier")
        prefix, separator, suffix = request_id.partition(":")
        if not separator or prefix != self.session:
            raise APIError(
                "unknown_session", "Request belongs to another boot"
            )
        if not suffix.isascii() or not suffix.isdigit() or len(suffix) > 19:
            raise APIError("invalid_request_id", "Invalid request sequence")
        sequence = int(suffix)
        if str(sequence) != suffix or sequence < 1:
            raise APIError("invalid_request_id", "Invalid request sequence")
        record = self.records.get(request_id)
        if record is None and sequence < self.sequence:
            raise APIError("result_expired", "Result expired; do not replay")
        if record is None and sequence != self.sequence:
            raise APIError("invalid_request_id", "Use next_request_id")
        return record

    def submit(self, request):
        self._schema(
            request,
            ("request_id", "operation", "slot", "temperature", "topology"),
        )
        request_id = request.get("request_id")
        existing = self._record(request_id)
        if existing is not None:
            if existing["request"] != request:
                raise APIError("id_conflict", "Request ID has another payload")
            return {"operation": self._view(existing)}
        if self.active is not None:
            raise APIError(
                "busy",
                "A CFS request is already in progress. Wait for it to finish "
                "and try again.",
            )
        kind = request.get("operation")
        if kind not in ("rfid_refresh", "load", "unload"):
            raise APIError(
                "unsupported_operation", "Unsupported CFS operation"
            )
        self._check_topology(request.get("topology"))
        slot = self._slot(request.get("slot"), loaded=kind == "unload")
        if kind == "rfid_refresh" and not self.box.is_physical_slot(slot):
            raise APIError("invalid_slot", "RFID requires a physical slot")
        recovery_slot = self.require_manual_operation(
            unload=kind == "unload", slot=slot)
        temperature = request.get("temperature")
        if temperature is not None:
            if kind == "rfid_refresh":
                raise APIError("invalid_temperature", "RFID does not heat")
            heater = self.printer.lookup_object("heaters").lookup_heater(
                "extruder"
            )
            if (
                type(temperature) not in (int, float)
                or not heater.min_extrude_temp
                <= temperature
                <= heater.max_temp
                or not math.isfinite(temperature)
                or math.ceil(temperature) > heater.max_temp
            ):
                raise APIError("invalid_temperature", "Unsafe service floor")
        record = {
            "request_id": request_id,
            "request": copy.deepcopy(request),
            "state": "accepted",
            "terminal": False,
            "started": False,
            "cancel_requested": False,
            "uncertain": False,
            "result": None,
            "error": None,
            "progress": None,
            "context": self._topology(),
            "slot": slot,
            "partial_recovery_slot": recovery_slot,
            "native_before": None,
            "fault_generation": self.box.fault_generation,
        }
        self.sequence += 1
        self.records[request_id] = record
        self.active = request_id
        while len(self.records) > RESULT_LIMIT:
            self.records.popitem(last=False)
        self.reactor.register_callback(lambda eventtime: self._run(record))
        return {"operation": self._view(record)}

    def _finish(self, record, state, result=None, error=None):
        record.update(
            state=state, terminal=state in TERMINAL, result=result, error=error
        )
        operation = self.box.change_engine.operation
        if (
            record["started"]
            and record["request"]["operation"] in ("load", "unload")
            and operation is not None
            and operation is not record["native_before"]
        ):
            record["progress"] = operation.status(self.reactor.monotonic())

    def check_cancelled(self):
        record = self.records.get(self.active)
        if (
            record is not None
            and record["state"] == "running"
            and record["cancel_requested"]
        ):
            raise RequestCancelled("CFS API cancellation requested")

    def _context(self, record):
        self._check_topology(record["context"])
        self.box.check_operation_abort(record["fault_generation"])

    def _run(self, record):
        if record["state"] != "accepted":
            if self.active == record["request_id"]:
                self.active = None
            return
        try:
            with self.gcode.get_mutex():
                # Acquiring the reactor mutex can yield to cancel/disconnect.
                if record["state"] != "accepted":
                    return
                self._context(record)
                recovery_slot = self.require_manual_operation(
                    unload=record["request"]["operation"] == "unload",
                    slot=record["slot"])
                if recovery_slot != record.get("partial_recovery_slot"):
                    raise APIError("stale_path", "CFS recovery path changed")
                record.update(state="running", started=True)
                record["native_before"] = self.box.change_engine.operation
                kind = record["request"]["operation"]
                if kind == "rfid_refresh":
                    self._rfid(record)
                else:
                    self._filament(record)
                if not record["terminal"] and (
                    record["state"] != "resolving_metadata"
                ):
                    self._context(record)
                    self._finish(record, "succeeded")
        except Exception as exc:
            if not record["terminal"]:
                cancelled = (
                    record["cancel_requested"]
                    and record["context"] == self._topology()
                    and record["fault_generation"] == self.box.fault_generation
                    and self.box.drivers_ready
                    and not self.printer.is_shutdown()
                )
                record["uncertain"] = record["started"]
                self._finish(
                    record,
                    "cancelled" if cancelled else "failed",
                    error={
                        "code": (
                            "cancelled"
                            if cancelled
                            else getattr(exc, "code", "backend_failed")
                        ),
                        "message": str(exc)[:512],
                    },
                )
        finally:
            if record.get("metadata_pending"):
                if record["terminal"]:
                    self.box._invalidate_spoolman(record["slot"])
            elif record["state"] != "resolving_metadata":
                if self.active == record["request_id"]:
                    self.active = None

    def _filament(self, record):
        engine = self.box.change_engine
        previous = getattr(engine, "service_temperature_floor", None)
        engine.service_temperature_floor = record["request"].get("temperature")
        try:
            command = self.gcode.create_gcode_command("BOX_API", "BOX_API", {})
            if record["request"]["operation"] == "load":
                result = engine.select_slot(
                    command, record["slot"], flush=True
                )
            else:
                result = engine.unload(
                    command, expected_slot=record["slot"],
                    partial_recovery_slot=record.get("partial_recovery_slot"))
            self._context(record)
            if result is False:
                status = engine.operation_status(self.reactor.monotonic())
                waiting = status is not None and status["state"] == "waiting"
                self._finish(
                    record,
                    "waiting_for_user" if waiting else "failed",
                    result={"recovery": engine.recovery_status()},
                )
        finally:
            engine.service_temperature_floor = previous

    def _rfid(self, record):
        slot = record["slot"]
        address, local = self.box._address_slot(slot)
        with self.box._operation():
            self.box.read_live_state(include_topology=True)
            self._context(record)
            reply = self.box.box_replies.get(address)
            if reply is None or reply.box_state != 0:
                if reply is None:
                    message = "The selected CFS is not responding. Try again."
                elif reply.downstream_mask:
                    message = (
                        "Loaded filament is blocking the RFID read. "
                        "Unload the filament and try again."
                    )
                else:
                    message = (
                        "Wait until the selected CFS is idle and try again."
                    )
                raise APIError("busy", message)
            record["rfid_returned"] = False
            record["rfid_outcome"] = None

            def resolved(selected, outcome):
                if selected != slot:
                    return
                if outcome == "pending":
                    record["metadata_pending"] = True
                    return
                record["metadata_pending"] = False
                if record["terminal"]:
                    if self.active == record["request_id"]:
                        self.active = None
                    return
                record["rfid_outcome"] = outcome
                if record["rfid_returned"]:
                    self._complete_rfid(record)

            self.box._force_rfid_results(
                address,
                self.box.drivers[address],
                1 << local,
                "API refresh",
                on_result=resolved,
                validate=lambda: self._context(record),
            )
            self._context(record)
            record["rfid_returned"] = True
            if record["rfid_outcome"] is None:
                record["state"] = "resolving_metadata"
            else:
                self._complete_rfid(record)

    def _complete_rfid(self, record):
        try:
            self._context(record)
            outcome = record["rfid_outcome"]
            state = (
                "succeeded"
                if outcome in ("applied", "no_tag")
                else "waiting_for_user" if outcome == "unmapped" else "failed"
            )
            self._finish(
                record,
                state,
                result={
                    "outcome": outcome,
                    "profile": self._profile(record["slot"]),
                },
            )
        except Exception as exc:
            self._finish(
                record,
                "failed",
                error={"code": "metadata_failed", "message": str(exc)[:512]},
            )
        if record.get("rfid_returned") and self.active == record["request_id"]:
            self.active = None

    def result(self, request):
        self._schema(request, ("request_id",))
        record = self._record(request.get("request_id"))
        if record is None:
            raise APIError("unknown_request", "Request has not been accepted")
        return {"operation": self._view(record)}

    def cancel(self, request):
        self._schema(request, ("request_id",))
        record = self._record(request.get("request_id"))
        if record is None:
            raise APIError("unknown_request", "Request has not been accepted")
        if not record["terminal"]:
            record["cancel_requested"] = True
            if record["state"] in ("accepted", "resolving_metadata"):
                if record["state"] == "resolving_metadata":
                    self.box._invalidate_spoolman(record["slot"])
                self._finish(record, "cancelled")
        return {"operation": self._view(record)}

    def _connection_lost(self, *args):
        record = self.records.get(self.active)
        if record is not None and not record["terminal"]:
            metadata = record["state"] == "resolving_metadata"
            record["uncertain"] = record["started"]
            self._finish(
                record,
                "failed",
                error={
                    "code": "connection_lost",
                    "message": "Backend disconnected",
                },
            )
            if metadata:
                self.box._invalidate_spoolman(record["slot"])

    def _view(self, record, eventtime=None):
        result = {
            key: copy.deepcopy(record[key])
            for key in (
                "request_id",
                "request",
                "state",
                "terminal",
                "started",
                "cancel_requested",
                "uncertain",
                "result",
                "error",
                "progress",
            )
        }
        operation = self.box.change_engine.operation
        if (
            not record["terminal"]
            and record["started"]
            and record["request"]["operation"] in ("load", "unload")
            and operation is not None
            and operation is not record["native_before"]
        ):
            result["progress"] = operation.status(
                self.reactor.monotonic() if eventtime is None else eventtime
            )
        return result

    def get_status(self, eventtime):
        return {
            "api_version": API_VERSION,
            "api_revision": API_REVISION,
            "session_id": self.session,
            "next_request_id": "%s:%d" % (self.session, self.sequence),
            "topology": self._topology(),
            "history_limit": RESULT_LIMIT,
            "backend_ready": (
                self.box.drivers_ready and not self.printer.is_shutdown()
            ),
            "active_request_id": self.active,
            "capabilities": {
                "operations": ["rfid_refresh", "load", "unload"],
                "profile_write": [*PROFILE_FIELDS, "target_temp"],
                "profile_read_only": list(READ_ONLY_FIELDS),
                "profile_unsupported": list(UNSUPPORTED_FIELDS),
                "temperature_policy": "minimum_service_temperature",
                "cancel_policy": "cooperative",
            },
            "results": [
                self._view(record, eventtime)
                for record in self.records.values()
            ],
        }

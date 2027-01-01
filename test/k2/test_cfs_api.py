# Shared CFS API regressions; all backend and controller I/O is simulated.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import copy
import json
from pathlib import Path
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest import mock

import test_cfs_lifecycle as lifecycle
import test_cfs_pipeline as pipeline
from extras import box_api
from gcode import CommandError, GCodeCommand
from webhooks import WebHooks, WebRequest


class Mutex:
    def __init__(self):
        self.busy = False

    def test(self):
        return self.busy

    def __enter__(self):
        self.busy = True

    def __exit__(self, *args):
        self.busy = False


class CFSAPITests(unittest.TestCase):
    def setUp(self):
        lifecycle.CFSLifecycleTests.setUp(self)
        self.api = self.box.api
        self.box.drivers_ready = True
        self.box.drivers = {1: mock.Mock()}
        self.box.box_ids = {1: bytes(range(12))}
        self.printer.objects["print_stats"] = SimpleNamespace(state="standby")
        self.printer.objects["filament_switch_sensor filament_sensor"] = (
            SimpleNamespace(
                runout_helper=SimpleNamespace(
                    min_event_systime=0.0, event_delay=3.0
                )
            )
        )
        self.printer.objects["pause_resume"].is_paused = False
        self.printer.objects["heaters"] = SimpleNamespace(
            lookup_heater=lambda name: SimpleNamespace(
                min_extrude_temp=170.0, max_temp=350.0
            )
        )
        self.mutex = Mutex()
        self.printer.gcode.get_mutex.return_value = self.mutex
        self.engine = self.box.change_engine
        self.engine.select_slot = mock.Mock(return_value=True)
        self.engine.unload = mock.Mock(return_value=None)
        self.callbacks = self.printer.reactor.callbacks
        self.callbacks.clear()

    def request(self, operation="load", slot=0, **kw):
        return dict(
            api_version=1,
            request_id=self.api.info()["next_request_id"],
            operation=operation,
            slot=slot,
            topology=self.api.info()["topology"],
            **kw
        )

    def run_request(self, request=None):
        request = self.request() if request is None else request
        self.api.submit(request)
        self.callbacks.pop(0)(100.0)
        return self.api.result(
            dict(api_version=1, request_id=request["request_id"])
        )["operation"]

    def assert_error(self, code, function, *args, **kwargs):
        with self.assertRaises(box_api.APIError) as caught:
            function(*args, **kwargs)
        self.assertEqual(caught.exception.code, code)

    def test_guarded_slot_writes_follow_the_live_print_assignment(self):
        stats = self.printer.objects["print_stats"]
        self.box.drivers[4] = mock.Mock()
        self.box.box_ids[4] = bytes(range(12, 24))
        stats.state = "printing"
        self.engine.tool_map = {0: 0, 1: 12}
        self.engine.mapping_filename = "mapped.gcode"
        self.engine.active_slot = 0
        self.box.path_owner = 3
        fields = {"GUARD_PRINT": "1", "MATERIAL": "PLA", "COLOR": "112233"}
        for slot, allowed in ((0, False), (12, False), (3, False), (13, True)):
            with self.subTest(slot=slot):
                gcmd = GCodeCommand(self.printer.gcode, "", "", {
                    **fields, "SLOT": str(slot),
                }, False)
                if allowed:
                    self.box.cmd_slot_set(gcmd)
                    self.assertEqual(self.box.profile(slot)["material"], "PLA")
                else:
                    with self.assertRaisesRegex(CommandError, "assigned"):
                        self.box.cmd_slot_set(gcmd)
                if allowed:
                    self.box.cmd_slot_clear(gcmd)
                    self.assertFalse(self.box.profile(slot)["material"])
                else:
                    with self.assertRaisesRegex(CommandError, "assigned"):
                        self.box.cmd_slot_clear(gcmd)
        self.assertEqual(
            self.box.get_status(0.)["print_locked_slots"], [0, 3, 12]
        )
        stats.state = "paused"
        self.engine.tool_map[1] = 13
        with self.assertRaisesRegex(CommandError, "assigned"):
            self.box.cmd_slot_set(gcmd)
        self.assertFalse(self.box.profile(13)["material"])
        stats.state = "printing"
        self.engine.active_slot = 13
        self.assertEqual(
            self.box.get_status(0.)["print_locked_slots"], [0, 3, 13]
        )
        stats.state = "complete"
        self.assertEqual(self.box.get_status(0.)["print_locked_slots"], [])
        self.box.cmd_slot_set(gcmd)
        self.assertEqual(self.box.profile(13)["material"], "PLA")

    def test_ordinary_profile_revision_tracks_physical_reinsertion(self):
        self.box.store.set_setting("rfid_insert_reading_enabled", False)
        self.box._reconcile_presence(1, 1)
        get = dict(api_version=1, slot=0)
        current = self.api.profile(get)
        external = self.api.profile(dict(api_version=1, slot="external"))
        self.box._reconcile_presence(1, 0)
        self.box._reconcile_presence(1, 1)
        replacement = self.api.profile(get)
        self.assertEqual(current["profile"], replacement["profile"])
        request = dict(get, topology=current["topology"],
                       if_revision=current["revision"],
                       changes={"material": "PLA", "color": "#C12E1F"})
        with self.assertRaises(box_api.APIError) as caught:
            self.api.profile(request)
        self.assertEqual(caught.exception.code, "profile_conflict")
        self.assertNotEqual(current["revision"], replacement["revision"])
        # A queued removal/insertion without a changed presence mask also
        # invalidates an otherwise identical open profile.
        self.box._handle_slot_events(1, (2, 0, 0, 0))
        self.box._handle_slot_events(1, (1, 0, 0, 0))
        request["if_revision"] = replacement["revision"]
        with self.assertRaises(box_api.APIError) as caught:
            self.api.profile(request)
        self.assertEqual(caught.exception.code, "profile_conflict")
        request["if_revision"] = self.api.profile(get)["revision"]
        self.assertEqual(self.api.profile(request)["profile"]["material"],
                         "PLA")
        self.assertEqual(self.api.profile(
            dict(api_version=1, slot="external"))["revision"],
            external["revision"])

    def test_settled_pause_allows_assigned_physical_profile_save_only(self):
        self.printer.objects["print_stats"].state = "paused"
        pause = self.box.pause_resume
        pause.is_paused = True
        self.engine.mapping_filename = "mapped.gcode"
        self.engine.tool_map = {0: 0}
        self.box.snapshot = lifecycle.box.BoxSnapshot(
            data_ready=True, loaded_slot=0, slot_mask=1)
        self.printer.objects["toolhead"] = mock.Mock()
        busy = self.printer.objects["toolhead"].check_busy
        busy.return_value = (0., 0., True)
        command = GCodeCommand(self.printer.gcode, "", "", {
            "SLOT": "0", "GUARD_PRINT": "1",
            "MATERIAL": "PLA", "COLOR": "112233",
        }, False)
        self.assertEqual(self.box.get_status(0.)[
            "paused_profile_editable_slots"], [0])
        self.box.cmd_slot_set(command)
        self.assertEqual(self.box.profile(0)["material"], "PLA")
        self.assertEqual(self.engine.tool_map, {0: 0})
        self.assertEqual(self.box.get_status(0.)["print_locked_slots"], [0])
        with self.assertRaisesRegex(CommandError, "assigned"):
            self.box.cmd_slot_clear(command)

        current = self.api.profile(dict(api_version=1, slot=0))
        edit = dict(api_version=1, slot=0, topology=current["topology"],
                    if_revision=current["revision"],
                    changes={"color": "#654321"})
        self.assertEqual(self.api.profile(edit)["profile"]["color"], "#654321")
        for label, target, attr, invalid in (
            ("pause pending", pause, "is_paused", False),
            ("cancel pending", pause, "cancel_request_pending", True),
            ("unassigned", self.engine, "mapping_filename", None),
            ("offline", self.box, "drivers_ready", False),
            ("operation", self.box, "operation_depth", 1),
            ("RFID", self.box, "rfid_identified", {0}),
            ("RFID pending", self.box, "rfid_pending", {0}),
            ("empty", self.box, "snapshot",
             lifecycle.box.BoxSnapshot(data_ready=True)),
            ("parking", busy, "return_value", (1., 0., False)),
        ):
            with self.subTest(label=label), mock.patch.object(
                    target, attr, invalid):
                self.assertEqual(self.box._paused_profile_editable_slots(), [])
                with self.assertRaises(CommandError):
                    self.box.cmd_slot_set(command)
                current = self.api.profile(dict(api_version=1, slot=0))
                edit["if_revision"] = current["revision"]
                if label == "operation":
                    self.assert_error("busy", self.api.profile, edit)
                else:
                    self.assert_error("print_slot_locked",
                                      self.api.profile, edit)
        self.assertEqual(self.box.profile(0)["color"], "#654321")

    def _external_pause(self):
        from extras.print_watch import load_config
        from test_thermal_supervision import config_for
        objects = self.printer.objects
        objects["webhooks"] = mock.Mock()
        watch = objects["print_watch"] = load_config(
            config_for(self.printer, "print_watch", {}))
        objects["print_stats"].state = "paused"
        objects["print_stats"].print_start_time = 50.
        objects["print_stats"].info_current_layer = 2
        self.box.pause_resume.is_paused = True
        head = objects["toolhead"]
        head.get_status.return_value = {
            "homed_axes": "xyz", "position": [10., 20., 30., 0.]}
        head.check_busy.return_value = (0., 100., True)
        objects["gcode_move"] = SimpleNamespace(
            saved_states={"PAUSE_STATE": {"last_position": [1, 2, 20]}},
            last_position=[10, 20, 30])
        ext = self.box.external_slot
        self.engine.mapping_filename = "mapped.gcode"
        self.engine.tool_map = {0: ext, 1: 0}
        self.engine.active_tool, self.engine.active_slot = 0, ext
        self.engine.parsed_epoch = 50.
        self.engine.temp_print = [215, 225]
        self.box.snapshot = lifecycle.box.BoxSnapshot(
            data_ready=True, loaded_slot=ext, slot_mask=1,
            filament_detected=True)
        return ext, watch

    def _external_profile_edit(self):
        current = self.api.profile(dict(api_version=1, slot="external"))
        return dict(api_version=1, slot="external",
                    topology=current["topology"],
                    if_revision=current["revision"],
                    changes={"material": "PETG", "color": "#654321",
                             "target_temp": 245})

    def test_settled_external_profile_save_preserves_active_identity(self):
        slot, watch = self._external_pause()
        self.box.set_profile(slot, dict(
            material="PLA", color="#112233", spoolman_id=17))
        self.box.set_hotend_filament(slot, 215)
        old = self.box.hotend_filament()
        self.box.last_loaded_slot = slot
        self.box._set_active_spool = mock.Mock()
        self.assertEqual(watch._paused_service(0.), "motion")
        self.assertEqual(self.box.get_status(0.)[
            "paused_profile_editable_slots"], [0, slot])
        saved = self.api.profile(self._external_profile_edit())["profile"]
        self.assertEqual(saved["material"], "PETG")
        self.assertEqual(saved["target_temperature"], 245)
        self.assertEqual(self.box.profile(slot)["spoolman_id"], 17)
        self.assertEqual(self.engine._effective_temp(slot), 215)
        self.assertEqual(self.box.hotend_filament(), old)
        self.assertEqual(self.box.last_loaded_slot, slot)
        self.assertEqual(self.engine.tool_map, {0: slot, 1: 0})
        self.box._set_active_spool.assert_not_called()

        command = GCodeCommand(self.printer.gcode, "", "", {
            "SLOT": str(slot), "GUARD_PRINT": "1",
            "MATERIAL": "PETG", "COLOR": "123456", "SPOOLMAN_ID": "18",
        }, False)
        self.box.cmd_slot_set(command)
        self.assertEqual(self.box.profile(slot)["spoolman_id"], 18)
        self.assertEqual(self.box.hotend_filament(), old)
        self.box._set_active_spool.assert_not_called()
        with self.assertRaisesRegex(CommandError, "assigned"):
            self.box.cmd_slot_clear(command)
        self.assertEqual(self.box.get_status(0.)["print_locked_slots"],
                         [0, slot])

    def test_external_profile_save_requires_current_settled_service(self):
        slot, watch = self._external_pause()
        objects = self.printer.objects
        engine = self.engine
        pause = self.box.pause_resume
        busy = objects["toolhead"].check_busy
        for label, obj, attr, invalid in (
            ("printing", objects["print_stats"], "state", "printing"),
            ("unsettled", pause, "is_paused", False),
            ("cancel", pause, "cancel_request_pending", True),
            ("motion", busy, "return_value", (101., 100., False)),
            ("operation", self.box, "operation_depth", 1),
            ("unhomed", objects["toolhead"].get_status, "return_value",
             {"homed_axes": "xy"}),
            ("no clearance", objects["gcode_move"], "last_position",
             [10, 20, 21]),
            ("bed blocked", watch, "blocked", True),
            ("sensor unavailable", self.box, "snapshot",
             lifecycle.box.BoxSnapshot(
                 data_ready=True, loaded_slot=slot, slot_mask=1)),
            ("path conflict", self.box, "path_conflict", ([1], "conflict")),
            ("shutdown", self.printer, "shutdown", "fault"),
        ):
            with self.subTest(label=label), mock.patch.object(
                    obj, attr, invalid):
                self.assertNotIn(slot,
                                 self.box._paused_profile_editable_slots())
                edit = self._external_profile_edit()
                self.assert_error("busy" if label == "operation"
                                  else "print_slot_locked",
                                  self.api.profile, edit)
        # A mapped future spool is not the current or recovery target.
        engine.active_slot = 0
        self.box.snapshot = lifecycle.box.BoxSnapshot(
            data_ready=True, loaded_slot=0, slot_mask=1,
            filament_detected=True)
        self.assertNotIn(slot, self.box._paused_profile_editable_slots())
        self.assert_error("print_slot_locked", self.api.profile,
                          self._external_profile_edit())

    def test_external_replacement_target_is_editable_only_while_waiting(self):
        from extras.box_change import ChangeRequest, ResumeRecovery
        slot, watch = self._external_pause()
        engine = self.engine
        engine.active_slot = 0
        engine.tool_map = {0: 0}
        self.box.snapshot = lifecycle.box.BoxSnapshot(
            data_ready=True, loaded_slot=-1, filament_detected=False)
        engine.resume_recovery = ResumeRecovery(slot, "replace", True,
                                                 "Insert filament")
        engine.filament_prompt_open = {"kind": "insert", "start": False}
        self.assertEqual(watch._paused_service(0.), "motion")
        self.assertEqual(self.box._paused_profile_editable_slots(), [slot])
        engine.pending = ChangeRequest(slot, 0, True, True,
                                       last_step="attendance")
        engine.operation = SimpleNamespace(state="waiting")
        self.assertEqual(watch._paused_service(0.), "motion")
        self.assertEqual(self.box._paused_profile_editable_slots(), [slot])
        self.assertEqual(self.api.profile(self._external_profile_edit())[
            "profile"]["material"], "PETG")
        engine.operation.state = "running"
        self.assertNotIn(slot, self.box._paused_profile_editable_slots())
        self.assert_error("busy", self.api.profile,
                          self._external_profile_edit())

    def test_initial_external_insert_save_stays_unlocked(self):
        slot = self.box.external_slot
        self.engine.filament_prompt_open = {"kind": "insert", "start": True}
        self.engine.external_start_pending = True
        self.assertEqual(self.box._print_locked_slots(), [])
        self.assertEqual(self.box._paused_profile_editable_slots(), [])
        self.assertEqual(self.api.profile(self._external_profile_edit())[
            "profile"]["material"], "PETG")

    def test_paused_runout_reserves_the_recovery_slot_on_another_unit(self):
        self.box.drivers[4] = mock.Mock()
        self.box.box_ids[4] = bytes(range(12, 24))
        self.printer.objects["print_stats"].state = "paused"
        self.engine.tool_map = {0: 0}
        self.engine.mapping_filename = "mapped.gcode"
        self.engine.pending = SimpleNamespace(
            print_context=True, source=0, target=13
        )
        self.assertEqual(self.box.get_status(0.)["print_locked_slots"], [0, 13])
        command = GCodeCommand(self.printer.gcode, "", "", {
            "SLOT": "13", "GUARD_PRINT": "1",
        }, False)
        with self.assertRaisesRegex(CommandError, "assigned"):
            self.box.cmd_slot_clear(command)
        self.engine.pending = None
        self.engine.block_resume("Runout", target=13, automatic=True)
        with self.assertRaisesRegex(CommandError, "assigned"):
            self.box.cmd_slot_clear(command)

    def test_external_rfid_profile_is_editable_when_print_uses_a_cfs_slot(self):
        slot = self.box.external_slot
        stats = self.printer.objects["print_stats"]
        stats.state = "printing"
        self.engine.mapping_filename = "mapped.gcode"
        self.engine.tool_map = {0: slot}
        self.box.set_profile(slot, dict(material="PLA", color="#123456",
                                        rfid_identified=True))
        current = self.api.profile(dict(api_version=1, slot="external"))
        edit = dict(api_version=1, slot="external",
                    topology=current["topology"],
                    if_revision=current["revision"],
                    changes={"color": "#654321"})
        self.assert_error("print_slot_locked", self.api.profile, edit)
        self.engine.tool_map = {0: 0}
        saved = self.api.profile(edit)["profile"]
        self.assertEqual(saved["color"], "#654321")
        self.assertFalse(saved.get("rfid_identified"))

    def test_implicit_tool_assignments_block_guarded_slot_edits(self):
        stats = self.printer.objects["print_stats"]
        self.engine.active_slot = 0
        self.box.set_profile(1, dict(material="PLA", color="#112233"))
        command = GCodeCommand(self.printer.gcode, "", "", {
            "SLOT": "1", "GUARD_PRINT": "1",
        }, False)
        for state in ("printing", "paused"):
            with self.subTest(state=state):
                stats.state = state
                self.assertIsNone(self.box.get_status(0.)["print_locked_slots"])
                with self.assertRaisesRegex(
                    CommandError, "no confirmed slot assignments"
                ):
                    self.box.cmd_slot_clear(command)
                self.assertEqual(self.box.profile(1)["material"], "PLA")
        stats.state = "complete"
        self.box.cmd_slot_clear(command)
        self.assertFalse(self.box.profile(1)["material"])

    def test_real_webhooks_list_endpoints_and_envelopes(self):
        hooks = WebHooks.__new__(WebHooks)
        hooks._endpoints = {}
        self.api.register_endpoints(hooks)
        listing = WebRequest(None, b'{"id":1,"method":"list_endpoints"}')
        hooks._handle_list_endpoints(listing)
        self.assertEqual(
            set(listing.response["endpoints"]),
            {
                "box/api/" + name
                for name in ("info", "profile", "submit", "result", "cancel")
            },
        )
        request = WebRequest(
            None,
            json.dumps(
                dict(
                    id=2,
                    method="box/api/profile",
                    params=dict(request=dict(api_version=2, slot=0)),
                )
            ).encode(),
        )
        hooks._endpoints[request.method](request)
        self.assertFalse(request.response["ok"])
        self.assertEqual(
            request.response["error"]["code"], "unsupported_version"
        )
        request = WebRequest(None, b'{"method":"box/api/info"}')
        hooks._endpoints[request.method](request)
        self.assertTrue(request.response["ok"])
        self.assertEqual(request.response["api_version"], 1)
        self.assertIs(self.printer.objects["box_api"], self.api)

    def test_ack_does_not_execute_and_duplicate_never_replays(self):
        request = self.request()
        result = self.api.submit(request)["operation"]
        self.assertEqual(result["state"], "accepted")
        self.assertFalse(result["terminal"])
        self.engine.select_slot.assert_not_called()
        self.api.submit(copy.deepcopy(request))
        self.assertEqual(len(self.callbacks), 1)
        self.callbacks.pop()(100.0)
        result = self.api.submit(request)["operation"]
        self.assertEqual(result["state"], "succeeded")
        self.engine.select_slot.assert_called_once()
        self.assertEqual(self.callbacks, [])
        changed = dict(request, slot=1)
        self.assert_error("id_conflict", self.api.submit, changed)

    def test_bounded_history_rejects_expired_and_other_boot_ids(self):
        first = self.request()
        self.run_request(first)
        for unused in range(box_api.RESULT_LIMIT):
            self.run_request()
        self.assertEqual(len(self.api.get_status(100.0)["results"]), 32)
        self.assert_error("result_expired", self.api.submit, first)
        request = self.request()
        request["request_id"] = "another_boot:1"
        self.assert_error("unknown_session", self.api.submit, request)
        self.assertEqual(self.engine.select_slot.call_count, 33)

    def test_busy_does_not_consume_id_and_queued_cancel_is_bounded(self):
        request = self.request()
        self.api.submit(request)
        next_request = self.request()
        self.assert_error("busy", self.api.submit, next_request)
        result = self.api.cancel(
            dict(api_version=1, request_id=request["request_id"])
        )["operation"]
        self.assertEqual(result["state"], "cancelled")
        self.assertFalse(result["started"])
        # Queued cancellation must not abort an unrelated native command.
        self.box.check_operation_abort(self.box.fault_generation)
        self.assert_error("busy", self.api.submit, next_request)
        self.assertEqual(len(self.callbacks), 1)
        self.callbacks.pop()(100.0)
        self.assertIsNone(self.api.active)
        self.engine.select_slot.assert_not_called()
        self.assertEqual(
            self.api.info()["next_request_id"], next_request["request_id"]
        )

    def test_cancel_or_disconnect_while_waiting_for_mutex_never_executes(self):
        for disconnect in (False, True):
            request = self.request()
            self.api.submit(request)
            original_enter = self.mutex.__enter__

            def acquire_after_yield():
                original_enter()
                if disconnect:
                    self.api._connection_lost()
                else:
                    self.api.cancel(
                        dict(api_version=1, request_id=request["request_id"])
                    )

            with mock.patch.object(
                Mutex, "__enter__", side_effect=acquire_after_yield
            ):
                self.callbacks.pop()(100.0)
            result = self.api.submit(request)["operation"]
            self.assertEqual(
                result["state"], "failed" if disconnect else "cancelled"
            )
            self.assertTrue(result["terminal"])
            self.assertFalse(result["started"])
            self.assertIsNone(result["progress"])
            self.assertIsNone(self.api.active)
            self.engine.select_slot.assert_not_called()

    def test_context_is_revalidated_before_execution(self):
        request = self.request()
        self.api.submit(request)
        self.engine.operation = SimpleNamespace(
            state="waiting", status=lambda time: dict(step="unrelated")
        )
        self.box._connection_generation += 1
        self.callbacks.pop()(100.0)
        result = self.api.result(
            dict(api_version=1, request_id=request["request_id"])
        )["operation"]
        self.assertEqual(result["error"]["code"], "stale_topology")
        self.assertFalse(result["started"])
        self.assertIsNone(result["progress"])
        self.engine.select_slot.assert_not_called()

    def test_fault_generation_is_captured_at_acceptance(self):
        request = self.request()
        self.api.submit(request)
        self.box.fault_generation += 1
        self.callbacks.pop()(100.0)
        result = self.api.submit(request)["operation"]
        self.assertEqual(result["state"], "failed")
        self.engine.select_slot.assert_not_called()

    def test_temperature_floor_is_validated_and_restored(self):
        self.engine.service_temperature_floor = 190
        observed = []
        self.engine.select_slot.side_effect = lambda *a, **k: observed.append(
            self.engine.service_temperature_floor
        )
        result = self.run_request(self.request(temperature=225.5))
        self.assertEqual(result["state"], "succeeded")
        self.assertEqual(observed, [225.5])
        self.assertEqual(self.engine.service_temperature_floor, 190)
        for temperature in (
            True,
            169,
            350.1,
            float("nan"),
            float("inf"),
            10**400,
            "220",
        ):
            self.assert_error(
                "invalid_temperature",
                self.api.submit,
                self.request(temperature=temperature),
            )
        self.assertEqual(self.engine.select_slot.call_count, 1)

    def test_unload_and_external_are_delegated(self):
        self.run_request(self.request("unload", "loaded"))
        self.assertIsNone(self.engine.unload.call_args.kwargs["expected_slot"])
        self.run_request(self.request("unload", "external"))
        self.assertEqual(
            self.engine.unload.call_args.kwargs["expected_slot"],
            self.box.external_slot,
        )
        self.run_request(self.request(slot="external"))
        self.assertEqual(
            self.engine.select_slot.call_args.args[1], self.box.external_slot
        )
        self.assert_error(
            "unknown_slot", self.api.submit, self.request(slot=4)
        )
        self.assert_error(
            "invalid_slot",
            self.api.submit,
            self.request("rfid_refresh", "external"),
        )

    def test_printing_homing_offline_and_native_operation_are_unavailable(
        self,
    ):
        self.printer.objects["print_stats"].state = "printing"
        self.assert_error("printing", self.api.submit, self.request())
        self.printer.objects["print_stats"].state = "paused"
        self.printer.objects["homing"] = SimpleNamespace(
            has_active_homing_session=lambda: True
        )
        self.assert_error("busy", self.api.submit, self.request())
        del self.printer.objects["homing"]
        self.box.operation_depth = 1
        self.assert_error("busy", self.api.submit, self.request())
        self.box.operation_depth = 0
        self.box.drivers_ready = False
        self.assert_error("not_ready", self.api.submit, self.request())
        del self.printer.objects["heaters"]
        self.assert_error(
            "not_ready",
            self.api.submit,
            self.request(slot="external", temperature=220),
        )

    def test_gcode_manual_controls_share_api_printing_guard(self):
        self.printer.objects['print_stats'].state = 'printing'
        self.box.physical_load = mock.Mock()
        for handler in (self.box.cmd_select_slot, self.box.cmd_load,
                        self.box.cmd_unload):
            command = GCodeCommand(self.printer.gcode, 'TEST', '',
                                   {'SLOT': '0'}, False)
            with self.subTest(handler=handler.__name__):
                with self.assertRaisesRegex(
                        CommandError, 'Pause the print before changing'):
                    handler(command)
        self.engine.select_slot.assert_not_called()
        self.engine.unload.assert_not_called()
        self.box.physical_load.assert_not_called()

    def test_failed_print_change_keeps_automatic_manual_requests_locked(self):
        from extras.box_change import ChangeRequest, ResumeRecovery
        self.printer.objects["print_stats"].state = "paused"
        self.box.pause_resume.is_paused = True
        self.engine.pending = ChangeRequest(
            target=2, source=0, flush=True, print_context=True,
            last_step="unload", last_error="Tail not clear")
        self.engine.resume_recovery = ResumeRecovery(
            2, "Tail not clear", True, "Retry")
        self.engine.operation = SimpleNamespace(state="failed")
        for operation in ("load", "unload", "rfid_refresh"):
            with self.subTest(operation=operation):
                self.assert_error("busy", self.api.submit,
                                  self.request(operation))
        self.assert_error("busy", self.api.require_manual_operation,
                          unload=True)
        self.engine.pending = self.engine.resume_recovery = None
        self.engine.operation = None
        self.assertIsNone(self.api.require_manual_operation())

    def test_gcode_manual_controls_delegate_while_paused(self):
        self.printer.objects['print_stats'].state = 'paused'
        load = GCodeCommand(self.printer.gcode, 'BOX_SELECT_SLOT', '',
                            {'SLOT': '0'}, False)
        self.box.cmd_select_slot(load)
        self.assertEqual(self.engine.select_slot.call_args.args[1:],
                         (0, True, None))
        unload = GCodeCommand(self.printer.gcode, 'BOX_UNLOAD', '', {}, False)
        self.box.cmd_unload(unload)
        self.engine.unload.assert_called_once_with(
            unload, manual=False, cfs_only=False, partial_recovery_slot=None)

    def test_paused_api_source_selection_keeps_existing_operation_guards(self):
        self.printer.objects["print_stats"].state = "paused"
        self.box.pause_resume.is_paused = True
        for slot in (0, "external"):
            with self.subTest(slot=slot):
                expected = (self.box.external_slot
                            if slot == "external" else slot)
                self.run_request(self.request("load", slot))
                self.assertEqual(
                    self.engine.select_slot.call_args.args[1], expected)
                self.run_request(self.request("unload", slot))
                self.assertEqual(
                    self.engine.unload.call_args.kwargs["expected_slot"],
                    expected)
                self.box.operation_depth = 1
                self.assert_error("busy", self.api.submit,
                                  self.request("load", slot))
                self.box.operation_depth = 0
                self.printer.objects["print_stats"].state = "printing"
                self.assert_error("printing", self.api.submit,
                                  self.request("load", slot))
                self.printer.objects["print_stats"].state = "paused"

    def test_gcode_manual_controls_do_not_overtake_queued_api_request(self):
        self.api.submit(self.request())
        command = GCodeCommand(self.printer.gcode, 'BOX_UNLOAD', '', {}, False)
        with self.assertRaisesRegex(CommandError, 'request is already'):
            self.box.cmd_unload(command)
        self.engine.unload.assert_not_called()

    def test_waiting_and_failure_are_terminal_and_restore_temperature(self):
        self.engine.select_slot.return_value = False
        self.engine.operation = SimpleNamespace(
            state="waiting", status=lambda time: dict(state="waiting", step=3)
        )
        result = self.run_request()
        self.assertEqual(result["state"], "waiting_for_user")
        self.assertTrue(result["terminal"])
        self.engine.operation = None
        self.engine.select_slot.side_effect = RuntimeError("native failure")
        result = self.run_request(self.request(temperature=230))
        self.assertEqual(result["state"], "failed")
        self.assertTrue(result["uncertain"])
        self.assertIsNone(self.engine.service_temperature_floor)

    def test_running_progress_duplicate_and_cooperative_cancel(self):
        request = self.request()

        def execute(*a, **kw):
            self.engine.operation = SimpleNamespace(
                state="running",
                status=lambda time: dict(state="running", step=2),
            )
            result = self.api.submit(request)["operation"]
            self.assertEqual(result["progress"]["step"], 2)
            self.assertEqual(result["state"], "running")
            self.api.cancel(
                dict(api_version=1, request_id=request["request_id"])
            )
            # Native workflows may catch aborts and return False.
            return False

        self.engine.select_slot.side_effect = execute
        result = self.run_request(request)
        self.assertEqual(result["state"], "cancelled")
        self.assertTrue(result["uncertain"])
        self.engine.select_slot.assert_called_once()

    def test_native_fault_is_not_misreported_as_cancellation(self):
        request = self.request()

        def execute(*a, **kw):
            self.api.cancel(
                dict(api_version=1, request_id=request["request_id"])
            )
            self.box.fault_generation += 1
            return False

        self.engine.select_slot.side_effect = execute
        self.assertEqual(self.run_request(request)["state"], "failed")

    def test_disconnect_retains_uncertain_result_without_retry(self):
        request = self.request()
        self.engine.select_slot.side_effect = lambda *a, **k: (
            self.printer.send_event("serial_485:disconnect", "test")
        )
        result = self.run_request(request)
        self.assertEqual(result["state"], "failed")
        self.assertTrue(result["uncertain"])
        self.assertEqual(result["error"]["code"], "connection_lost")
        self.api.submit(request)
        self.engine.select_slot.assert_called_once()

    def read_profile(self):
        return self.api.profile(dict(api_version=1, slot=0))

    def update_profile(self, changes, **kw):
        current = self.read_profile()
        request = dict(
            api_version=1,
            slot=0,
            changes=changes,
            if_revision=current["revision"],
            topology=current["topology"],
        )
        request.update(kw)
        return self.api.profile(request)

    def test_profile_atomic_update_readback_and_field_policy(self):
        self.box.set_profile(
            0, dict(material="PLA", spoolman_id=42, rfid_reserve="RFID-42")
        )
        result = self.update_profile(
            dict(
                material=" petg ",
                color="12abef",
                brand="Example",
                name="Spool",
            )
        )
        profile = result["profile"]
        self.assertEqual(profile["material"], "PETG")
        self.assertEqual(profile["color"], "#12ABEF")
        self.assertEqual(profile["spoolman_id"], 42)
        self.assertEqual(profile["rfid_reserve"], "RFID-42")
        self.assertEqual(
            profile["target_temperature"], self.box.slot_target_temp(0)
        )
        for field in box_api.UNSUPPORTED_FIELDS:
            self.assertIsNone(profile[field])
            self.assert_error(
                "unsupported_field", self.update_profile, {field: 220}
            )
        for field in box_api.READ_ONLY_FIELDS:
            self.assert_error(
                "read_only_field", self.update_profile, {field: 220}
            )
        self.assert_error(
            "profile_conflict",
            self.update_profile,
            {"name": "New"},
            if_revision="obsolete",
        )
        self.assert_error(
            "stale_topology",
            self.update_profile,
            {"name": "New"},
            topology="obsolete",
        )

    def test_catalog_temperature_does_not_overwrite_family_defaults(self):
        catalog = self.printer.objects["filament_catalog"]
        self.assertEqual(catalog.normalize_code("x01001"), "01001")
        self.assertEqual(catalog.resolve_rfid("01001")["name"], "Hyper PLA")
        self.assertNotIn("rfid", catalog.get_status(0))
        updated = self.update_profile({"material": "PLA", "target_temp": 215})
        self.assertEqual(updated["profile"]["target_temperature"], 215)
        self.assertEqual(self.box.store.materials["PLA"]["target_temp"], 220)
        self.assert_error("invalid_temperature", self.update_profile,
                          {"target_temp": 351})
        updated = self.update_profile({"target_temp": None})
        self.assertEqual(updated["profile"]["target_temperature"], 220)

    def test_failed_profile_persistence_restores_memory_and_file(self):
        self.update_profile({"name": "Before"})
        before = self.read_profile()
        path = Path(self.box.store.path)
        disk = path.read_bytes()
        with mock.patch("extras.box.os.replace", side_effect=OSError("disk")):
            self.assert_error(
                "persistence_failed", self.update_profile, {"name": "After"}
            )
        self.assertEqual(self.read_profile(), before)
        self.assertEqual(path.read_bytes(), disk)

    def test_profile_validation_and_serialization(self):
        for changes in (
            {"name": "x\ny"},
            {"brand": "x" * 129},
            {"color": "0FF00FF"},
            {"color": "#bad"},
            {"name": 3},
            {1: "value"},
            {},
        ):
            self.assert_error("invalid_profile", self.update_profile, changes)
        self.mutex.busy = True
        self.assert_error("busy", self.update_profile, {"name": "New"})

    def prepare_rfid(self, outcome="applied", asynchronous=False, slot=0):
        unit, channel = self.box._address_slot(slot)
        self.box.read_live_state = mock.Mock()
        self.box.box_replies = {unit: SimpleNamespace(box_state=0)}
        self.resolved = None

        def force(address, driver, mask, reason, on_result, validate):
            validate()
            self.assertEqual((address, mask), (unit, 1 << channel))
            if asynchronous:
                on_result(slot, "pending")
                self.resolved = on_result
            else:
                on_result(slot, outcome)

        self.box._force_rfid_results = mock.Mock(side_effect=force)

    def test_service_requests_across_print_stages_use_the_selected_unit(self):
        slot = 5
        self.box.drivers[2] = mock.Mock()
        self.box.box_ids[2] = bytes(range(12, 24))
        self.prepare_rfid(slot=slot)
        self.box.box_replies[1] = SimpleNamespace(
            box_state=2, downstream_mask=1
        )
        stats = self.printer.objects["print_stats"]
        for stage, state in (("standby", "standby"), ("printing", "printing"),
                             ("paused", "paused"), ("resumed", "printing"),
                             ("complete", "complete")):
            stats.state = state
            for action in ("load", "unload", "rfid_refresh"):
                with self.subTest(stage=stage, action=action):
                    request = self.request(action, slot)
                    if state == "printing":
                        self.assert_error("printing", self.api.submit, request)
                    else:
                        self.assertEqual(
                            self.run_request(request)["state"], "succeeded"
                        )
        self.assertEqual(self.engine.select_slot.call_count, 3)
        self.assertEqual(self.engine.select_slot.call_args.args[1], slot)
        self.assertEqual(self.engine.unload.call_count, 3)
        self.assertEqual(
            self.engine.unload.call_args.kwargs["expected_slot"], slot
        )
        self.assertEqual(self.box._force_rfid_results.call_count, 3)

    def test_explicit_rfid_terminal_outcomes(self):
        for outcome, state in (
            ("applied", "succeeded"),
            ("no_tag", "succeeded"),
            ("invalid", "failed"),
            ("unmapped", "waiting_for_user"),
        ):
            self.prepare_rfid(outcome)
            result = self.run_request(self.request("rfid_refresh"))
            self.assertEqual(result["state"], state)
            self.assertEqual(result["result"]["outcome"], outcome)
            self.assertIn("profile", result["result"])

    def test_rfid_busy_and_failed_read_never_claim_completion(self):
        self.prepare_rfid()
        self.box.box_replies[1].box_state = 1
        self.box.box_replies[1].downstream_mask = 0
        result = self.run_request(self.request("rfid_refresh"))
        self.assertEqual(result["state"], "failed")
        self.assertEqual(result["error"]["code"], "busy")
        self.assertIn("Wait until", result["error"]["message"])
        self.box._force_rfid_results.assert_not_called()
        self.box.box_replies[1].box_state = 0
        self.box._force_rfid_results.side_effect = RuntimeError("timeout")
        result = self.run_request(self.request("rfid_refresh"))
        self.assertEqual(result["state"], "failed")

    def test_rfid_blocked_by_loaded_filament_tells_user_to_unload(self):
        self.prepare_rfid()
        self.box.box_replies[1] = SimpleNamespace(
            box_state=2, downstream_mask=0b0010
        )
        result = self.run_request(self.request("rfid_refresh"))
        self.assertEqual(result["state"], "failed")
        self.assertEqual(result["error"]["code"], "busy")
        self.assertIn("Unload the filament", result["error"]["message"])
        self.box._force_rfid_results.assert_not_called()

    def test_async_metadata_keeps_ownership_until_native_callback(self):
        self.prepare_rfid(asynchronous=True)
        request = self.request("rfid_refresh")
        result = self.run_request(request)
        self.assertEqual(result["state"], "resolving_metadata")
        self.assertFalse(result["terminal"])
        self.assert_error("busy", self.api.submit, self.request())
        self.resolved(0, "applied")
        self.assertIsNone(self.api.active)
        result = self.api.submit(request)["operation"]
        self.assertEqual(result["state"], "succeeded")
        self.box._force_rfid_results.assert_called_once()

    def test_rfid_metadata_never_claims_unrelated_native_motion_progress(self):
        self.prepare_rfid(asynchronous=True)
        request = self.request("rfid_refresh")
        self.run_request(request)
        self.engine.operation = SimpleNamespace(
            state="running",
            status=lambda time: dict(kind="unload", step="cutting"),
        )
        result = self.api.submit(request)["operation"]
        self.assertEqual(result["state"], "resolving_metadata")
        self.assertIsNone(result["progress"])
        self.resolved(0, "applied")
        result = self.api.submit(request)["operation"]
        self.assertEqual(result["state"], "succeeded")
        self.assertIsNone(result["progress"])

    def test_async_cancel_and_disconnect_ignore_late_metadata(self):
        for disconnect in (False, True):
            self.prepare_rfid(asynchronous=True)
            request = self.request("rfid_refresh")
            self.run_request(request)
            if disconnect:
                self.api._connection_lost()
                state = "failed"
            else:
                self.api.cancel(
                    dict(api_version=1, request_id=request["request_id"])
                )
                state = "cancelled"
            self.assertEqual(self.api.active, request["request_id"])
            self.assert_error("busy", self.api.submit, self.request())
            self.resolved(0, "applied")
            self.assertIsNone(self.api.active)
            self.assertEqual(
                self.api.submit(request)["operation"]["state"], state
            )

    def test_failed_rfid_after_worker_start_drains_and_invalidates_worker(
        self,
    ):
        self.prepare_rfid(asynchronous=True)
        force = self.box._force_rfid_results.side_effect

        def fail_after_start(*args, **kwargs):
            force(*args, **kwargs)
            raise RuntimeError("remaining-percent query failed")

        self.box._force_rfid_results.side_effect = fail_after_start
        request = self.request("rfid_refresh")
        result = self.run_request(request)
        self.assertEqual(result["state"], "failed")
        self.assertEqual(self.api.active, request["request_id"])
        self.assert_error("busy", self.api.submit, self.request())
        self.resolved(0, "stale")
        self.assertIsNone(self.api.active)
        self.assertEqual(
            self.api.submit(request)["operation"]["state"], "failed"
        )

    def test_native_forced_rfid_reports_no_tag_and_rejects_stale_context(self):
        driver = self.box.drivers[1]
        driver.force_rfid_read.return_value = SimpleNamespace(status=0)
        driver.query_rfid_records.return_value = SimpleNamespace(
            status=0, records={"A": "none"}, fields={}
        )
        observed = []
        for record, expected in (("none", "no_tag"), ("", "invalid")):
            driver.query_rfid_records.return_value.records["A"] = record
            self.box._force_rfid_results(
                1,
                driver,
                1,
                "test",
                on_result=lambda slot, outcome: observed.append(
                    (slot, outcome)
                ),
            )
            self.assertEqual(observed[-1], (0, expected))
        driver.query_rfid_records.reset_mock()

        def stale():
            raise box_api.APIError("stale_topology", "changed")

        self.assert_error(
            "stale_topology",
            self.box._force_rfid_results,
            1,
            driver,
            1,
            "test",
            validate=stale,
        )
        driver.query_rfid_records.assert_not_called()

    def test_native_rfid_signals_pending_metadata_before_completion(self):
        outcomes = []
        with mock.patch.object(self.box, "_request_spoolman_profile") as fetch:
            self.assertTrue(
                self.box._apply_rfid_record(
                    0, "X" * 40, {"reserve": "42"}, outcomes.append
                )
            )
        self.assertEqual(outcomes, ["pending"])
        fetch.call_args.args[-1]("applied")
        self.assertEqual(outcomes, ["pending", "applied"])

    def test_atomic_store_rolls_back_spool_unlink_on_save_failure(self):
        self.box.set_profile(1, dict(name="Existing", spoolman_id=42))
        before = copy.deepcopy(self.box.store.data)
        with mock.patch.object(self.box.store, "save", side_effect=OSError):
            with self.assertRaises(OSError):
                self.box.set_profile(
                    0, dict(name="Replacement", spoolman_id=42)
                )
        self.assertEqual(self.box.store.data, before)

    def test_native_spoolman_completion_and_stale_callback(self):
        spool = dict(
            id=42,
            filament=dict(
                material="PLA",
                color_hex="ABCDEF",
                name="Example",
                vendor=dict(name="Vendor"),
            ),
        )
        outcomes = []
        for stale in (False, True):
            with mock.patch(
                "extras.box.threading.Thread"
            ) as thread, mock.patch(
                "extras.box._fetch_spoolman_spool", return_value=spool
            ):
                self.box._request_spoolman_profile(
                    0,
                    42,
                    "X" * 40,
                    {"reserve": "42"},
                    on_resolved=outcomes.append,
                )
                thread.call_args.kwargs["target"]()
            if stale:
                self.box._invalidate_spoolman(0)
            self.callbacks.pop()(100.0)
            self.assertEqual(outcomes[-1], "stale" if stale else "applied")
        self.assertEqual(self.read_profile()["profile"]["spoolman_id"], 42)

    def test_native_temperature_floor_preserves_hotter_profile(self):
        self.engine._profile_effective_temp = mock.Mock(return_value=240)
        self.engine.service_temperature_floor = 220.1
        self.assertEqual(self.engine._effective_temp(0), 240)
        self.engine.service_temperature_floor = 250.1
        self.assertEqual(self.engine._effective_temp(0), 251)

    def test_native_unload_rejects_changed_source_before_actuation(self):
        self.box.read_live_state = mock.Mock(
            return_value=SimpleNamespace(loaded_slot=1)
        )
        command = mock.Mock(error=RuntimeError)
        with self.assertRaisesRegex(RuntimeError, "Loaded slot changed"):
            type(self.engine).unload(self.engine, command, expected_slot=0)
        self.assertIsNone(self.engine.operation)


class CFSAPINativeFeedTests(unittest.TestCase):
    def setUp(self):
        pipeline.CFSPipelineTests.setUp(self)

    def test_refilled_source_profile_save_does_not_wait_for_tail_flush(self):
        from extras import box_protocol as protocol
        from extras.box_change import ChangeRequest

        command = pipeline.CFSPipelineTests.configure_hotend(self)
        stats = self.printer.objects['print_stats']
        stats.state, stats.print_start_time = 'printing', 100.
        heater = self.printer.objects['heaters'].lookup_heater('extruder')
        heater.min_extrude_temp, heater.max_temp = 170., 350.
        api = self.box.api
        engine = self.box.change_engine
        old = dict(material='PLA', color='#FFFF00', target_temp=220)
        green = dict(material='PLA', color='#00FF00', target_temp=220)
        self.box.set_profile(0, old)
        self.box.set_profile(1, old)
        self.box.set_profile(2, green)
        engine.change(command, 0, flush=True)
        original = self.box.hotend_filament()
        engine.mapping_filename = 'mapped.gcode'
        engine.tool_map = {0: 0, 1: 2}
        self.box.snapshot = replace(
            self.box.snapshot, data_ready=True, path_box=1,
            status_code=protocol.STATUS_RUNOUT, slot_mask=0b111)
        self.box.read_live_state = lambda **kw: self.box.snapshot
        self.assertEqual(self.box.runout_recovery()['target_slot'], 1)
        self.box.store.set_setting('rfid_insert_reading_enabled', False)
        self.box.rfid_presence[1] = 0b111
        self.box._reconcile_presence(1, 0b110)
        self.assertEqual(self.box._runout_profile_editable_slots(), [])
        self.box._reconcile_presence(1, 0b111)
        self.assertEqual(self.box.profile(0)['material'], '')

        # The current T1 operation owns motion and its original target.
        engine.pending = ChangeRequest(2, 0, True, True,
                                       source_tool=0, target_tool=1)
        engine._op_start('change', 0, 2, ('unload', 'load'))
        engine._op_step('unload')
        mutex = self.printer.gcode.get_mutex.return_value = Mutex()
        mutex.busy = True
        self.box.operation_depth = 1
        self.assertEqual(self.box._runout_profile_editable_slots(), [0])
        self.assertEqual(self.box.get_status(0.)[
            'runout_profile_editable_slots'], [0])
        get = dict(api_version=1, slot=0, refill=True)
        current = api.profile(get)
        record = self.box.get_status(0.)['slots'][0]
        self.assertEqual(record['runout_profile_revision'], current['revision'])
        self.assertEqual(record['runout_profile_topology'], current['topology'])
        request = dict(get, topology=current['topology'],
                       if_revision=current['revision'],
                       changes=dict(material='PLA', color='#FFFF00',
                                    target_temp=245))
        # Same blank profile after a re-insertion must not accept stale UI.
        self.box._reconcile_presence(1, 0b110)
        self.box._reconcile_presence(1, 0b111)
        with self.assertRaises(box_api.APIError) as caught:
            api.profile(request)
        self.assertEqual(caught.exception.code, 'profile_conflict')
        request['if_revision'] = api.profile(get)['revision']

        for attr, value in (('rfid_busy', {0}), ('rfid_identified', {0}),
                            ('rfid_forced', (0,))):
            with mock.patch.object(self.box, attr, value):
                with self.assertRaises(box_api.APIError) as caught:
                    api.profile(request)
                self.assertEqual(caught.exception.code, 'print_slot_locked')
        with mock.patch.object(engine.pending, 'target', 0):
            with self.assertRaises(box_api.APIError):
                api.profile(request)
        with self.assertRaises(box_api.APIError):
            api.profile(dict(request, slot=2))
        with self.assertRaises(box_api.APIError):
            api.profile(dict(request, topology='obsolete'))
        with self.assertRaises(box_api.APIError) as caught:
            api.profile(dict(request, refill=False))
        self.assertEqual(caught.exception.code, 'busy')

        self.printer.gcode.run_script_from_command.reset_mock()
        result = api.profile(request)
        self.assertEqual(result['profile']['color'], '#FFFF00')
        self.assertEqual(result['profile']['target_temperature'], 245)
        self.assertTrue(mutex.busy)
        self.assertEqual(self.box.operation_depth, 1)
        self.assertEqual(engine.pending.target, 2)
        self.assertEqual(engine.tool_map, {0: 0, 1: 2})
        self.assertEqual(engine._purge_temperature(0, None),
                         original['temperature'])
        self.assertEqual(self.box.hotend_filament(), original)
        self.assertEqual(self.box.runout_recovery()['target_slot'], 1)
        self.printer.gcode.run_script_from_command.assert_not_called()
        # Ejection really clears the runout marker before native load heat.
        # Exercise the real tail routine with only physical I/O substituted.
        from contextlib import contextmanager

        @contextmanager
        def empty_tail(*args):
            yield lambda: None
            self.box._clear_runout_state()

        pending = engine.pending
        with (mock.patch.object(self.box, 'release_tail'),
              mock.patch.object(self.box, 'filament_detected',
                                return_value=False),
              mock.patch.object(self.box, 'tail_ejection_feed', empty_tail),
              mock.patch.object(engine, '_start_heat_home_and_wait'),
              mock.patch.object(engine, '_move_to_wastebin'),
              mock.patch.object(engine, '_purge_moves')):
            engine._eject_tail(command, pending, 0, self.box.fault_generation)
        self.assertEqual(self.box._runout_profile_editable_slots(), [])
        self.assertEqual(pending.consumed_source_temperature,
                         (0, original['temperature']))
        self.assertEqual(engine._purge_temperature(0, 2, pending),
                         original['temperature'])
        # Native load, reheat, and direct purge fallback use that same snapshot.
        with (mock.patch.object(engine, '_move_to_wastebin'),
              mock.patch.object(engine, '_start_heat') as heat):
            prepared = engine._prepare_hotend(
                0, 2, self.box.fault_generation, pending)
            self.assertEqual(prepared, original['temperature'])
            self.assertEqual(engine._reheat_after_load(
                0, 2, prepared, pending), prepared)
            heat.assert_called_once_with(original['temperature'])
        # Later jobs see the saved spool profile, not stale outgoing heat.
        self.assertEqual(engine._purge_temperature(0, 2), 245)

    def test_refilled_source_manual_cas_supersedes_deferred_rfid(self):
        from extras import box_protocol as protocol

        command = pipeline.CFSPipelineTests.configure_hotend(self)
        stats = self.printer.objects['print_stats']
        stats.state, stats.print_start_time = 'printing', 100.
        engine = self.box.change_engine
        old = dict(material='PLA', color='#C12E1F', target_temp=220)
        self.box.set_profile(0, old)
        self.box.set_profile(3, old)
        engine.change(command, 0, flush=True)
        original = self.box.hotend_filament()
        engine.mapping_filename = 'mapped.gcode'
        engine.tool_map = {0: 0, 1: 1, 2: 2}
        self.box.snapshot = replace(self.box.snapshot, data_ready=True,
                                    path_box=1, slot_mask=0b1001,
                                    status_code=protocol.STATUS_RUNOUT)
        self.box.read_live_state = lambda **kw: self.box.snapshot
        self.assertEqual(self.box.runout_recovery()['target_slot'], 3)
        self.box.store.set_setting('rfid_insert_reading_enabled', True)
        self.box.rfid_presence[1] = 0b1001
        self.box._reconcile_presence(1, 0b1000)
        with mock.patch.object(self.box, '_query_rfid_sample',
                               return_value=None):
            self.box._reconcile_presence(1, 0b1001)
            for _ in range(60):
                self.assertEqual(self.box._read_rfid_result(0), 'error')
        self.assertIn(0, self.box.rfid_pending)
        self.assertEqual(self.box._runout_profile_editable_slots(), [0])
        api = self.box.api
        query = dict(api_version=1, slot=0, refill=True)
        current = api.profile(query)
        request = dict(query, topology=current['topology'],
                       if_revision=current['revision'],
                       changes=dict(material='PETG', color='#00FF00'))
        # A result already in the transport can return after the explicit
        # manual save, but its original token is no longer current.
        def late_sample(slot):
            self.assertEqual(slot, 0)
            self.assertEqual(api.profile(request)['profile']['color'],
                             '#00FF00')
            return 'X' * 40, {'mat_id': '101001'}
        with mock.patch.object(self.box, '_query_rfid_sample',
                               side_effect=late_sample), \
                mock.patch.object(self.box, '_apply_rfid_record') as apply:
            self.assertEqual(self.box._read_rfid_result(0), 'stale')
            apply.assert_not_called()
        self.assertNotIn(0, self.box.rfid_pending)
        self.assertIn(0, self.box.rfid_manual_refill)
        with mock.patch.object(self.box, '_query_rfid_sample') as read:
            for event in (1, 3):
                self.box._handle_slot_events(1, (event, 0, 0, 0))
            read.assert_not_called()
        self.assertEqual(self.box.profile(0)['color'], '#00FF00')
        self.assertEqual(self.box.hotend_filament(), original)
        self.assertEqual(self.box.runout_recovery()['target_slot'], 3)
        # A removal event can reveal a real swap between presence polls.
        self.box._handle_slot_events(1, (2, 0, 0, 0))
        self.assertNotIn(0, self.box.rfid_manual_refill)
        # A rapid re-insertion can leave the sampled mask unchanged.
        with mock.patch.object(self.box, '_query_rfid_sample',
                               return_value=('busy', None)):
            self.box._handle_slot_events(1, (1, 0, 0, 0))
            self.assertEqual(self.box._read_rfid_result(0), 'busy')
        self.assertNotIn(0, self.box.rfid_manual_refill)
        self.assertIn(0, self.box.rfid_pending)
        self.assertFalse(self.box.profile(0)['material'])
        self.assertEqual(self.box._runout_profile_editable_slots(), [])
        with mock.patch.object(self.box, '_query_rfid_sample',
                               return_value=None):
            self.assertEqual(self.box._read_rfid_result(0), 'error')
        self.assertEqual(self.box._runout_profile_editable_slots(), [])
        with mock.patch.object(self.box, '_query_rfid_sample',
                               return_value=('none', None)):
            self.assertEqual(self.box._read_rfid_result(0), 'none')
        self.assertEqual(self.box._runout_profile_editable_slots(), [0])

    def test_api_cancellation_runs_native_feed_exit_cleanup(self):
        api = self.box.api
        request = dict(
            api_version=1,
            request_id=api.info()["next_request_id"],
            topology=api.info()["topology"],
            operation="load",
            slot=0,
        )
        self.printer.gcode.get_mutex.return_value = Mutex()
        self.box.change_engine.select_slot = lambda *a, **kw: (
            self.box.physical_load(0)
        )
        self.controller.on_feed = lambda: api.cancel(
            dict(api_version=1, request_id=request["request_id"])
        )
        api.submit(request)
        self.printer.reactor.callbacks.pop()(100.0)
        result = api.submit(request)["operation"]
        self.assertEqual(result["state"], "cancelled")
        self.assertEqual(self.controller.stages, [0, 4, 5, 6])
        self.assertEqual(self.controller.tracking_requests, [False])

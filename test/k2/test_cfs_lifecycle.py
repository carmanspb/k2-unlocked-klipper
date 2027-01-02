# CFS lifecycle regressions using synthetic profiles and no hardware I/O.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import configparser
from pathlib import Path
from contextlib import nullcontext
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
from configfile import ConfigWrapper
from extras import (box, filament_switch_sensor, print_stats, virtual_sdcard,
                    k2_hardware_bus_cfs)
from extras import fan
from test_managed_homing import EventPrinter


class CFSLifecycleTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory(prefix='k2-cfs-')
        self.addCleanup(self.directory.cleanup)
        self.printer = printer = EventPrinter()
        printer.gcode.error = RuntimeError
        printer.gcode.get_mutex.return_value = nullcontext()
        printer.get_start_args = lambda: {
            'config_file': str(Path(self.directory.name) / 'printer.cfg')}
        printer.reactor.register_callback = (
            printer.reactor.register_async_callback)
        printer.objects['pause_resume'].is_paused = False
        printer.objects['pause_resume'].pause_command_sent = False
        printer.objects['pause_resume'].cancel_request_pending = False
        printer.objects['extended_zone_transform'] = mock.Mock()
        parser = configparser.RawConfigParser()
        parser.read_dict({'box': {}, 'printer': {'kinematics': 'corexy'},
                          'extruder': {'nozzle_diameter': '.4',
                                       'filament_diameter': '1.75'}})
        self.box = box.Box(ConfigWrapper(printer, parser, {}, 'box'))
        printer.objects['box'] = self.box

    def test_tail_ejection_cap_is_independent_of_estimated_travel(self):
        self.box.drivers = {1: mock.Mock()}
        for length in (1500., 1530., 1540.):
            self.box._save_path_length(1, length)
        self.box._note_tail(0, ran_out_now=True)
        extruder = self.printer.objects["toolhead"].get_extruder()
        extruder.find_past_position.return_value = 0.
        self.assertEqual(self.box.tail_budget(), 3000.)
        extruder.find_past_position.return_value = 1152.
        self.assertEqual(self.box.tail_budget(), 1848.)
        self.assertEqual(self.box.tail_remaining(), 378)
        self.assertEqual(self.box.tail_ejection_budget(), 3000.)
        # Keep the consumed-extrusion estimate and normal tail watch, but
        # do not use the estimate as the ejection operation's hard limit.
        extruder.find_past_position.return_value = 1940.
        self.assertEqual(self.box.tail_budget(), 1060.)
        self.assertEqual(self.box.tail_ejection_budget(), 3000.)
        self.assertEqual(self.box.tail_slot, 0)

    def test_tail_ejection_covers_observed_path_without_other_box(self):
        self.box.drivers = {1: mock.Mock(), 2: mock.Mock()}
        for length in (1513.8, 1532.2, 1528.5, 1538.):
            self.box._save_path_length(1, length)
        for length in (2400., 2500., 2600.):
            self.box._save_path_length(2, length)
        self.box._note_tail(0, ran_out_now=True)
        extruder = self.printer.objects["toolhead"].get_extruder()
        extruder.find_past_position.return_value = 0.
        self.box.tail_budget()
        extruder.find_past_position.return_value = 509.2
        # The old bound was 1328.8 mm. The owner cleared the switch by
        # advancing up to another 80 mm, without changing the extruder.
        self.assertEqual(self.box.tail_ejection_budget(), 3000.)
        self.assertAlmostEqual(self.box.tail_budget(), 2490.8)
        # Other boxes cannot expand this tail allowance.
        self.assertEqual(self.box.tail_remaining(), 1023)
        # Retraction mismatch detection retains its independent tolerance.
        with mock.patch.object(self.box, "_warn") as warning:
            self.box._check_retraction(1, 1130.)
        warning.assert_called_once()

    def test_tail_ejection_unknown_path_keeps_global_budget(self):
        self.box.drivers = {1: mock.Mock()}
        self.box._note_tail(0, ran_out_now=True)
        extruder = self.printer.objects["toolhead"].get_extruder()
        extruder.find_past_position.return_value = 0.
        self.box.tail_budget()
        extruder.find_past_position.return_value = 500.
        self.box._save_path_length(1, 1530.)
        self.assertEqual(self.box.tail_ejection_budget(), 3000.)
        # Persisted/invalid measurements do not qualify a shorter limit.
        self.box.store.set_setting(box.PATH_SETTING, {
            self.box._path_key(1): [1530., -1., 3999., 0.]})
        self.assertEqual(self.box.tail_ejection_budget(), 3000.)

    def test_tail_ejection_restored_tail_keeps_global_budget(self):
        self.box.drivers = {1: mock.Mock()}
        for length in (1500., 1530., 1540.):
            self.box._save_path_length(1, length)
        self.box._note_tail(0)
        extruder = self.printer.objects["toolhead"].get_extruder()
        extruder.find_past_position.return_value = 0.
        self.box.tail_budget()
        extruder.find_past_position.return_value = 500.
        self.assertIsNone(self.box.tail_remaining())
        self.assertEqual(self.box.tail_ejection_budget(), 3000.)

    def test_tail_ejection_never_exceeds_hard_ceiling(self):
        self.box.drivers = {1: mock.Mock()}
        for length in (2780., 2850., 2990.):
            self.box._save_path_length(1, length)
        self.box._note_tail(0, ran_out_now=True)
        extruder = self.printer.objects["toolhead"].get_extruder()
        extruder.find_past_position.return_value = 0.
        self.box.tail_budget()
        extruder.find_past_position.return_value = 500.
        self.assertEqual(self.box.tail_ejection_budget(), 3000.)

    def test_tail_ejection_requires_identified_tail(self):
        self.box.drivers = {1: mock.Mock()}
        self.assertEqual(self.box.tail_ejection_budget(), 0.)
        self.box._note_tail(0, ran_out_now=True)
        self.assertEqual(self.box.tail_ejection_budget(), 3000.)
        self.box._forget_tail()
        self.assertEqual(self.box.tail_ejection_budget(), 0.)

    def test_idle_presence_poll_removes_spool_even_during_preload(self):
        driver = mock.Mock()
        self.box.drivers = {1: driver}
        self.box.drivers_ready = True
        self.box.rfid_presence[1] = 1
        self.box.snapshot = box.BoxSnapshot(slot_mask=1)
        self.box.next_idle_snapshot = 15.
        self.box.rfid_pending.add(0)
        self.box.rfid_busy.add(0)
        driver.query_slot_mask.return_value = SimpleNamespace(status=0, value=1)
        with mock.patch.object(self.box, "read_live_state") as read:
            self.assertEqual(self.box._poll(11.), 12.)
            read.assert_not_called()
            driver.query_slot_mask.return_value = None
            self.assertEqual(self.box._poll(12.), 13.)
            read.assert_not_called()
            self.assertEqual(self.box.snapshot.slot_mask, 1)
        driver.query_slot_mask.return_value = SimpleNamespace(status=0, value=0)
        driver.query_box_state.return_value = SimpleNamespace(
            box_state=box.box_protocol.BOX_STATE_PRELOAD, slot_events=None,
            downstream_mask=0, status=0, temp_c=20, humidity_pct=30)
        self.box._poll(13.)
        self.box.store.set_setting("rfid_insert_reading_enabled", True)
        self.box._handle_slot_events(1, (1, 0, 0, 0))
        self.box._handle_slot_events(1, (3, 0, 0, 0))
        driver.query_rfid_records.assert_not_called()
        self.assertFalse(self.box.rfid_pending)
        self.assertFalse(self.box.rfid_busy)
        self.assertEqual(self.box.snapshot.slot_mask, 0)
        self.assertFalse(self.box._slot_status(0, self.box.snapshot)["present"])

    def test_idle_presence_poll_yields_to_exclusive_operation(self):
        self.box.drivers = {1: mock.Mock()}
        self.box.drivers_ready = True
        self.box.next_idle_snapshot = 15.
        self.box.operation_depth = 1
        self.assertEqual(self.box._poll(11.), 11.25)
        self.box.drivers[1].query_slot_mask.assert_not_called()
        self.assertEqual(self.box.next_idle_snapshot, 0.)

    def test_rfid_disable_waits_for_ack_and_clears_pending(self):
        self.box.store.set_setting("rfid_insert_reading_enabled", True)
        self.box.rfid_pending.add(0)
        driver = mock.Mock()
        self.box.drivers = {1: driver}
        driver.set_rfid_insert_reading.return_value = None
        cmd = mock.Mock()
        cmd.get_int.return_value = 0
        with self.assertRaises(box.BoxError):
            self.box.cmd_rfid_insert(cmd)
        driver.set_rfid_insert_reading.assert_called_once_with(
            False, timeout=1.)
        self.assertTrue(self.box.rfid_insert_reading_enabled)
        self.assertTrue(self.box.rfid_pending)
        # An independently verified new operation gets one ACK, not replay.
        driver.reset_mock()
        driver.set_rfid_insert_reading.return_value = SimpleNamespace(status=0)
        self.box.cmd_rfid_insert(cmd)
        driver.set_rfid_insert_reading.assert_called_once_with(
            False, timeout=1.)
        self.assertFalse(self.box.rfid_insert_reading_enabled)
        self.assertFalse(self.box.rfid_pending)

    def test_rfid_policy_failure_restores_previous_setting(self):
        ok = SimpleNamespace(status=0)
        for failure in (None, SimpleNamespace(
                status=box.box_protocol.STATUS_INVALID_PARAM)):
            with self.subTest(failure=failure):
                first, second = mock.Mock(), mock.Mock()
                self.box.drivers = {1: first, 2: second}
                first.set_rfid_insert_reading.return_value = ok
                second.set_rfid_insert_reading.side_effect = (
                    lambda enabled, timeout=None: failure if enabled else ok)
                cmd = mock.Mock()
                cmd.get_int.return_value = 1
                with self.assertRaisesRegex(box.BoxError, "box 2"):
                    self.box.cmd_rfid_insert(cmd)
                self.assertFalse(self.box.rfid_insert_reading_enabled)
                first.set_rfid_insert_reading.assert_called_with(
                    False, timeout=1.)
                second.set_rfid_insert_reading.assert_called_once_with(
                    True, timeout=1.)
                cmd.respond_info.assert_not_called()

    def test_rfid_save_failure_reports_unconfirmed_rollback(self):
        driver = mock.Mock()
        self.box.drivers = {1: driver}
        driver.set_rfid_insert_reading.side_effect = [
            SimpleNamespace(status=0), None, None]
        cmd = mock.Mock()
        cmd.get_int.return_value = 1
        with mock.patch.object(self.box.store, "save", side_effect=OSError):
            with self.assertRaisesRegex(box.BoxError, "rollback unconfirmed"):
                self.box.cmd_rfid_insert(cmd)
        self.assertFalse(self.box.rfid_insert_reading_enabled)
        cmd.respond_info.assert_not_called()

    def test_rfid_setting_requires_a_controller(self):
        cmd = mock.Mock()
        cmd.get_int.return_value = 1
        with self.assertRaisesRegex(box.BoxError, "No CFS"):
            self.box.cmd_rfid_insert(cmd)
        self.assertFalse(self.box.rfid_insert_reading_enabled)

    def test_rfid_insertion_on_a_spare_unit_during_printing(self):
        first, spare = mock.Mock(), mock.Mock()
        self.box.drivers = {1: first, 4: spare}
        self.printer.objects["print_stats"] = SimpleNamespace(state="printing")
        self.box.change_engine.tool_map = {0: 0}
        self.box.path_owner = 0
        self.box.set_profile(0, dict(material="PLA", color="#FFFF00"))
        first.set_rfid_insert_reading.return_value = SimpleNamespace(status=0)
        spare.set_rfid_insert_reading.return_value = SimpleNamespace(status=0)
        cmd = mock.Mock()
        cmd.get_int.return_value = 1
        self.box.cmd_rfid_insert(cmd)
        for driver in (first, spare):
            driver.set_rfid_insert_reading.assert_called_once_with(
                True, timeout=1.0
            )
            driver.force_rfid_read.assert_not_called()

        spare.query_rfid_records.return_value = SimpleNamespace(
            status=0, records={"B": "none"}, fields={})
        self.box._handle_slot_events(4, (0, 1, 0, 0))
        self.assertEqual(self.box.rfid_pending, {13})
        self.box._handle_slot_events(4, (0, 3, 0, 0))
        self.assertFalse(self.box.rfid_pending)
        first.query_rfid_records.assert_not_called()
        spare.query_rfid_records.assert_called()
        spare.force_rfid_read.assert_not_called()
        self.assertEqual(self.box.profile(0)["material"], "PLA")

    def test_startup_rechecks_cached_rfid_only_when_allowed(self):
        driver = mock.Mock()
        self.box.drivers = {1: driver}
        driver.set_rfid_insert_reading.return_value = SimpleNamespace(status=0)
        driver.query_slot_mask.return_value = SimpleNamespace(
            status=0, value=0b1011)
        driver.query_rfid_records.return_value = SimpleNamespace(
            status=0, records={"A": "X" * 40, "B": "busy"},
            fields={"A": {"mat_id": "101001"}})
        for enabled, hub, detected, expected in (
            (False, 0, False, False),
            (True, 1, False, False),
            (True, 0, True, False),
            (True, 0, False, True),
        ):
            with self.subTest(enabled=enabled, hub=hub, detected=detected):
                self.box.store.set_setting("rfid_startup_reading_enabled",
                                           enabled)
                driver.query_hub_mask.return_value = SimpleNamespace(
                    status=0, value=hub)
                self.box.get_filament_sensor_state = mock.Mock(
                    return_value=(detected, None))
                fact = k2_hardware_bus_cfs.DeviceEvidence(
                    2, 2, 2 if enabled else 4, 2 if enabled else 4,
                    0b1011, hub, b"cached" if enabled else b"")
                with mock.patch.object(self.box,
                                       "_force_rfid_results") as read, \
                        mock.patch.object(box.box_protocol,
                                          "decode_rfid_records",
                                          return_value=(
                                              driver.query_rfid_records
                                              .return_value)):
                    self.box._initialize_rfid({1: fact})
                if expected:
                    read.assert_called_once_with(1, driver, 0b1001, "startup")
                else:
                    read.assert_not_called()

    def test_startup_watches_an_existing_read_without_queueing_it(self):
        driver = mock.Mock()
        self.box.drivers = {1: driver}
        records = {"A": "busy", "B": "busy"}
        driver.query_rfid_records.return_value = SimpleNamespace(
            status=0, records=records, fields={})
        self.assertEqual(self.box._startup_rfid_mask(1, driver, 1), 0)
        status = self.box.get_status(0)
        self.assertEqual([s["index"] for s in status["slots"]
                          if s["rfid_reading"]], [0])
        self.assertEqual(status["boxes"][0]["address"], 1)
        self.box._watch_pending_rfid(1, driver)
        self.assertEqual(self.box.rfid_busy, {0})
        self.assertFalse(self.box.rfid_pending)
        records["A"] = "none"
        self.box._watch_pending_rfid(1, driver)
        self.assertFalse(self.box.rfid_busy)

    def test_startup_reports_only_forced_slots_until_timeout(self):
        driver = mock.Mock()
        self.box.drivers = {2: driver}
        self.box.store.set_setting("rfid_startup_reading_enabled", True)
        driver.set_rfid_insert_reading.return_value = SimpleNamespace(status=0)
        driver.query_slot_mask.return_value = SimpleNamespace(status=0, value=9)
        driver.query_hub_mask.return_value = SimpleNamespace(status=0, value=0)
        driver.query_rfid_records.return_value = SimpleNamespace(
            status=0, records={}, fields={})
        self.box.get_filament_sensor_state = lambda: (False, None)
        during = []

        def read(mask):
            during.append(self.box.get_status(0))
            raise RuntimeError("timeout")

        driver.force_rfid_read.side_effect = read
        fact = k2_hardware_bus_cfs.DeviceEvidence(2, 2, 2, 2, 9, 0, b"cached")
        with mock.patch.object(box.box_protocol, "decode_rfid_records",
                               return_value=
                                   driver.query_rfid_records.return_value):
            self.box._initialize_rfid({2: fact})
        self.assertFalse(during[0]["data_ready"])
        self.assertEqual(during[0]["boxes"][0]["address"], 2)
        self.assertEqual([s["index"] for s in during[0]["slots"]
                          if s["rfid_reading"]], [4, 7])
        self.assertFalse(any(s["rfid_reading"]
                             for s in self.box.get_status(1)["slots"]))

    def test_presence_then_insertion_event_keeps_first_read(self):
        driver = mock.Mock()
        self.box.drivers = {1: driver}
        self.box.store.set_setting("rfid_insert_reading_enabled", True)
        driver.query_rfid_records.return_value = SimpleNamespace(
            status=0, records={"A": "busy"}, fields={})
        self.box._reconcile_presence(1, 0)
        self.box._reconcile_presence(1, 1)
        self.assertTrue(self.box.get_status(0)["slots"][0]["rfid_pending"])
        driver.query_rfid_records.return_value = SimpleNamespace(
            status=0, records={"A": "X" * 40},
            fields={"A": {"mat_id": "101001"}})
        driver.query_rfid_remaining.return_value = SimpleNamespace(
            status=0, values={"A": 65})
        with mock.patch.object(self.box, "_apply_rfid_record",
                               return_value=True) as apply:
            self.box._handle_slot_events(1, (1, 0, 0, 0))
            self.box._handle_slot_events(1, (3, 0, 0, 0))
            apply.assert_called_once()
        self.assertFalse(self.box.get_status(1)["slots"][0]["rfid_pending"])
        self.box.set_profile(0, dict(material="PLA", color="#ABCDEF"))
        driver.query_rfid_records.reset_mock()
        self.box._handle_slot_events(1, (1, 0, 0, 0))
        driver.query_rfid_records.assert_not_called()
        self.assertEqual(self.box.profile(0)["color"], "#ABCDEF")

    def test_insertion_read_tracks_busy_record_and_clears_on_removal(self):
        driver = mock.Mock()
        self.box.drivers = {1: driver}
        self.box.store.set_setting("rfid_insert_reading_enabled", True)
        driver.query_rfid_records.return_value = SimpleNamespace(
            status=0, records={"A": "busy"}, fields={})
        self.box._handle_slot_events(1, (1, 0, 0, 0))
        self.assertTrue(self.box.get_status(0)["slots"][0]["rfid_reading"])
        self.box._handle_slot_events(1, (2, 0, 0, 0))
        self.assertFalse(self.box.get_status(1)["slots"][0]["rfid_reading"])

    def test_preload_does_not_animate_an_unrelated_pending_slot(self):
        driver = mock.Mock()
        self.box.drivers = {1: driver}
        self.box.store.set_setting("rfid_insert_reading_enabled", True)
        records = {"A": "unknown", "B": "unknown"}
        driver.query_rfid_records.return_value = SimpleNamespace(
            status=0, records=records, fields={})
        preload = SimpleNamespace(box_state=box.box_protocol.BOX_STATE_PRELOAD)
        self.box._handle_slot_events(1, (1, 0, 0, 0))
        self.box._finish_pending_rfid(1, preload)
        self.assertEqual(self.box.rfid_busy, {0})
        self.box._handle_slot_events(1, (0, 1, 0, 0))
        records["B"] = "busy"
        self.box._watch_pending_rfid(1, driver)
        self.box._finish_pending_rfid(1, preload)
        self.assertEqual(self.box.rfid_busy, {1})
        records["B"] = "unknown"
        idle = SimpleNamespace(box_state=box.box_protocol.BOX_STATE_IDLE)
        self.box._finish_pending_rfid(1, idle)
        self.assertFalse(self.box.rfid_busy)

    def test_rfid_percentage_survives_startup_without_scanning(self):
        driver = mock.Mock()
        self.box.drivers = {1: driver}
        self.box.box_ids[1] = bytes(range(1, 13))
        self.box.rfid_presence[1] = 1
        driver.set_rfid_insert_reading.return_value = SimpleNamespace(status=0)
        driver.query_slot_mask.return_value = SimpleNamespace(status=0, value=1)
        driver.force_rfid_read.return_value = SimpleNamespace(status=0)
        driver.query_rfid_records.return_value = SimpleNamespace(
            status=0, records={"A": "X" * 40},
            fields={"A": {"mat_id": "101001"}})
        driver.query_rfid_remaining.return_value = SimpleNamespace(
            status=0, values={"A": 0})
        with mock.patch.object(self.box, "_apply_rfid_record",
                               return_value=True):
            self.box._force_rfid_results(1, driver, 1, "API refresh")

        def restart():
            driver.reset_mock()
            self.box.store = box.BoxStore(self.box.store.path)
            fact = k2_hardware_bus_cfs.DeviceEvidence(2, 2, 4, 4, 1, 0, b"")
            self.box._initialize_rfid({1: fact})
            driver.force_rfid_read.assert_not_called()
            driver.query_rfid_records.assert_not_called()
            return self.box._slot_status(0, self.box.snapshot)["rfid_percent"]

        self.assertEqual(restart(), 0)
        self.box._reconcile_presence(1, 0)
        self.box._reconcile_presence(1, 1)
        self.assertIsNone(restart())

    def test_cached_percentage_cannot_identify_replacement_spool(self):
        driver = mock.Mock()
        self.box.drivers = {1: driver}
        self.box.rfid_presence[1] = 8
        driver.force_rfid_read.return_value = SimpleNamespace(status=0)
        sample = SimpleNamespace(status=0, records={"D": "X" * 40},
                                 fields={"D": {"mat_id": "101001"}})
        driver.query_rfid_records.return_value = sample
        driver.query_rfid_remaining.return_value = SimpleNamespace(
            status=0, values={"D": 41})
        # A CFS can retain the previous spool's record across a restart.
        self.box._refresh_rfid_remaining()
        self.assertNotIn(3, self.box.rfid_percent)
        with mock.patch.object(self.box, "_apply_rfid_record",
                               return_value=True):
            self.box._force_rfid_results(1, driver, 8, "API refresh")
        self.assertEqual(self.box.rfid_percent[3], 41)
        driver.query_rfid_remaining.return_value.values["D"] = 40
        self.box._refresh_rfid_remaining()
        self.assertEqual(self.box.rfid_percent[3], 40)
        self.box._reconcile_presence(1, 0)
        self.box._reconcile_presence(1, 8)
        driver.reset_mock()
        self.box._refresh_rfid_remaining()
        self.assertNotIn(3, self.box.rfid_percent)
        driver.query_rfid_records.assert_not_called()
        driver.force_rfid_read.assert_not_called()

    def test_old_percentage_cannot_be_applied_after_replacement(self):
        b = self.box
        driver = mock.Mock()
        b.drivers = {1: driver}
        b.rfid_presence[1] = 1
        b.rfid_identified.add(0)
        driver.query_rfid_records.return_value = SimpleNamespace(
            status=0, records={"A": "X" * 40})

        def replace_spool(*args, **kwargs):
            b._rfid_removed(0)
            return SimpleNamespace(status=0, values={"A": 41})

        driver.query_rfid_remaining.side_effect = replace_spool
        b._mirror_rfid_remaining(1, driver, 1)
        self.assertNotIn(0, b.rfid_percent)

    def test_release_marks_only_exact_stop_scope_and_clears_it(self):
        driver = mock.Mock()
        self.box.drivers = {1: driver}
        observed = []

        def stop(slot, timeout):
            observed.append((slot, self.box._transport_release_address,
                             self.box.operation_depth))
            return SimpleNamespace(status=0)

        driver.set_tracking.side_effect = stop
        self.assertTrue(self.box._release_box(1))
        self.assertEqual(observed, [(None, 1, 0)])
        self.assertIsNone(self.box._transport_release_address)
        with self.box._operation():
            self.box._set_tracking(driver, 1, None, "normal stop")
        self.assertEqual(observed[-1], (None, 1, 1))
        self.assertIsNone(self.box._transport_release_address)
        driver.set_tracking.side_effect = OSError("unavailable")
        self.assertFalse(self.box._release_box(1))
        self.assertIsNone(self.box._transport_release_address)

    def test_scope_is_owned_by_current_greenlet(self):
        import greenlet
        self.box.box_ids = {1: b"a" * 12, 2: b"b" * 12}
        main = greenlet.getcurrent()
        seen = []

        def command():
            seen.append(self.box.native_wire_scope())
            main.switch()
            seen.append(self.box.native_wire_scope())

        task = greenlet.greenlet(
            lambda: self.box._native_mutation(1, 2, command))
        task.switch()
        self.assertIsNone(self.box.native_wire_scope())
        self.box._native_mutation(2, 4, lambda: seen.append(
            self.box.native_wire_scope()))
        task.switch()
        self.assertEqual(seen, [(1,b"a"*12,2), (2,b"b"*12,4), (1,b"a"*12,2)])
        self.assertIsNone(self.box.native_wire_scope())

    def test_outer_operation_revoke_before_state_and_commit_after(self):
        self.box.serial = serial = mock.Mock()
        seen = []
        serial.authority_transition.side_effect = lambda kind: seen.append(
            ("revoke",kind,self.box.operation_depth))
        serial.authority_commit.side_effect = lambda kind: seen.append(
            ("commit",kind,self.box.operation_depth))
        with self.box._operation():
            with self.box._operation():
                self.assertEqual(self.box.operation_depth,2)
        self.assertEqual(seen, [("revoke","operation",0),
                                ("commit","operation",1),
                                ("revoke","operation",1),
                                ("commit","operation",0)])

    def test_loader_blocked_reclaim_does_not_repeat_until_authority(self):
        b=self.box
        b.drivers_ready=True
        b.box_ids={1:b"a"*12}
        b.drivers={1:mock.Mock()}
        b.box_misses[1]=box.OFFLINE_POLLS
        b.serial=mock.Mock()
        b.serial.cfs_global_reclaim_available.return_value=False
        b._native_reclaim=mock.Mock(
            return_value=((), (k2_hardware_bus_cfs.LOADER_BLOCKED,)))
        b._homing=lambda:False
        b._reconnect_lost_boxes(100.)
        b._reconnect_lost_boxes(115.)
        b._reconnect_lost_boxes(130.)
        b._native_reclaim.assert_called_once_with({1:b"a"*12})
        self.assertFalse(b._box_online(1))
        b.serial.cfs_global_reclaim_available.return_value=True
        b._native_reclaim.return_value=((),())
        b._reconnect_lost_boxes(145.)
        self.assertEqual(b._native_reclaim.call_count,2)

    def test_reconnect_revalidates_all_retained_before_policy(self):
        b=self.box
        b.drivers_ready=True
        b.box_ids={1:b"a"*12,2:b"b"*12}
        b.drivers={1:mock.Mock(),2:mock.Mock()}
        b.box_misses={1:box.OFFLINE_POLLS,2:0}
        b.serial=serial=mock.Mock()
        old=b._connection_generation
        seen=[]
        serial.authority_transition.side_effect=lambda kind:seen.append(
            ("revoke",kind,b._connection_generation))
        serial.authority_commit.side_effect=lambda kind:seen.append(
            ("commit",kind,b._connection_generation))
        def verify(candidates):
            self.assertEqual(candidates,b.box_ids)
            self.assertFalse(b.drivers_ready)
            self.assertEqual(b._connection_generation,old+1)
            self.assertFalse(b._box_online(1))
            self.assertFalse(b._box_online(2))
            seen.append(("verify",tuple(candidates)))
            return dict(candidates),(),()
        b._native_revalidate=mock.Mock(side_effect=verify)
        b._initialize_box_rfid=mock.Mock(side_effect=lambda address, driver:
                                         seen.append(("policy",address)))
        b._refresh_rfid_remaining=mock.Mock()
        b._box_reconnected(1)
        self.assertEqual(seen[:4],[("revoke","identity",old),
                                  ("commit","identity",old+1),
                                  ("verify",(1,2)),("policy",1)])
        self.assertTrue(b._box_online(1))
        self.assertTrue(b._box_online(2))
        self.assertFalse(b.snapshot.data_ready)

    def test_reconnect_missing_identity_never_writes_policy(self):
        b=self.box
        b.drivers_ready=True
        b.box_ids={1:b"a"*12}
        b.drivers={1:mock.Mock()}
        b.box_misses[1]=box.OFFLINE_POLLS
        b.serial=mock.Mock()
        b._native_revalidate=mock.Mock(return_value=({},(),("no identity",)))
        b._initialize_box_rfid=mock.Mock()
        b._box_reconnected(1)
        b._initialize_box_rfid.assert_not_called()
        self.assertFalse(b._box_online(1))
        self.assertFalse(b.snapshot.data_ready)

    def test_store_rejects_duplicate_persisted_address_or_identity(self):
        uid=(b"a"*12).hex()
        for mapping in ({"1":uid,"01":uid}, {"1":uid,"2":uid},
                        {"5":uid}, {"1":"00"*12}):
            with self.assertRaises(box.BoxError):
                box.BoxStore._addresses(mapping)

    def test_stale_reclaim_does_not_reconnect_new_generation(self):
        b = self.box
        b.drivers_ready = True
        b.drivers = {1: mock.Mock()}
        b.box_ids = {1: bytes(range(1, 13))}
        b.box_misses[1] = box.OFFLINE_POLLS
        b.serial = mock.Mock()

        def reclaim(*args, **kwargs):
            b._connection_generation += 1
            return (1,), []

        with mock.patch.object(b, "_homing", return_value=False), \
                mock.patch.object(b, "_native_reclaim",
                                  side_effect=reclaim), \
                mock.patch.object(b, "_box_reconnected") as reconnect:
            b._reconnect_lost_boxes(100.)
        reconnect.assert_not_called()

    def test_replacement_starts_unknown_without_losing_runout_source(self):
        driver = mock.Mock()
        self.box.drivers = {1: driver}
        self.box.box_ids = {1: bytes(range(12))}
        old = dict(material="PLA", color="#E9E9E5", name="Hyper PLA",
                   brand="Creality", target_temp=220, spoolman_id=12)
        self.box.set_profile(3, old)
        self.box.set_profile(0, dict(material="ABS", color="#FFFFFF"))
        self.box.unknown_rfid[3] = {"code": "old"}
        self.box._reconcile_presence(1, 9)
        self.box._reconcile_presence(1, 1)
        self.assertEqual(self.box.profile(3)["color"], "#E9E9E5")
        self.box._reconcile_presence(1, 9)
        self.assertFalse(any(self.box.profile(3).values()))
        self.assertNotIn(3, self.box.unknown_rfid)
        self.assertEqual(self.box.profile(0)["material"], "ABS")
        driver.query_rfid_records.assert_not_called()
        self.box.set_profile(3, dict(material="PETG", color="#123456"))
        self.box._reconcile_presence(1, 9)
        self.assertEqual(self.box.profile(3)["material"], "PETG")

    def test_duplicate_insertion_after_manual_profile_is_not_new_spool(self):
        self.box.drivers = {1: mock.Mock()}
        self.box.box_ids = {1: bytes(range(12))}
        self.box.store.set_setting("rfid_insert_reading_enabled", False)
        self.box._reconcile_presence(1, 0)
        self.box._reconcile_presence(1, 1)
        self.box.save_manual_profile(
            0, dict(material="PLA", color="#C12E1F"))
        for _ in range(2):
            self.box._handle_slot_events(1, (1, 0, 0, 0))
            self.assertEqual(self.box.profile(0)["color"], "#C12E1F")
        # A removal/reinsertion can happen entirely between mask samples.
        self.box._handle_slot_events(1, (2, 0, 0, 0))
        self.box._handle_slot_events(1, (1, 0, 0, 0))
        self.assertFalse(self.box.profile(0)["material"])

    def test_duplicate_insertion_after_no_tag_and_manual_profile(self):
        self.box.drivers = {1: mock.Mock()}
        self.box.box_ids = {1: bytes(range(12))}
        self.box.store.set_setting("rfid_insert_reading_enabled", True)
        with mock.patch.object(self.box, "_query_rfid_sample",
                               return_value=("none", None)) as read:
            self.box._reconcile_presence(1, 0)
            self.box._reconcile_presence(1, 1)
            self.assertEqual(self.box._read_rfid_result(0), "none")
            self.assertNotIn(0, self.box.rfid_pending)
            self.box.save_manual_profile(
                0, dict(material="PETG", color="#123456"))
            read.reset_mock()
            self.box._handle_slot_events(1, (1, 0, 0, 0))
            read.assert_not_called()
        self.assertEqual(self.box.profile(0)["color"], "#123456")

    def test_insertion_without_tag_does_not_restore_old_color(self):
        driver = mock.Mock()
        self.box.drivers = {1: driver}
        self.box.store.set_setting("rfid_insert_reading_enabled", True)
        self.box.set_profile(3, dict(material="PLA", color="#FFFFFF"))
        driver.query_rfid_records.return_value = SimpleNamespace(
            status=0, records={"D": "none"}, fields={})
        self.box._handle_slot_events(1, (0, 0, 0, 1))
        self.assertIn(3, self.box.rfid_pending)
        self.assertEqual(self.box._read_rfid_result(3), "none")
        self.assertFalse(any(self.box.profile(3).values()))
        self.assertNotIn(3, self.box.rfid_pending)

    def test_imported_slots_keep_default_materials(self):
        path = Path(self.box.store.path)
        path.write_text(
            '{"slots":{"0102030405060708090a0b0c:3":'
            '{"material":"PETG","color":"#C12E1F"}}}')
        store = box.BoxStore(str(path))
        self.assertEqual(store.materials, box.DEFAULT_MATERIALS)
        self.assertEqual(store.profile("0102030405060708090a0b0c:3")["color"],
                         "#C12E1F")

        path.write_text('{"materials":{}}')
        self.assertEqual(box.BoxStore(str(path)).materials, {})

    def test_startup_waits_for_transport_without_actuation(self):
        self.assertFalse(self.box.drivers_ready)
        self.assertEqual(self.box.drivers, {})
        self.printer.firmware.requests.clear()
        self.box._serial_ready()
        self.box._serial_ready()
        self.assertEqual(len(self.printer.reactor.callbacks), 1)
        self.assertEqual(self.printer.firmware.requests, [])
        self.assertEqual(self.box.store.path,
                         str(Path(self.directory.name) / 'filament_box.json'))

    def test_disconnect_cancels_operations_and_allows_rediscovery(self):
        self.box.drivers_ready = True
        generation = self.box.fault_generation
        self.box._serial_ready()
        self.printer.send_event('serial_485:disconnect', 'test')
        self.assertFalse(self.box.drivers_ready)
        with self.assertRaises(box.BoxError):
            self.box.check_operation_abort(generation)
        self.box._serial_ready()
        self.assertEqual(len(self.printer.reactor.callbacks), 2)

    def test_stale_enumeration_cannot_restore_readiness(self):
        self.box._serial_ready()
        callback = self.printer.reactor.callbacks.pop()
        self.box._native_startup = mock.Mock(
            side_effect=lambda *a, **k: self.disconnect_result())
        callback(100.)
        self.assertFalse(self.box.drivers_ready)
        self.assertEqual(self.box.drivers, {})

    def disconnect_result(self):
        self.box._disconnect()
        return SimpleNamespace(evidence={}, errors=(), online={}, known={})

    def test_upstream_filament_event_reaches_cfs_without_kalico_helpers(self):
        self.box.drivers = {1: mock.Mock()}
        printer = self.printer
        printer.objects['gcode_macro'] = mock.Mock()
        printer.objects['idle_timeout'] = mock.Mock()
        printer.objects['idle_timeout'].get_status.return_value = {
            'state': 'Printing'}
        sd = printer.objects['virtual_sdcard'] = mock.Mock()
        sd.is_active.return_value = True
        parser = configparser.RawConfigParser()
        section = 'filament_switch_sensor filament_sensor'
        parser.read_dict({section: {'pause_on_runout': 'False',
                                    'runout_gcode': 'BOX_RUNOUT_CHECK'}})
        helper = filament_switch_sensor.RunoutHelper(ConfigWrapper(
            printer, parser, {}, section))
        helper.filament_present = True
        helper._handle_ready()
        printer.objects[section] = SimpleNamespace(runout_helper=helper)
        self.box._printhead_cleared = mock.Mock()
        self.box._install_runout_source_observer(103.)
        first_handler = helper._runout_event_handler
        self.box._install_runout_source_observer(103.)
        self.assertIs(helper._runout_event_handler, first_handler)
        helper.note_filament_present(103., False)
        self.assertTrue(self.box._sensor_runout_cfs)
        self.assertFalse(self.box.runout_defer_active)
        self.box._printhead_cleared.assert_called_once()
        self.box.cancel_runout_defer()
        self.assertFalse(self.box.runout_defer_active)
        self.assertTrue(self.box._sensor_runout_taken)
        self.assertLess(helper.min_event_systime, printer.reactor.NEVER)

    def make_stats(self):
        printer = self.printer
        printer.objects['filament_switch_sensor filament_sensor'] = (
            SimpleNamespace(runout_helper=SimpleNamespace(
                min_event_systime=0., event_delay=3.)))
        move = printer.objects['gcode_move'] = mock.Mock()
        move.get_status.return_value = {
            'position': SimpleNamespace(e=0.), 'extrude_factor': 1.}
        parser = configparser.RawConfigParser()
        parser.add_section('print_stats')
        stats = print_stats.PrintStats(ConfigWrapper(
            printer, parser, {}, 'print_stats'))
        printer.objects['print_stats'] = stats
        return stats

    def test_print_finish_events_clear_cfs_recovery_state(self):
        stats = self.make_stats()
        for method, args in ((stats.note_complete, ()),
                             (stats.note_error, ('failed',)),
                             (stats.note_cancel, ())):
            stats.note_start()
            self.box.change_engine.pending = object()
            self.box.change_engine.tool_map = {1: 3}
            method(*args)
            self.assertIsNone(self.box.change_engine.pending)
            self.assertEqual(self.box.change_engine.tool_map, {})

    def test_sd_load_event_follows_file_and_stats_initialization(self):
        stats = self.make_stats()
        path = Path(self.directory.name) / 'synthetic.gcode'
        path.write_text('T0\nG1 X10\n')
        sd = virtual_sdcard.VirtualSD.__new__(virtual_sdcard.VirtualSD)
        sd.printer = self.printer
        sd.sdcard_dirname = self.directory.name
        sd.gcode = self.printer.gcode
        sd.print_stats = stats
        sd.executor = SimpleNamespace(
            submit=lambda function, *a, **kw: function(*a, **kw),
            wrap_obj=lambda obj: obj)
        self.printer.objects['virtual_sdcard'] = sd
        observed = []

        def loaded():
            observed.append((stats.filename, Path(sd.current_file.name).name))

        self.printer.register_event_handler('virtual_sdcard:load_file', loaded)
        command = mock.Mock()
        command.error = RuntimeError
        sd._load_file(command, path.name)
        self.addCleanup(sd.current_file.close)
        self.assertEqual(observed, [('synthetic.gcode', 'synthetic.gcode')])
        self.assertEqual(sd.file_position, 0)

    def test_part_fan_override_uses_and_restores_upstream_speed_status(self):
        physical = fan.Fan.__new__(fan.Fan)
        physical.last_req_value = .2
        physical.tachometer = fan.FanTachometer.__new__(fan.FanTachometer)
        physical.tachometer._freq_counter = None
        physical.gcrq = mock.Mock()
        printer_fan = fan.PrinterFan.__new__(fan.PrinterFan)
        printer_fan.fan = physical
        self.printer.objects['fan'] = printer_fan
        with self.box.part_fan_override(.8):
            physical.gcrq.queue_gcode_request.assert_called_with(.8)
        self.assertEqual(physical.gcrq.queue_gcode_request.call_args_list,
                         [mock.call(.8), mock.call(.2)])
        self.assertIs(self.box._zone(),
                      self.printer.objects['extended_zone_transform'])

    def test_readiness_waits_for_rfid_initialization(self):
        self.box._native_startup = mock.Mock(return_value=(
            SimpleNamespace(evidence={}, errors=(), online={}, known={})))
        observed = []
        self.box._initialize_rfid = lambda evidence: observed.append(
            self.box.drivers_ready)
        self.box._serial_ready()
        self.printer.reactor.callbacks[-1](100.)
        self.assertEqual(observed, [False])
        self.assertTrue(self.box.drivers_ready)

    def test_external_runout_is_not_replayed_at_infill(self):
        self.box.last_loaded_slot = self.box.external_slot
        helper, _ = self.install_deferred_runout_sensor(external=True)
        self.assertFalse(self.box.runout_defer_active)
        self.assertIsNone(self.box._deferred_runout_handler)
        self.box._observe_sd_line(';TYPE:Internal infill')
        self.printer.gcode.run_script_from_command.assert_called_once_with(
            '_RUNOUT_REFILL\nM400')

    def test_sensor_runout_after_cancel_does_not_pause_an_idle_printer(self):
        stats = self.make_stats()
        stats.note_start()
        helper, _ = self.install_deferred_runout_sensor(external=True)
        stats.note_cancel()
        self.printer.objects['virtual_sdcard'].is_active = lambda: False
        pause = self.printer.objects['pause_resume']
        pause.is_paused = False
        helper.runout_pause = True
        helper.filament_present = True
        self.printer.gcode.run_script.reset_mock()
        self.printer.gcode.run_script_from_command.reset_mock()

        # Service motion still reports idle_timeout=Printing after cancel.
        helper.note_filament_present(110., False)
        self.printer.reactor.callbacks.pop()(110.)

        pause.send_pause_command.assert_not_called()
        self.printer.gcode.run_script.assert_not_called()
        self.printer.gcode.run_script_from_command.assert_not_called()
        self.assertEqual(stats.state, 'cancelled')
        self.assertLess(helper.min_event_systime, self.printer.reactor.NEVER)
        self.assertIs(self.box._print_idle(mock.Mock()),
                      self.printer.objects['virtual_sdcard'])

    def test_paused_inspection_keeps_sensor_events_without_runout(self):
        stats = self.make_stats()
        stats.note_start()
        helper, _ = self.install_deferred_runout_sensor(external=True)
        stats.note_pause()
        self.printer.objects['virtual_sdcard'].is_active = lambda: False
        pause = self.printer.objects['pause_resume']
        pause.is_paused = True
        helper.runout_pause = True
        helper.filament_present = True
        self.printer.gcode.run_script.reset_mock()
        self.printer.gcode.run_script_from_command.reset_mock()
        events = []
        for name in ('runout', 'insert'):
            self.printer.register_event_handler(
                'filament:' + name,
                lambda time, sensor, name=name: events.append(name))

        helper.note_filament_present(110., False)
        self.printer.reactor.callbacks.pop()(110.)
        self.assertFalse(helper.get_status(110.)['filament_detected'])
        helper.note_filament_present(114., True)

        self.assertTrue(helper.get_status(114.)['filament_detected'])
        self.assertEqual(events, ['runout', 'insert'])
        pause.send_pause_command.assert_not_called()
        self.printer.gcode.run_script.assert_not_called()
        self.printer.gcode.run_script_from_command.assert_not_called()
        self.assertTrue(pause.is_paused)
        self.assertEqual(stats.state, 'paused')

    def test_active_print_sensor_runout_still_pauses(self):
        stats = self.make_stats()
        stats.note_start()
        helper, _ = self.install_deferred_runout_sensor(external=True)
        self.printer.objects['pause_resume'].is_paused = False
        helper.runout_pause = True
        helper.filament_present = True
        self.printer.gcode.run_script.reset_mock()
        self.printer.gcode.run_script_from_command.reset_mock()

        helper.note_filament_present(110., False)
        self.printer.reactor.callbacks.pop()(110.)

        pause = self.printer.objects['pause_resume']
        pause.send_pause_command.assert_called_once()
        self.printer.gcode.run_script_from_command.assert_called_once_with(
            'PAUSE\n_RUNOUT_REFILL\nM400')

    def test_external_runout_with_cfs_attached_preserves_stock_pause(self):
        self.box.drivers = {1: mock.Mock()}
        self.box.last_loaded_slot = self.box.external_slot
        helper, _ = self.install_deferred_runout_sensor(
            external=True, distance=0., dispatch=False, stock_pause=True)
        self.assertFalse(self.box._sensor_runout_cfs)
        self.assertFalse(self.box.runout_defer_active)
        self.printer.reactor.callbacks.pop()(103.)
        pause = self.printer.objects['pause_resume']
        pause.send_pause_command.assert_called_once()
        self.printer.gcode.run_script_from_command.assert_called_once_with(
            'PAUSE\n_RUNOUT_REFILL\nM400')

    def install_deferred_runout_sensor(self, external=False, distance=50.,
                                        dispatch=True, stock_pause=False):
        if not external:
            self.box.drivers = {1: mock.Mock()}
        printer = self.printer
        if printer.lookup_object('print_stats', None) is None:
            self.make_stats().note_start()
        macro = printer.objects['gcode_macro'] = mock.Mock()
        macro.load_template.return_value = SimpleNamespace(
            render=lambda: '_RUNOUT_REFILL' if external else 'BOX_RUNOUT_CHECK')
        printer.objects['idle_timeout'] = SimpleNamespace(
            get_status=lambda time: {'state': 'Printing'})
        printer.objects['virtual_sdcard'] = SimpleNamespace(
            is_active=lambda: True, gcode=printer.gcode)
        parser = configparser.RawConfigParser()
        section = 'filament_switch_sensor filament_sensor'
        parser.read_dict({section: {'pause_on_runout': 'False',
                                    'runout_gcode': 'BOX_RUNOUT_CHECK'}})
        helper = filament_switch_sensor.RunoutHelper(ConfigWrapper(
            printer, parser, {}, section))
        helper.filament_present = True
        helper._handle_ready()
        printer.objects[section] = SimpleNamespace(runout_helper=helper)
        self.box._printhead_cleared = mock.Mock()
        self.box.runout_defer_distance = distance
        helper.runout_pause = stock_pause
        extruder = printer.objects['toolhead'].get_extruder()
        extruder.find_past_position.return_value = 100.
        self.box._install_runout_source_observer(103.)
        helper.note_filament_present(103., False)
        if dispatch:
            printer.reactor.callbacks.pop()(103.)
        return helper, extruder

    def test_stale_sensor_callback_does_not_cancel_replacement_runout(self):
        helper, _ = self.install_deferred_runout_sensor()
        stats = self.printer.objects['print_stats']
        old_started = stats.print_start_time
        stats.note_cancel()
        stats.reset()
        self.printer.reactor.pause(120.)
        stats.note_start()
        # New print now owns its own armed runout.
        self.box.runout_defer_active = True
        self.box._deferred_runout_handler = mock.Mock()
        current_handler = self.box._deferred_runout_handler
        for started in (old_started, None):
            helper._runout_event_handler(121., started)
            self.assertTrue(self.box.runout_defer_active)
            self.assertIs(self.box._deferred_runout_handler, current_handler)

    def test_runout_distance_fallback_counts_executed_net_extrusion(self):
        helper, extruder = self.install_deferred_runout_sensor(stock_pause=True)
        extruder.find_past_position.return_value = 80.
        self.assertLess(self.box._poll_deferred_runout(104.),
                        self.printer.reactor.NEVER)
        extruder.find_past_position.return_value = 149.
        self.box._poll_deferred_runout(105.)
        self.printer.gcode.run_script.assert_not_called()
        extruder.find_past_position.return_value = 150.
        self.assertEqual(self.box._poll_deferred_runout(106.),
                         self.printer.reactor.NEVER)
        self.printer.gcode.run_script_from_command.assert_called_once_with(
            'BOX_RUNOUT_CHECK')
        self.assertFalse(self.box.runout_defer_active)
        pause = self.printer.objects['pause_resume']
        pause.send_pause_command.assert_not_called()

    def test_infill_dispatch_cancels_distance_fallback(self):
        helper, extruder = self.install_deferred_runout_sensor()
        self.box._observe_sd_line(';TYPE:Internal infill')
        self.printer.gcode.run_script_from_command.assert_called_once_with(
            'BOX_RUNOUT_CHECK')
        extruder.find_past_position.return_value = 200.
        self.assertEqual(self.box._poll_deferred_runout(104.),
                         self.printer.reactor.NEVER)
        self.assertEqual(
            self.printer.gcode.run_script_from_command.call_count, 1)

    def test_zero_distance_cfs_runout_never_prepause_or_double_dispatch(self):
        helper, _ = self.install_deferred_runout_sensor(
            distance=0., dispatch=False, stock_pause=True)
        stats = self.printer.objects['print_stats']
        pause = self.printer.objects['pause_resume']
        callback = self.printer.reactor.callbacks.pop()
        self.assertFalse(self.box.runout_defer_active)
        # The sparse marker can be processed while the stock callback waits.
        self.box._observe_sd_line(';TYPE:Sparse infill')
        self.printer.gcode.run_script_from_command.assert_not_called()
        self.box.change_engine.runout = mock.Mock(return_value=True)
        self.printer.gcode.run_script_from_command.side_effect = (
            lambda script: self.box.cmd_runout(mock.Mock()))
        callback(103.)
        self.box._observe_sd_line(';TYPE:Sparse infill')
        self.printer.gcode.run_script_from_command.assert_called_once_with(
            'BOX_RUNOUT_CHECK')
        self.box.change_engine.runout.assert_called_once()
        pause.send_pause_command.assert_not_called()
        self.assertEqual(stats.state, 'printing')
        self.assertFalse(pause.is_paused)
        self.assertLess(helper.min_event_systime, self.printer.reactor.NEVER)

    def test_sparse_dispatch_claims_before_queued_stock_callback(self):
        helper, _ = self.install_deferred_runout_sensor(
            dispatch=False, stock_pause=True)
        pause = self.printer.objects['pause_resume']
        callback = self.printer.reactor.callbacks.pop()
        from contextlib import contextmanager
        @contextmanager
        def mutex():
            # The stock callback runs while sparse infill is waiting for
            # the G-code mutex, exactly where the pre-pause used to win.
            callback(103.)
            yield
        self.printer.gcode.get_mutex.return_value = mutex()
        self.box._observe_sd_line(';TYPE:Sparse infill')
        self.printer.gcode.run_script_from_command.assert_called_once_with(
            'BOX_RUNOUT_CHECK')
        pause.send_pause_command.assert_not_called()
        self.assertFalse(self.box.runout_defer_active)
        self.assertLess(helper.min_event_systime, self.printer.reactor.NEVER)

    def test_cfs_dispatch_respects_pause_or_cancel_at_mutex(self):
        from contextlib import contextmanager
        for action in ('pause', 'cancel'):
            with self.subTest(action=action):
                pause = self.printer.objects['pause_resume']
                pause.pause_command_sent = pause.cancel_request_pending = False
                helper, _ = self.install_deferred_runout_sensor(
                    distance=0., dispatch=False, stock_pause=True)
                callback = self.printer.reactor.callbacks.pop()
                self.printer.gcode.run_script_from_command.reset_mock()
                @contextmanager
                def mutex():
                    if action == 'pause':
                        pause.pause_command_sent = True
                    else:
                        pause.cancel_request_pending = True
                    yield
                self.printer.gcode.get_mutex.return_value = mutex()
                callback(103.)
                self.printer.gcode.run_script_from_command.assert_not_called()
                pause.send_pause_command.assert_not_called()
                self.assertLess(helper.min_event_systime,
                                self.printer.reactor.NEVER)

    def test_service_sensor_edge_cannot_start_second_runout(self):
        helper, _ = self.install_deferred_runout_sensor(
            distance=0., dispatch=False, stock_pause=True)
        callback = self.printer.reactor.callbacks.pop()
        self.box.change_engine.runout = mock.Mock(return_value=True)
        def command(script):
            self.box.change_engine.pending = SimpleNamespace(
                runout_recovery=True)
            # A later sensor callback during service must not reset the
            # ownership of the first automatic runout.
            self.box._handle_filament_runout(104., 'filament_sensor')
            helper._runout_event_handler(
                104., self.printer.objects['print_stats'].print_start_time)
            self.box.change_engine.pending = None
            return self.box.cmd_runout(mock.Mock())
        self.printer.gcode.run_script_from_command.side_effect = command
        callback(103.)
        self.printer.gcode.run_script_from_command.assert_called_once_with(
            'BOX_RUNOUT_CHECK')
        self.box.change_engine.runout.assert_called_once()
        pause = self.printer.objects['pause_resume']
        pause.send_pause_command.assert_not_called()

    def test_transport_loss_pauses_without_erasing_job_recovery(self):
        engine = self.box.change_engine
        engine.mapping_filename = 'synthetic.gcode'
        engine.tool_map = {0: 2}
        engine.active_tool, engine.active_slot = 0, 2
        self.box.drivers = {1: mock.Mock()}
        self.box.path_owner = 2
        self.box.runout_active, self.box.runout_origin = True, 2
        self.box.klippy_ready = True
        self.box.pause_print = mock.Mock()
        self.printer.objects['print_stats'] = SimpleNamespace(state='printing')
        self.printer.send_event('serial_485:disconnect', 'reader_error')
        self.box.pause_print.assert_called_once()
        self.assertEqual(engine.tool_map, {0: 2})
        self.assertEqual(self.box.path_owner, 2)
        self.assertEqual(self.box.runout_origin, 2)
        self.assertTrue(self.box.klippy_ready)
        self.assertFalse(self.box.drivers_ready)
        self.assertIsNotNone(engine.resume_recovery)
        self.assertEqual(engine.resume_recovery.target, 2)
        self.assertTrue(engine.resume_recovery.automatic)

    def test_transport_recovery_restarts_polling_without_new_klippy_ready(self):
        self.box.klippy_ready = True
        self.box.path_owner = 2
        self.printer.send_event('serial_485:disconnect', 'test')
        self.box._native_startup = mock.Mock(return_value=(
            SimpleNamespace(evidence={}, errors=(), online={}, known={})))
        self.box._initialize_rfid = mock.Mock()
        self.box.next_idle_snapshot = 105.
        self.printer.send_event('serial_485:ready')
        self.printer.reactor.callbacks[-1](100.)
        self.assertTrue(self.box.drivers_ready)
        self.assertTrue(self.box.klippy_ready)
        self.assertEqual(self.box.path_owner, 2)
        self.assertEqual(self.box.next_idle_snapshot, 0.)
        self.assertEqual(self.printer.reactor.timers[self.box.poll_timer],
                         self.printer.reactor.NOW)

    def test_klipper_disconnect_still_clears_terminal_state(self):
        self.box.klippy_ready = True
        self.box.path_owner = 2
        self.box.change_engine.tool_map = {0: 2}
        self.printer.send_event('klippy:disconnect')
        self.assertFalse(self.box.klippy_ready)
        self.assertIsNone(self.box.path_owner)
        self.assertEqual(self.box.change_engine.tool_map, {})

    def test_job_enumeration_does_not_rebind_external_to_a_new_box(self):
        self.box.klippy_ready = True
        self.box.change_engine.mapping_filename = 'external.gcode'
        self.box.change_engine.tool_map = {0: 0}
        uid = bytes(range(1, 13))
        self.box._native_startup = mock.Mock(return_value=(
            SimpleNamespace(evidence={}, errors=(), online={1: uid},
                            known={1: uid})))
        self.box._initialize_rfid = mock.Mock()
        self.box._serial_ready()
        self.printer.reactor.callbacks[-1](100.)
        self.assertEqual(self.box.external_slot, 0)
        self.assertEqual(self.box.drivers, {})

    def test_retained_native_observation_preserves_inlet_baseline(self):
        self.box.klippy_ready = True
        self.box.change_engine.mapping_filename = 'synthetic.gcode'
        uid = bytes(range(1, 13))
        self.box.box_ids = {1: uid}
        fact = k2_hardware_bus_cfs.DeviceEvidence(4, 2, 4, 4, 3, 0, b"")
        self.box._native_startup = mock.Mock(return_value=SimpleNamespace(
            errors=(), online={1: uid}, known={1: uid}, evidence={1: fact}))
        self.box._initialize_rfid = mock.Mock()
        self.box._serial_ready()
        self.printer.reactor.callbacks[-1](100.)
        self.assertEqual(self.box._native_startup.call_args.args[1], {1: uid})
        self.assertEqual(self.box.rfid_presence, {1: 3})
        self.box._initialize_rfid.assert_not_called()

    def test_retained_native_identity_conflict_stops_job(self):
        self.box.klippy_ready = True
        self.box.change_engine.mapping_filename = 'synthetic.gcode'
        uid = bytes(range(1, 13))
        self.box.box_ids = {1: uid}
        self.box._native_startup = mock.Mock(return_value=SimpleNamespace(
            errors=(k2_hardware_bus_cfs.IDENTITY_CHANGED,),
            online={}, known={1: uid}, evidence={}))
        self.box._serial_ready()
        self.printer.reactor.callbacks[-1](100.)
        self.assertIn("CFS identity changed", self.printer.shutdown)
        self.assertFalse(self.box.drivers_ready)

    def test_job_enumeration_rejects_controller_identity_replacement(self):
        self.box.klippy_ready = True
        self.box.change_engine.mapping_filename = 'synthetic.gcode'
        self.box.box_ids = {1: bytes(range(1, 13))}
        self.box.drivers = {1: mock.Mock()}
        replacement = bytes(range(13, 25))
        self.box._native_startup = mock.Mock(return_value=(
            SimpleNamespace(evidence={}, errors=(), online={1: replacement},
                            known={1: replacement})))
        self.box._initialize_rfid = mock.Mock()
        self.box._serial_ready()
        self.printer.reactor.callbacks[-1](100.)
        self.assertIn('CFS identity changed', self.printer.shutdown)
        self.assertFalse(self.box.drivers_ready)
        self.box._initialize_rfid.assert_not_called()

from dataclasses import replace
import time
import unittest
from types import SimpleNamespace
from unittest import mock

import test_cfs_lifecycle as lifecycle
from extras import beeper, external_rfid_reader, motor_control
from hardware_bus_native_fixture import Fixture
from extras.serial_485 import (build_485_body, build_485_frame, BusDeferred,
                               BusReadAmbiguous, BusReadFenced)


TAP_RECORD = (
    b"10126" b"TEST" b"01" b"000001" b"#112233" b"0001" b"000001"
    + b"\x00" * 6
)


class ExternalRfidReaderTests(unittest.TestCase):
    def setUp(self):
        lifecycle.CFSLifecycleTests.setUp(self)
        self.printer.objects["filament_switch_sensor filament_sensor"] = (
            mock.Mock())
        self.config = mock.Mock()
        self.config.get_printer.return_value = self.printer
        self.config.get.side_effect = lambda name, default: default
        self.config.getboolean.side_effect = lambda name, default: default
        self.reader = external_rfid_reader.load_config(self.config)
        self.applied = mock.Mock()
        self.printer.register_event_handler("external_rfid_reader:applied",
                                            self.applied)
        args = self.printer.objects["buttons"].register_buttons.call_args.args
        self.assertEqual(args[0], ["!PA5"])
        self.notify = args[1]
        self.reactor = self.printer.reactor
        self.bus = self.printer.objects["serial_485 serial485"]
        self.send = self.bus.cmd_send_data_with_response
        self.bus.try_send_data_with_response.side_effect = (
            lambda packet, timeout: (True, self.send(
                packet, timeout=timeout, attempts=1)))
        self.send.side_effect = None
        self.send.return_value = build_485_frame(0x11, 0x02, TAP_RECORD)
        self.printer.send_event("serial_485:ready")
        self.complete_cfs_startup()

    def complete_cfs_startup(self, count=0, errors=()):
        online = {i: bytes([i]) * 12 for i in range(1, count + 1)}
        result = SimpleNamespace(evidence={}, errors=errors, online=online,
                                 known=online)
        with mock.patch.object(self.box, '_native_startup',
                               return_value=result), \
                mock.patch.object(self.box, '_initialize_rfid'):
            self.box._enumerate(self.reactor.now,
                                self.box._connection_generation)

    def attach_motor_startup(self):
        control = motor_control.MotorControl.__new__(motor_control.MotorControl)
        control.printer = self.printer
        control._startup_generation = 1
        control._homing_startup_waiters = []
        control._startup_complete = False
        control._startup_restart_pending = False
        control._startup_transport_stopped = False
        self.printer.objects['motor_control'] = control
        return control

    def complete_motor_startup(self, control, ready=True):
        control._startup_complete = True
        control.is_ready = ready
        control.motor_params_init = ready
        control._notify_startup_settled()

    def step(self):
        timer = self.reader.timer
        wake = self.reactor.timers[timer]
        self.assertNotEqual(wake, self.reactor.NEVER)
        self.reactor.now = max(self.reactor.now, wake)
        self.reactor.timers[timer] = self.reactor.NEVER
        self.reactor.timers[timer] = timer(self.reactor.now)

    def drain(self):
        for _ in range(20):
            if self.reactor.timers[self.reader.timer] == self.reactor.NEVER:
                return
            self.step()
        self.fail("Unbounded side reader retries")

    def tap(self):
        self.notify(self.reactor.now, 1)
        self.drain()

    def applied_scans(self):
        return self.applied.call_count

    def test_successful_scan_schedules_native_bell_not_cached_read(self):
        bell = beeper.load_config(self.config)
        self.reader.cmd_RFID_READER_READ(mock.Mock())
        self.assertFalse(bell.pending)
        self.send.return_value = build_485_frame(
            0x11, 0x02, TAP_RECORD.replace(b'#112233', b'#445566'))
        self.tap()
        self.assertTrue(bell.pending)
        with mock.patch.object(beeper, "_open_beeper", return_value=None):
            bell._pulse(self.reactor.now)
        self.tap()
        self.assertFalse(bell.pending)

    def test_tap_updates_external_spool_without_cfs(self):
        self.notify(0.0, 0)
        self.send.assert_not_called()
        self.tap()
        self.send.assert_called_once_with(
            build_485_body(0x11, 0x02, header_byte=0xFF),
            timeout=0.5, attempts=1)
        profile = self.box.profile(self.box.external_slot)
        self.assertEqual(profile["material"], "PLA")
        self.assertEqual(profile["color"], "#112233")
        self.assertTrue(profile["rfid_identified"])
        slots = self.box.get_status(0.)["slots"]
        slot = next(s for s in slots if s["external"])
        self.assertTrue(slot["rfid_identified"])
        self.assertFalse(slot["loaded"])
        self.assertEqual(self.applied_scans(), 1)

    def test_override_can_change_the_pin_or_disable_the_reader(self):
        buttons = self.printer.objects["buttons"].register_buttons
        self.config.get.side_effect = None
        self.config.get.return_value = "!PC1"
        external_rfid_reader.load_config(self.config)
        self.assertEqual(buttons.call_args.args[0], ["!PC1"])
        buttons.reset_mock()
        self.config.getboolean.side_effect = None
        self.config.getboolean.return_value = False
        external_rfid_reader.load_config(self.config)
        buttons.assert_not_called()

    def test_failed_reads_keep_external_profile(self):
        self.tap()
        previous = self.box.profile(self.box.external_slot)
        unreadable = (
            None,
            build_485_frame(0x11, 0x02, b"unknown"),
            build_485_frame(0x11, 0x02, b"incomplete"),
            build_485_frame(0x11, 0x02, b"\xff" * 40),
            build_485_frame(0x11, 0x02, b"\x00" * 40),
            build_485_frame(0x11, 0x02, TAP_RECORD, header_byte=1),
            self.send.return_value[:-1]
            + bytes([self.send.return_value[-1] ^ 1]),
        )
        with (mock.patch.object(self.box.store, "save") as save,
              self.assertLogs(level="WARNING")):
            for response in unreadable:
                with self.subTest(response=response):
                    self.send.return_value = response
                    self.tap()
                    save.assert_not_called()
                    self.assertEqual(self.applied_scans(), 1)
                    self.assertEqual(
                        self.box.profile(self.box.external_slot), previous)

    def test_unmapped_tag_does_not_count_as_applied(self):
        unknown = TAP_RECORD.replace(b"000001#112233", b"ZZZZ99#112233")
        self.send.return_value = build_485_frame(0x11, 0x02, unknown)
        self.tap()
        self.assertFalse(self.box.profile(self.box.external_slot)["material"])
        self.assertEqual(self.applied_scans(), 0)
        self.assertEqual(self.reader.last_record, unknown.decode().rstrip(
            "\x00").ljust(40))

    def test_delayed_cache_is_read_with_bounded_retries(self):
        frame = self.send.return_value
        self.send.side_effect = [
            None, build_485_frame(0x11, 0x02, b"unknown"), frame]
        start = self.reactor.now
        self.notify(start, True)
        self.step()
        self.assertAlmostEqual(
            self.reactor.timers[self.reader.timer], start + .15)
        self.step()
        self.assertAlmostEqual(
            self.reactor.timers[self.reader.timer], start + .45)
        self.drain()
        self.assertEqual(self.send.call_count, 3)
        self.assertEqual(
            self.box.profile(self.box.external_slot)["material"], "PLA")

    def test_no_response_respects_wall_budget_and_single_attempt(self):
        def timeout(_packet, timeout, attempts):
            self.assertEqual(attempts, 1)
            self.reactor.now += timeout
            return None
        self.send.side_effect = timeout
        start = self.reactor.now
        self.tap()
        self.assertLessEqual(self.reactor.now, start + 2.)
        self.assertLessEqual(self.send.call_count, 4)
        self.assertIsNone(self.reader.pending)

    def test_typed_defer_keeps_fresh_attempt_without_consuming_budget(self):
        self.bus.try_send_data_with_response.side_effect = [
            BusDeferred("pre tx"),
            (True, build_485_frame(0x11,0x02,TAP_RECORD))]
        self.notify(self.reactor.now,True)
        self.step()
        self.assertIsNotNone(self.reader.pending)
        self.assertEqual(self.reader.pending[2],0)
        self.assertEqual(self.applied_scans(),0)
        self.drain()
        self.assertEqual(self.applied_scans(),1)

    def test_optional_read_fence_holds_latch_without_replay_or_pause(self):
        for failure in (BusReadAmbiguous("owned read"), BusReadFenced("no tx")):
            with self.subTest(failure=failure):
                self.reader.read_fenced=False
                self.reader.needs_drain=False
                self.setup_cfs_activity(printing=True)
                self.box.pause_print=mock.Mock()
                read=self.bus.try_send_data_with_response
                read.reset_mock()
                read.side_effect=failure
                self.notify(self.reactor.now,True)
                self.drain()
                self.assertEqual(read.call_count,1)
                self.assertTrue(self.reader.read_fenced)
                self.assertTrue(self.reader.needs_drain)
                self.assertTrue(self.reader.get_status(0.)['scan_pending'])
                self.assertEqual(self.applied_scans(),0)
                for _ in range(3):
                    self.printer.send_event("box:poll_sample",self.box,None)
                    self.drain()
                self.notify(self.reactor.now,False)
                self.notify(self.reactor.now,True)
                self.drain()
                # Reader-local reconnect doesn't prove remote key closure.
                # A real shared-bus disconnect is separately safety-relevant.
                self.reader._transport_disconnect("test")
                self.reader._ready()
                self.drain()
                self.reader.cmd_RFID_READER_READ(mock.Mock())
                self.assertEqual(read.call_count,1)
                self.assertTrue(self.reader.needs_drain)
                self.box.pause_print.assert_not_called()

    def \
    test_native_optional_missing_cache_holds_notification_without_wire_replay(
            self):
        worker=Fixture()
        self.addCleanup(worker.close)
        worker.start_background()
        worker.device.on_write=lambda wire: None
        self.reader.serial=worker.bus
        self.setup_cfs_activity(printing=True)
        self.box.pause_print=mock.Mock()
        self.tap()
        # An idle probe can meet the native quiet boundary even when the
        # synthetic reactor clock advanced. Wait for actual admission via
        # existing poll events, not by asserting a particular wall gap.
        deadline=time.monotonic()+2.
        while not self.reader.read_fenced and not worker.device.writes:
            self.assertLess(time.monotonic(),deadline)
            self.printer.send_event("box:poll_sample",self.box,None)
            self.drain()
            if not worker.device.writes:
                time.sleep(.005)
        self.assertTrue(self.reader.read_fenced)
        self.assertTrue(self.reader.needs_drain)
        self.assertEqual(len(worker.device.writes),1)
        self.assertEqual(worker.device.writes[0][4],0x02)
        self.assertEqual(self.applied_scans(),0)
        for _ in range(3):
            self.printer.send_event("box:poll_sample",self.box,None)
            self.drain()
        self.notify(self.reactor.now,False)
        self.notify(self.reactor.now,True)
        self.drain()
        self.reader.cmd_RFID_READER_READ(mock.Mock())
        self.assertEqual(len(worker.device.writes),1)
        self.assertTrue(self.reader.needs_drain)
        self.box.pause_print.assert_not_called()

    def test_busy_bus_waits_without_enqueuing(self):
        self.bus.try_send_data_with_response.side_effect = (
            lambda *args: (False, None))
        self.notify(self.reactor.now, True)
        self.step()
        self.send.assert_not_called()
        self.bus.try_send_data_with_response.side_effect = (
            lambda packet, timeout: (True, self.send(
                packet, timeout=timeout, attempts=1)))
        self.drain()
        self.send.assert_called_once()

    def setup_cfs_activity(self, printing=False, operation=None):
        self.box.drivers = {1: mock.Mock()}
        self.box.drivers_ready = True
        self.box._startup_pending = False
        self.box.snapshot = replace(
            self.box.snapshot, data_ready=True, loaded_slot=0,
            filament_detected=True)
        self.box.path_owner = 0
        engine = self.box.change_engine
        if printing:
            self.printer.objects['print_stats'] = SimpleNamespace(
                state='printing', print_start_time=1.)
            engine.mapping_filename = 'test.gcode'
            engine.tool_map = {0: 0, 1: 1}
            engine.active_tool, engine.active_slot = 0, 0
        if operation:
            source, target = (0, None) if operation == "unload" else (0, 1)
            engine._op_start(operation, source, target, [operation])
            self.box.operation_depth = 1
        # Ordinary filament movement or print does not look idle.
        self.printer.objects['toolhead'].check_busy.return_value = (
            10., 0., False)
        return engine

    def test_printing_with_unknown_mapping_never_reads(self):
        engine = self.setup_cfs_activity(printing=True)
        engine.mapping_filename = None
        self.tap()
        self.send.assert_not_called()
        self.assertFalse(self.box.profile(self.box.external_slot)['material'])

    def test_unused_external_scans_during_cfs_load_unload_and_print(self):
        for printing, operation in ((False, 'load'), (False, 'unload'),
                                    (True, None), (True, 'load')):
            with self.subTest(printing=printing, operation=operation):
                engine = self.setup_cfs_activity(printing, operation)
                # Explicitly clear the previous simulated operation/state.
                if not operation:
                    engine.operation = None
                    self.box.operation_depth = 0
                self.reader.last_record = None
                self.send.reset_mock()
                before = (dict(engine.tool_map), self.box.hotend_filament(),
                          engine.active_slot, self.box.path_owner)
                with mock.patch.object(self.box, 'activate_spool') as activate:
                    self.tap()
                    activate.assert_not_called()
                self.send.assert_called_once()
                self.assertEqual(
                    self.box.profile(self.box.external_slot)['material'],
                    'PLA')
                self.assertEqual(before, (
                    dict(engine.tool_map), self.box.hotend_filament(),
                    engine.active_slot, self.box.path_owner))
        self.assertEqual(self.applied_scans(), 4)

    def test_unused_external_scan_during_cold_cfs_load(self):
        engine = self.setup_cfs_activity(operation='load')
        self.box.snapshot = replace(self.box.snapshot, loaded_slot=-1,
                                    filament_detected=False)
        self.box.path_owner = None
        engine._op_start('load', None, 1, ['load'])
        self.tap()
        self.send.assert_called_once()
        self.assertEqual(self.box.profile(self.box.external_slot)['color'],
                         '#112233')

    def test_manual_cfs_side_read_never_queues_on_busy_bus(self):
        self.setup_cfs_activity(operation='load')
        self.bus.try_send_data_with_response.side_effect = (
            lambda *args: (False, None))
        gcmd = mock.Mock()
        self.reader.cmd_RFID_READER_READ(gcmd)
        self.send.assert_not_called()
        gcmd.respond_info.assert_called_once_with(
            'Side RFID reader: bus busy')

    def test_external_ownership_and_uncertain_cfs_activity_block_scan(self):
        engine = self.setup_cfs_activity(printing=True)
        external = self.box.external_slot
        for where in ('mapped', 'loaded', 'path', 'pending', 'operation',
                      'recovery', 'api', 'uncertain', 'homing', 'cancel'):
            with self.subTest(where=where):
                engine.tool_map = {0: 0}
                self.box.snapshot = replace(self.box.snapshot,
                                            loaded_slot=0, data_ready=True)
                self.box.path_owner = 0
                engine.pending = engine.resume_recovery = None
                engine.operation = None
                self.box.operation_depth = 0
                self.box.api.active = None
                pause = self.printer.objects['pause_resume']
                pause.cancel_request_pending = False
                self.printer.objects['homing'] = SimpleNamespace(
                    has_active_homing_session=lambda: False)
                if where == 'mapped':
                    engine.tool_map[1] = external
                elif where == 'loaded':
                    self.box.snapshot = replace(self.box.snapshot,
                                                loaded_slot=external)
                elif where == 'path':
                    self.box.path_owner = external
                elif where == 'pending':
                    engine.pending = SimpleNamespace(
                        source=0, target=external, print_context=True)
                elif where == 'operation':
                    engine._op_start('load', 0, external, ['load'])
                elif where == 'recovery':
                    engine.resume_recovery = SimpleNamespace(target=external)
                elif where == 'api':
                    self.box.api.active = 'fake'
                    self.box.api.records['fake'] = {'slot': external}
                elif where == 'uncertain':
                    self.box.snapshot = replace(self.box.snapshot,
                                                data_ready=False)
                elif where == 'homing':
                    self.printer.objects['homing'] = SimpleNamespace(
                        has_active_homing_session=lambda: True)
                else:
                    pause.cancel_request_pending = True
                self.tap()
                self.send.assert_not_called()
        self.assertFalse(self.box.profile(external)['material'])

    def test_busy_cfs_scan_rearms_once_without_applying_stale_record(self):
        engine = self.setup_cfs_activity(operation='load')
        self.bus.try_send_data_with_response.side_effect = (
            lambda *args: (False, None))
        self.tap()
        self.send.assert_not_called()
        self.assertTrue(self.reader.needs_drain)
        engine.operation = None
        self.box.operation_depth = 0
        self.printer.objects['toolhead'].check_busy.return_value = (
            0., 100., True)
        def release(packet, timeout):
            self.notify(self.reactor.now, False)
            return True, self.send(packet, timeout=timeout, attempts=1)
        self.bus.try_send_data_with_response.side_effect = release
        self.printer.send_event('box:poll_sample')
        self.drain()
        self.send.assert_called_once()
        self.assertFalse(self.box.profile(self.box.external_slot)['material'])
        self.printer.send_event('box:poll_sample')
        self.drain()
        self.send.assert_called_once()
        self.send.return_value = build_485_frame(
            0x11, 0x02, TAP_RECORD.replace(b'#112233', b'#445566'))
        self.tap()
        self.assertEqual(self.box.profile(self.box.external_slot)['color'],
                         '#445566')

    def test_cfs_load_spoolman_link_cannot_be_stolen(self):
        self.setup_cfs_activity(operation='load')
        self.box.set_profile(1, {'material': 'PLA', 'spoolman_id': 42})
        record = TAP_RECORD[:-6] + b"000042"
        self.send.return_value = build_485_frame(0x11, 0x02, record)
        spool = dict(id=42, filament=dict(material='PETG', color_hex='ABCDEF'))
        with mock.patch('extras.box.threading.Thread') as thread, mock.patch(
                'extras.box._fetch_spoolman_spool', return_value=spool):
            self.tap()
            thread.call_args.kwargs['target']()
            self.reactor.callbacks.pop()(self.reactor.now)
        self.assertEqual(self.box.profile(1)['spoolman_id'], 42)
        self.assertIsNone(
            self.box.profile(self.box.external_slot)['spoolman_id'])
        self.assertEqual(self.applied_scans(), 0)

    def test_cfs_scan_resolution_rechecks_external_assignment(self):
        engine = self.setup_cfs_activity(printing=True)
        record = TAP_RECORD[:-6] + b"000042"
        self.send.return_value = build_485_frame(0x11, 0x02, record)
        spool = dict(id=42, filament=dict(material='PETG', color_hex='ABCDEF'))
        with mock.patch('extras.box.threading.Thread') as thread, mock.patch(
                'extras.box._fetch_spoolman_spool', return_value=spool):
            self.tap()
            thread.call_args.kwargs['target']()
            engine.tool_map[1] = self.box.external_slot
            self.reactor.callbacks.pop()(self.reactor.now)
        self.assertIsNone(
            self.box.profile(self.box.external_slot)['spoolman_id'])
        self.assertEqual(self.applied_scans(), 0)

    def test_settled_pause_scans_assigned_external_without_remapping(self):
        for count in (0, 1, 4):
            with self.subTest(count=count):
                self.box.drivers = {address: mock.Mock()
                    for address in range(1, count + 1)}
                self.reader.last_record = None
                stats = SimpleNamespace(state='paused', print_start_time=1.)
                self.printer.objects['print_stats'] = stats
                self.printer.objects['print_watch'] = watch = mock.Mock(
                    no_extrusion_prompt_active=False)
                watch._paused_service.return_value = 'motion'
                slot = self.box.external_slot
                engine = self.box.change_engine
                engine.mapping_filename = 'test.gcode'
                engine.tool_map = {0: slot}
                engine.active_tool, engine.active_slot = 0, slot
                self.printer.objects['pause_resume'].is_paused = True
                before = self.box.hotend_filament()
                self.tap()
                self.assertEqual(self.box.profile(slot)['material'], 'PLA')
                self.assertEqual(engine.tool_map, {0: slot})
                self.assertEqual(engine.active_slot, slot)
                self.assertEqual(self.box.hotend_filament(), before)
                watch._paused_service.assert_called()
                self.send.reset_mock()
                watch._paused_service.return_value = 'xy'
                self.tap()
                self.send.assert_not_called()
                watch._paused_service.return_value = 'motion'
                self.box.operation_depth = 1
                self.tap()
                self.send.assert_not_called()
                self.box.operation_depth = 0
                watch.no_extrusion_prompt_active = True
                self.tap()
                self.send.assert_not_called()
                watch.no_extrusion_prompt_active = False
                engine.pending = mock.Mock()
                self.tap()
                self.send.assert_not_called()
                engine.pending = None
                engine.resume_recovery = mock.Mock()
                self.tap()
                self.send.assert_not_called()
                engine.resume_recovery = None

    def test_manual_edit_during_read_prevents_stale_publication(self):
        frame = self.send.return_value
        def edit(*args, **kwargs):
            self.box.save_manual_profile(self.box.external_slot, dict(
                self.box.profile(self.box.external_slot),
                material='PETG', color='#abcdef'))
            return frame
        self.send.side_effect = edit
        self.tap()
        self.assertEqual(
            self.box.profile(self.box.external_slot)['material'], 'PETG')
        self.send.assert_called_once()
        self.assertEqual(self.applied_scans(), 0)

    def test_duplicate_cache_cannot_replace_later_manual_edit(self):
        self.tap()
        self.box.save_manual_profile(self.box.external_slot, dict(
            self.box.profile(self.box.external_slot),
            material='PETG', color='#abcdef'))
        with mock.patch.object(self.box.store, 'save') as save:
            self.tap()
            save.assert_not_called()
        self.assertEqual(
            self.box.profile(self.box.external_slot)['material'], 'PETG')
        self.assertEqual(self.applied_scans(), 1)

    def test_new_different_tag_applies_immediately(self):
        self.tap()
        self.send.reset_mock()
        self.send.return_value = build_485_frame(
            0x11, 0x02, TAP_RECORD.replace(b'#112233', b'#445566'))
        self.tap()
        self.send.assert_called_once()
        self.assertEqual(
            self.box.profile(self.box.external_slot)['color'], '#445566')
        self.assertEqual(self.applied_scans(), 2)

    def test_manual_read_can_intentionally_reapply_identical_tag(self):
        self.tap()
        slot = self.box.external_slot
        self.box.clear_profile(slot)
        self.box._invalidate_spoolman(slot)
        self.reader.cmd_RFID_READER_READ(mock.Mock())
        self.assertEqual(self.box.profile(slot)['material'], 'PLA')
        self.assertEqual(self.applied_scans(), 1)

    def test_same_tag_reappears_after_explicit_clear_and_empty_cache(self):
        self.tap()
        slot = self.box.external_slot
        self.box.clear_profile(slot)
        self.box._invalidate_spoolman(slot)
        # A stale cached record alone (even after a physical edge) does not
        # restore a deliberately cleared profile.
        self.tap()
        self.assertFalse(self.box.profile(slot)['material'])
        self.assertEqual(self.applied_scans(), 1)
        frame = self.send.return_value
        self.send.side_effect = [
            build_485_frame(0x11, 0x02, b"unknown"), frame]
        self.tap()
        self.assertEqual(self.box.profile(slot)['material'], 'PLA')
        self.assertEqual(self.applied_scans(), 2)

    def test_existing_backoff_is_not_shortened_by_duplicate_edge(self):
        self.send.return_value = None
        self.notify(self.reactor.now, 1)
        self.step()
        wake = self.reactor.timers[self.reader.timer]
        self.notify(self.reactor.now, 1)
        self.assertEqual(self.reactor.timers[self.reader.timer], wake)
        self.drain()
        self.assertEqual(self.send.call_count, 4)

    def test_transport_ready_before_klipper_waits_for_both(self):
        self.printer.send_event('serial_485:disconnect', 'test')
        self.printer.state = 'startup'
        self.notify(self.reactor.now, True)
        self.printer.send_event('serial_485:ready')
        self.drain()
        self.send.assert_not_called()
        self.printer.state = 'ready'
        self.printer.send_event('klippy:ready')
        self.drain()
        self.send.assert_not_called()
        self.complete_cfs_startup()
        self.drain()
        self.send.assert_called_once()
        self.assertFalse(self.box.profile(self.box.external_slot)["material"])

    def test_new_edge_during_inflight_coalesces_within_existing_budget(self):
        frame = self.send.return_value
        def next_edge(*args, **kwargs):
            self.notify(self.reactor.now, 1)
            self.send.side_effect = None
            return frame
        self.send.side_effect = next_edge
        self.tap()
        self.assertEqual(self.send.call_count, 2)
        self.assertEqual(
            self.box.profile(self.box.external_slot)['material'], 'PLA')

    def test_inflight_response_is_discarded_after_reconnect(self):
        original = self.box.profile(self.box.external_slot)
        frame = self.send.return_value
        def reconnect(*args, **kwargs):
            self.printer.send_event("serial_485:disconnect", "test")
            self.printer.send_event("serial_485:ready")
            self.complete_cfs_startup()
            self.notify(1.0, 0)
            self.notify(1.0, 1)
            self.send.side_effect = None
            return frame
        self.send.side_effect = reconnect
        self.notify(self.reactor.now, 1)
        self.step()
        self.send.assert_called_once()
        self.assertEqual(self.box.profile(self.box.external_slot), original)
        self.drain()
        self.assertEqual(
            self.box.profile(self.box.external_slot)["material"], "PLA")

    def test_boot_assertion_rearms_on_ready_but_release_does_not(self):
        self.printer.send_event("serial_485:disconnect", "test")
        self.notify(self.reactor.now, 1)
        self.notify(self.reactor.now, 0)
        self.printer.send_event("serial_485:ready")
        self.complete_cfs_startup()
        self.drain()
        self.send.assert_not_called()
        self.printer.send_event("serial_485:disconnect", "test")
        self.notify(self.reactor.now, 1)
        self.printer.send_event("serial_485:ready")
        self.drain()
        self.send.assert_not_called()
        self.complete_cfs_startup()
        self.drain()
        self.send.assert_called_once()

    def test_async_spoolman_save_failure_allows_later_scan(self):
        record = TAP_RECORD[:-6] + b"000042"
        self.send.return_value = build_485_frame(0x11, 0x02, record)
        spool = dict(id=42, filament=dict(material='PETG', color_hex='ABCDEF'))
        slot = self.box.external_slot
        with mock.patch('extras.box.threading.Thread') as thread, mock.patch(
                'extras.box._fetch_spoolman_spool', return_value=spool):
            self.tap()
            self.assertIsNone(self.reader.last_record)
            self.assertIsNotNone(self.reader.resolving)
            self.assertEqual(self.applied_scans(), 0)
            self.tap()  # duplicate cache while lookup still pending
            thread.assert_called_once()
            thread.call_args.kwargs['target']()
            with mock.patch.object(self.box.store, 'save',
                                   side_effect=OSError("storage full")):
                with self.assertLogs(level="WARNING"):
                    self.reactor.callbacks.pop()(self.reactor.now)
            self.assertIsNone(self.reader.resolving)
            self.assertIsNone(self.reader.last_record)
            self.assertIsNone(self.box.profile(slot)['spoolman_id'])
            self.assertEqual(self.applied_scans(), 0)
            self.tap()
            self.assertEqual(thread.call_count, 2)
            thread.call_args.kwargs['target']()
            self.reactor.callbacks.pop()(self.reactor.now)
            self.assertEqual(self.box.profile(slot)['spoolman_id'], 42)
            self.assertIsNone(self.reader.resolving)
            self.tap()
            self.assertEqual(thread.call_count, 2)
            self.assertEqual(self.applied_scans(), 1)

    def test_async_spoolman_superseded_record_not_reapplied(self):
        record = TAP_RECORD[:-6] + b"000042"
        self.send.return_value = build_485_frame(0x11, 0x02, record)
        spool = dict(id=42, filament=dict(material='PETG', color_hex='ABCDEF'))
        slot = self.box.external_slot
        for transition in ('manual edit', 'print started'):
            with self.subTest(transition=transition):
                self.reader.last_record = None
                with mock.patch('extras.box.threading.Thread') as thread, \
                        mock.patch('extras.box._fetch_spoolman_spool',
                                   return_value=spool):
                    self.tap()
                    thread.call_args.kwargs['target']()
                    if transition == 'manual edit':
                        self.box.save_manual_profile(slot, dict(
                            self.box.profile(slot), material='PLA',
                            color='#112233'))
                    else:
                        self.printer.objects['print_stats'] = SimpleNamespace(
                            state='printing', print_start_time=1.)
                        self.box.drivers_ready = True
                        self.box._startup_pending = False
                        self.printer.send_event('virtual_sdcard:before_start')
                    previous = self.box.profile(slot)
                    self.reactor.callbacks.pop()(self.reactor.now)
                    self.assertIsNone(self.reader.resolving)
                    self.assertEqual(self.reader.last_record, record.decode())
                    if transition == 'print started':
                        self.printer.objects['print_stats'].state = 'complete'
                    self.tap()
                    self.assertEqual(self.box.profile(slot), previous)
                    thread.assert_called_once()
                    self.assertEqual(self.applied_scans(), 0)

    def test_paused_async_spoolman_result_retains_active_consumption(self):
        stats = SimpleNamespace(
            state='paused', print_start_time=1., last_pause_time=2.)
        self.printer.objects['print_stats'] = stats
        watch = self.printer.objects['print_watch'] = mock.Mock(
            no_extrusion_prompt_active=False)
        watch._paused_service.return_value = 'motion'
        self.printer.objects['pause_resume'].is_paused = True
        engine = self.box.change_engine
        slot = self.box.external_slot
        engine.mapping_filename = 'test.gcode'
        engine.tool_map = {0: slot}
        engine.active_tool, engine.active_slot = 0, slot
        from dataclasses import replace
        self.box.snapshot = replace(self.box.snapshot, loaded_slot=slot)
        spool = dict(id=42, filament=dict(material='PETG', color_hex='ABCDEF'))
        callbacks = self.reactor.callbacks
        outcomes = []
        def begin():
            with mock.patch('extras.box.threading.Thread') as thread, \
                    mock.patch(
                    'extras.box._fetch_spoolman_spool', return_value=spool):
                self.box._request_spoolman_profile(slot, 42, 'X' * 40,
                    {'reserve': '42', 'mat_id': 'TEST01'},
                    on_resolved=outcomes.append)
                thread.call_args.kwargs['target']()
            return callbacks.pop()
        callback = begin()
        with mock.patch.object(self.box, 'activate_spool') as activate:
            callback(self.reactor.now)
            activate.assert_not_called()
        self.assertEqual(outcomes, ['applied'])
        self.assertEqual(self.box.profile(slot)['spoolman_id'], 42)
        self.assertEqual(engine.tool_map, {0: slot})
        callback = begin()
        stats.last_pause_time = 3.  # A resume/re-pause superseded the scan.
        callback(self.reactor.now)
        self.assertEqual(outcomes[-1], 'stale')

    def test_paused_side_scan_cannot_unlink_print_assigned_spoolman(self):
        self.box.drivers[1] = mock.Mock()
        self.printer.objects['print_stats'] = SimpleNamespace(
            state='paused', print_start_time=1., last_pause_time=2.)
        watch = self.printer.objects['print_watch'] = mock.Mock(
            no_extrusion_prompt_active=False)
        watch._paused_service.return_value = 'motion'
        self.printer.objects['pause_resume'].is_paused = True
        engine = self.box.change_engine
        engine.mapping_filename = 'test.gcode'
        engine.tool_map = {0: 0}
        engine.active_tool, engine.active_slot = 0, 0
        self.box.set_profile(0, dict(material='PLA', color='#112233',
                                     spoolman_id=42))
        slot = self.box.external_slot
        self.box.set_profile(slot, dict(material='PETG', color='#445566'))
        expected = self.box.profile(slot)
        spool = dict(id=42, filament=dict(material='PLA', color_hex='112233'))
        outcomes = []
        for mapping in ('test.gcode', None):
            with self.subTest(mapping=mapping):
                engine.mapping_filename = mapping
                with mock.patch('extras.box.threading.Thread') as thread, \
                        mock.patch(
                        'extras.box._fetch_spoolman_spool', return_value=spool):
                    self.box._request_spoolman_profile(
                        slot, 42, 'X' * 40,
                        {'reserve': '42', 'mat_id': 'TEST01'},
                        on_resolved=outcomes.append)
                    thread.call_args.kwargs['target']()
                with mock.patch.object(self.box, '_warn') as warn:
                    self.reactor.callbacks.pop()(self.reactor.now)
                    warn.assert_called_once()
                self.assertEqual(outcomes[-1], 'locked')
                self.assertEqual(self.box.profile(0)['spoolman_id'], 42)
                self.assertEqual(self.box.profile(slot), expected)
                self.assertEqual(engine.tool_map, {0: 0})
                self.assertEqual(engine.active_slot, 0)

    def test_failed_profile_save_does_not_escape_timer_or_deduplicate(self):
        slot = self.box.external_slot
        previous = self.box.profile(slot)
        with mock.patch.object(self.box.store, 'save',
                               side_effect=OSError("storage full")):
            with self.assertLogs(level="WARNING"):
                self.tap()
            self.assertEqual(self.box.profile(slot), previous)
            self.assertIsNone(self.reader.pending)
            self.assertIsNone(self.reader.last_record)
            self.send.assert_called_once()
            gcmd = mock.Mock()
            with self.assertLogs(level="WARNING"):
                self.reader.cmd_RFID_READER_READ(gcmd)
            gcmd.respond_info.assert_called_once_with(
                "Side RFID reader: profile update failed (see klippy.log)")
        self.tap()
        self.assertEqual(self.box.profile(slot)['material'], 'PLA')

    def test_print_start_cancels_pending_and_inflight(self):
        frame = self.send.return_value
        def start(*args, **kwargs):
            self.printer.send_event("pause_resume:cancel_requested")
            return frame
        self.send.side_effect = start
        self.tap()
        self.send.assert_called_once()
        self.assertFalse(self.box.profile(self.box.external_slot)['material'])

    def test_missed_assertion_drains_once_without_assignment(self):
        stats = SimpleNamespace(state="printing", print_start_time=1.)
        self.printer.objects["print_stats"] = stats
        self.notify(self.reactor.now, True)
        for _ in range(5):
            self.printer.send_event("box:poll_sample", self.box, None)
            self.drain()
        self.send.assert_not_called()
        # A physical latch cannot generate another rising edge until read.
        stats.state = "paused"
        watch = self.printer.objects["print_watch"] = mock.Mock()
        watch.no_extrusion_prompt_active = False
        watch._paused_service.return_value = "motion"
        self.printer.send_event("idle_timeout:ready", 0.)
        self.drain()
        self.send.assert_not_called()
        stats.state = "complete"
        stats.print_start_time = None
        self.printer.send_event("print_stats:complete_printing")
        stale = self.send.return_value

        def release_latch(*args, **kwargs):
            self.notify(self.reactor.now, False)
            return stale

        self.send.side_effect = release_latch
        self.drain()
        self.send.assert_called_once()
        self.assertFalse(self.box.profile(self.box.external_slot)["material"])
        for _ in range(5):
            self.printer.send_event("box:poll_sample", self.box, None)
            self.drain()
        self.send.assert_called_once()
        # The released reader can now signal a genuinely fresh, different tag.
        self.send.side_effect = None
        fresh = TAP_RECORD.replace(b"#112233", b"#221133")
        self.send.return_value = build_485_frame(0x11, 0x02, fresh)
        self.tap()
        self.assertEqual(self.send.call_count, 2)
        self.assertEqual(self.box.profile(self.box.external_slot)["color"],
                         "#221133")

    def test_released_busy_notification_needs_no_drain(self):
        stats = SimpleNamespace(state="printing", print_start_time=1.)
        self.printer.objects["print_stats"] = stats
        self.notify(self.reactor.now, True)
        self.notify(self.reactor.now, False)
        stats.state = "complete"
        self.printer.send_event("print_stats:complete_printing")
        self.drain()
        self.send.assert_not_called()

    def test_cancelled_pending_notification_rearms_as_drain(self):
        self.notify(self.reactor.now, True)
        self.printer.send_event("pause_resume:cancel_requested")
        self.drain()
        self.send.assert_not_called()
        self.printer.send_event("box:poll_sample", self.box, None)
        self.drain()
        self.send.assert_called_once()
        self.assertFalse(self.box.profile(self.box.external_slot)["material"])

    def test_failed_deferred_drain_is_bounded_and_not_restarted(self):
        stats = SimpleNamespace(state="printing", print_start_time=1.)
        self.printer.objects["print_stats"] = stats
        self.notify(self.reactor.now, True)
        stats.state = "complete"
        self.printer.send_event("print_stats:complete_printing")

        def timeout(_packet, timeout, attempts):
            self.assertEqual(attempts, 1)
            self.reactor.now += timeout
            return None

        self.send.side_effect = timeout
        start = self.reactor.now
        self.drain()
        self.assertLessEqual(self.reactor.now - start, 2.)
        self.assertGreater(self.send.call_count, 0)
        self.assertLessEqual(self.send.call_count, 4)
        count = self.send.call_count
        for _ in range(5):
            self.printer.send_event("box:poll_sample", self.box, None)
            self.drain()
        self.assertEqual(self.send.call_count, count)

    def test_manual_diagnostic_can_clear_deferred_assertion(self):
        stats = SimpleNamespace(state="printing", print_start_time=1.)
        self.printer.objects["print_stats"] = stats
        self.notify(self.reactor.now, True)
        stats.state = "complete"
        gcmd = mock.Mock()
        self.reader.cmd_RFID_READER_READ(gcmd)
        self.send.assert_called_once()
        self.assertEqual(self.box.profile(self.box.external_slot)["material"],
                         "PLA")
        self.printer.send_event("box:poll_sample", self.box, None)
        self.drain()
        self.send.assert_called_once()

    def test_fresh_edge_overtakes_inflight_drain(self):
        stats = SimpleNamespace(state="printing", print_start_time=1.)
        self.printer.objects["print_stats"] = stats
        self.notify(self.reactor.now, True)
        stats.state = "complete"
        self.printer.send_event("print_stats:complete_printing")
        old = self.send.return_value
        fresh = TAP_RECORD.replace(b"#112233", b"#221133")

        def new_edge(*args, **kwargs):
            self.notify(self.reactor.now, False)
            self.notify(self.reactor.now, True)
            self.send.side_effect = None
            self.send.return_value = build_485_frame(0x11, 0x02, fresh)
            return old

        self.send.side_effect = new_edge
        self.step()
        self.assertFalse(self.box.profile(self.box.external_slot)["material"])
        self.drain()
        self.assertEqual(self.send.call_count, 2)
        self.assertEqual(self.box.profile(self.box.external_slot)["color"],
                         "#221133")

    def test_notification_status_is_observation_not_a_bus_query(self):
        self.assertIsNone(self.reader.get_status(0.)["notification_asserted"])
        stats = SimpleNamespace(state="printing", print_start_time=1.)
        self.printer.objects["print_stats"] = stats
        self.notify(self.reactor.now, True)
        status = self.reader.get_status(0.)
        self.assertTrue(status["notification_asserted"])
        self.assertTrue(status["deferred_cache_drain"])
        self.assertFalse(status["scan_pending"])
        self.notify(self.reactor.now, False)
        status = self.reader.get_status(0.)
        self.assertFalse(status["notification_asserted"])
        self.assertFalse(status["deferred_cache_drain"])
        self.send.assert_not_called()

    def test_serial_reconnect_keeps_missed_notification(self):
        stats = SimpleNamespace(state="printing", print_start_time=1.)
        self.printer.objects["print_stats"] = stats
        self.notify(self.reactor.now, True)
        self.printer.send_event("serial_485:disconnect", "test")
        self.printer.send_event("serial_485:ready")
        self.complete_cfs_startup()
        self.drain()
        self.send.assert_not_called()
        stats.state = "complete"
        self.printer.send_event("print_stats:complete_printing")
        self.drain()
        self.send.assert_called_once()
        self.assertFalse(self.box.profile(self.box.external_slot)["material"])

    def test_startup_assertion_drains_without_assigning_previous_tag(self):
        self.printer.send_event("serial_485:disconnect", "test")
        self.printer.state = "startup"
        self.notify(self.reactor.now, True)
        self.printer.send_event("serial_485:ready")
        self.drain()
        self.send.assert_not_called()
        self.printer.state = "ready"
        self.printer.send_event("klippy:ready")
        self.drain()
        self.send.assert_not_called()
        self.complete_cfs_startup()
        self.drain()
        self.send.assert_called_once()
        self.assertFalse(self.box.profile(self.box.external_slot)["material"])
        self.assertEqual(self.applied_scans(), 0)
        self.notify(self.reactor.now, False)
        fresh = TAP_RECORD.replace(b"#112233", b"#221133")
        self.send.return_value = build_485_frame(0x11, 0x02, fresh)
        self.tap()
        self.assertEqual(self.box.profile(self.box.external_slot)["color"],
                         "#221133")

    def test_startup_barrier_all_cfs_counts_and_motor_order(self):
        for count in (0, 1, 4):
            for motor_first in (False, True):
                for ready in (False, True):
                    with self.subTest(count=count, motor_first=motor_first,
                                      motor_ready=ready):
                        self.setUp()
                        self.printer.send_event('serial_485:disconnect', 'test')
                        control = self.attach_motor_startup()
                        self.printer.state = 'startup'
                        self.notify(self.reactor.now, True)
                        self.printer.send_event('serial_485:ready')
                        self.printer.state = 'ready'
                        self.printer.send_event('klippy:ready')
                        if motor_first:
                            self.complete_motor_startup(control, ready)
                        else:
                            self.complete_cfs_startup(count)
                        self.drain()
                        self.send.assert_not_called()
                        self.assertTrue(self.reader.needs_drain)
                        if motor_first:
                            self.complete_cfs_startup(count)
                        else:
                            self.complete_motor_startup(control, ready)
                        self.drain()
                        self.send.assert_called_once()
                        self.assertFalse(self.reader.needs_drain)
                        self.assertEqual(self.applied_scans(), 0)
                        self.notify(self.reactor.now, False)
                        fresh = TAP_RECORD.replace(b"#112233", b"#221133")
                        self.send.return_value = build_485_frame(
                            0x11, 0x02, fresh)
                        self.tap()
                        self.assertEqual(self.applied_scans(), 1)

    def test_startup_error_result_is_terminal_without_cfs_units(self):
        self.printer.send_event('serial_485:disconnect', 'test')
        self.notify(self.reactor.now, True)
        self.printer.send_event('serial_485:ready')
        self.complete_cfs_startup(errors=('controller discovery failed',))
        self.drain()
        self.send.assert_called_once()
        self.assertEqual(self.applied_scans(), 0)

    def test_busy_startup_drain_waits_for_actual_worker_admission(self):
        # Reproduce the R12 latch with actual native-daemon admission,
        # not a mocked flag. An open transaction session blocks the read.
        # PTY reply data is synthetic; this exercises the real transport.
        worker = Fixture()
        self.addCleanup(worker.close)
        worker.start_background()
        worker.device.on_write = lambda wire: worker.device.rx.put(
            build_485_frame(0x11, 0x02, TAP_RECORD))
        self.printer.send_event('serial_485:disconnect', 'test')
        control = self.attach_motor_startup()
        self.notify(self.reactor.now, True)
        self.printer.send_event('serial_485:ready')
        self.reader.serial = worker.bus
        with worker.bus.request_session():
            self.complete_cfs_startup(2)
            self.complete_motor_startup(control)
            self.drain()
            self.assertEqual(worker.device.writes, [])
            self.assertTrue(self.reader.needs_drain)
            self.assertIsNone(self.reader.pending)
            self.assertEqual(self.reactor.timers[self.reader.timer],
                             self.reactor.NEVER)
        deadline = time.monotonic() + 1.
        while not worker.device.writes:
            self.printer.send_event('box:poll_sample', self.box, None)
            self.drain()
            if not worker.device.writes:
                self.assertTrue(self.reader.needs_drain)
                self.assertIsNone(self.reader.pending)
                self.assertLess(time.monotonic(), deadline)
                time.sleep(.005)
        self.assertEqual(len(worker.device.writes), 1)
        self.assertFalse(self.reader.needs_drain)
        self.assertEqual(self.applied_scans(), 0)
        self.notify(self.reactor.now, False)
        fresh = TAP_RECORD.replace(b"#112233", b"#221133")
        worker.device.on_write = lambda wire: worker.device.rx.put(
            build_485_frame(0x11, 0x02, fresh))
        self.tap()
        self.assertEqual(len(worker.device.writes), 2)
        self.assertEqual(self.applied_scans(), 1)

    def test_motor_retry_generation_invalidates_inflight_record(self):
        control = self.attach_motor_startup()
        self.complete_motor_startup(control)
        frame = self.send.return_value

        def restart(*args, **kwargs):
            control._startup_complete = False
            control._startup_generation += 1
            self.complete_motor_startup(control)
            self.send.side_effect = None
            return frame

        self.send.side_effect = restart
        self.tap()
        self.assertEqual(self.applied_scans(), 0)
        self.assertFalse(self.box.profile(self.box.external_slot)["material"])
        # The old request obtained a valid cache record, so it need not
        # be read again. It cannot apply across the motor startup epoch.
        self.printer.send_event('box:poll_sample', self.box, None)
        self.drain()
        self.send.assert_called_once()
        self.assertEqual(self.applied_scans(), 0)
        self.notify(self.reactor.now, False)
        fresh = TAP_RECORD.replace(b"#112233", b"#221133")
        self.send.return_value = build_485_frame(0x11, 0x02, fresh)
        self.tap()
        self.assertEqual(self.applied_scans(), 1)

    def test_motor_retry_invalidates_async_profile_resolution(self):
        control = self.attach_motor_startup()
        self.complete_motor_startup(control)
        record = TAP_RECORD[:-6] + b"000042"
        self.send.return_value = build_485_frame(0x11, 0x02, record)
        spool = dict(id=42, filament=dict(material='PETG', color_hex='ABCDEF'))
        slot = self.box.external_slot
        with mock.patch('extras.box.threading.Thread') as thread, \
                mock.patch('extras.box._fetch_spoolman_spool',
                           return_value=spool):
            self.tap()
            thread.call_args.kwargs['target']()
            control._startup_complete = False
            control._startup_generation += 1
            self.complete_motor_startup(control)
            self.reactor.callbacks.pop()(self.reactor.now)
        self.assertEqual(self.applied_scans(), 0)
        self.assertIsNone(self.box.profile(slot)['spoolman_id'])
        self.assertFalse(self.box.profile(slot)['material'])

    def test_print_start_and_resume_drain_only_after_cleanup(self):
        self.box.drivers_ready = True
        self.box._startup_pending = False
        stats = SimpleNamespace(state="standby", print_start_time=None)
        self.printer.objects["print_stats"] = stats
        toolhead = self.printer.objects["toolhead"]
        for transition in ("virtual_sdcard:before_start",
                           "pause_resume:resumed",
                           "virtual_sdcard:reset_file"):
            with self.subTest(transition=transition):
                if transition == "pause_resume:resumed":
                    stats.state = "paused"
                    stats.print_start_time = 1.
                    watch = self.printer.objects["print_watch"] = mock.Mock()
                    watch.no_extrusion_prompt_active = False
                    watch._paused_service.return_value = "motion"
                self.notify(self.reactor.now, True)
                self.printer.send_event(transition)
                stats.state = "printing"
                self.printer.send_event("box:poll_sample", self.box, None)
                self.drain()
                self.send.assert_not_called()
                stats.state = "cancelled"
                stats.print_start_time = None
                toolhead.check_busy.return_value = (10., 0., False)
                self.printer.send_event("print_stats:cancelled_printing")
                self.drain()
                self.send.assert_not_called()
                toolhead.check_busy.return_value = (0., 100., True)
                self.printer.send_event("idle_timeout:ready", 0.)
                self.drain()
                self.send.assert_called_once()
                self.assertFalse(
                    self.box.profile(self.box.external_slot)["material"])
                self.notify(self.reactor.now, False)
                self.send.reset_mock()
                stats.state = "standby"

    def test_manual_read_uses_registered_command(self):
        commands = self.printer.gcode.register_command.call_args_list
        command = next(call.args[1] for call in commands
                       if call.args[0] == "RFID_READER_READ")
        gcmd = mock.Mock()
        command(gcmd)
        gcmd.respond_info.assert_called_once_with(
            "Side RFID reader: tag record received")
        self.assertEqual(
            self.box.profile(self.box.external_slot)["material"], "PLA")

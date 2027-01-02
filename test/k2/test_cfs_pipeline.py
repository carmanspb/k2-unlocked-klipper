# CFS load sequencing against a synthetic controller and printhead sensor.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
from contextlib import nullcontext
from dataclasses import replace
from pathlib import Path
import struct
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
from extras import box, box_gcode, box_protocol as protocol
from extras.box_change import ChangeRequest
from extras.serial_485 import (build_485_frame, BusDeferred,
                               BusReadAmbiguous, BusReadFenced, BusReadTimeout)
from gcode import CommandError, Coord, GCodeCommand, GCodeDispatch
import test_cfs_lifecycle as lifecycle


class LoadController:
    def __init__(self):
        self.stages = []
        self.tracking_requests = []
        self.tracking_modes = []
        self.tracking = False
        self.loaded_local = 0
        self.slot_mask = 1
        self.sensor = False
        self.path_present = False
        self.unload_requests = []
        self.unload_status = 0
        self.keep_sensor_on_unload = False
        self.report_arrival = True
        self.encoder = 0.
        self.stage6_status = 0
        self.state_status = 0
        self.drop_after_unload = False
        self.bad_after_unload = False
        self.drop_state = False
        self.bad_state = False
        self.on_feed = lambda: None

    def authority_transition(self, kind):
        pass  # synthetic controller has no cross-process authority

    def authority_commit(self, kind):
        pass

    def authority_observed(self, kind):
        pass

    def cfs_global_reclaim_available(self):
        return True

    def request_session(self):
        return nullcontext(self)

    def cmd_send_data_with_response(self, request, timeout):
        address, command, payload = request[0], request[3], request[4:]
        status, response = 0, b''
        if command == protocol.CMD_TRACKING:
            self.tracking = bool(payload[0])
            self.tracking_requests.append(self.tracking)
            self.tracking_modes.append((address, payload[0], payload[1]))
        elif command == protocol.AUTO_QUERY:
            uid = self.box_ref.box_ids.get(address)
            if uid is None:
                return None
            response = bytes([1, 0]) + uid
        elif command == protocol.CMD_ENCODER:
            response = struct.pack('>f', self.encoder)
        elif command == protocol.CMD_SLOT_MASK:
            response = bytes((self.slot_mask,))
        elif command == protocol.CMD_BUFFER:
            response = b'\x01'
        elif command == protocol.CMD_BOX_STATE:
            if self.drop_state:
                return None
            if self.bad_state:
                return build_485_frame(address, command, b'',
                                       header_byte=protocol.STATUS_BAD_CRC)
            state = protocol.BOX_STATE_PRINT if self.tracking else 0
            response = bytes((32, 55, 0, state,
                              (1 << self.loaded_local
                               if self.path_present else 0), 1))
            status = self.state_status
        elif command == protocol.CMD_LOAD:
            stage = payload[1]
            self.stages.append(stage)
            if stage == 0:
                response = b'\x01'
            elif stage == 5:
                self.encoder += 100.
                self.sensor = self.report_arrival
                self.path_present = True
                self.loaded_local = payload[0].bit_length() - 1
                self.on_feed()
                response = struct.pack('>f', self.encoder)
            elif stage == 6:
                status = self.stage6_status
                self.state_status = status
        elif command == protocol.CMD_UNLOAD:
            self.unload_requests.append(payload[1])
            status = self.unload_status
            if status == 0 and payload[1] == 1:
                self.path_present = False
                self.sensor = self.keep_sensor_on_unload
                self.encoder -= 100.
                self.drop_state = self.drop_after_unload
                self.bad_state = self.bad_after_unload
        else:
            raise AssertionError('Unexpected synthetic command %02x' % command)
        return build_485_frame(address, command, response, header_byte=status)


class CFSPipelineTests(unittest.TestCase):
    def setUp(self):
        lifecycle.CFSLifecycleTests.setUp(self)
        self.controller = controller = LoadController()
        controller.box_ref = self.box
        self.box.drivers_ready = True
        self.box.serial = controller
        self.box.drivers = {1: protocol.BoxDriver(controller, 1)}
        self.box.box_ids = {1: bytes(range(1, 13))}
        self.printer.objects['print_stats'] = SimpleNamespace(
            state='standby', print_start_time=None, info_current_layer=None)
        self.printer.objects['pause_resume'].is_paused = False
        self.printer.objects['virtual_sdcard'] = SimpleNamespace(
            is_active=lambda: False, is_cmd_from_sd=lambda: False)
        self.printer.objects['filament_switch_sensor filament_sensor'] = (
            SimpleNamespace(get_status=lambda time: {
                'filament_detected': controller.sensor},
                runout_helper=SimpleNamespace(sensor_enabled=True)))
        self.box.read_live_state = lambda **kw: box.BoxSnapshot(
            data_ready=True, loaded_slot=(0 if controller.path_present else
                self.box.external_slot if controller.sensor else -1),
            filament_detected=controller.sensor, tracking=controller.tracking,
            status_code=controller.state_status)

    def run_registered(self, name, **params):
        gcode = self.printer.gcode
        gcode.error = CommandError
        handler, = [call.args[1] for call in gcode.register_command.mock_calls
                    if call.args[:1] == (name,)]
        handler(GCodeCommand(gcode, name, name, params, False))

    def test_read_error_rejects_print_start_without_internal_error(self):
        del self.box.read_live_state
        self.controller.drop_state = True
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'print.gcode'
            path.write_text('START_PRINT\nT0\n')
            sd = self.printer.objects['virtual_sdcard']
            sd.get_status = lambda now: {'file_path': str(path)}
            for name in ('CFS_READ_PRINT_SETTINGS', 'PARSE_FLUSH_VOLUMES'):
                with self.assertRaisesRegex(
                        CommandError, 'filament could not be checked'):
                    self.run_registered(name)
        with self.assertRaisesRegex(
                CommandError, 'Unable to read CFS state'):
            self.run_registered('BOX_CONFIRM_EXTERNAL')
        with mock.patch.object(self.box, 'read_live_state',
                               side_effect=AssertionError('internal bug')):
            with self.assertRaisesRegex(AssertionError, 'internal bug'):
                self.run_registered('BOX_CONFIRM_EXTERNAL')

    def test_dispatch_preserves_internal_error_shutdown(self):
        printer = self.printer
        commands = [(call.args[0], call.args[1], call.kwargs.get('desc'))
                    for call in printer.gcode.register_command.mock_calls]
        dispatch = GCodeDispatch(printer)
        for name, handler, desc in commands:
            dispatch.register_command(name, handler, desc=desc)
        dispatch._handle_ready()
        self.box.gcode = self.box.change_engine.gcode = dispatch
        printer.gcode = printer.objects['gcode'] = dispatch
        del self.box.read_live_state
        self.controller.drop_state = True
        with self.assertRaisesRegex(CommandError, 'Unable to read'):
            dispatch.run_script('BOX_CONFIRM_EXTERNAL')
        self.assertIsNone(printer.shutdown)
        with mock.patch.object(self.box, 'read_live_state',
                               side_effect=AssertionError('internal bug')):
            with self.assertRaisesRegex(AssertionError, 'internal bug'):
                dispatch.run_script('BOX_CONFIRM_EXTERNAL')
        self.assertIn('Internal error', printer.shutdown)

    def test_rfid_commands_validate_and_rollback_failed_persistence(self):
        store = self.box.store
        params = dict(CODE='TEST01', MATERIAL='PLA',
                      BRAND='Brand', NAME='Name')
        for change in ({'CODE': ' '}, {'MATERIAL': ' '}):
            with self.assertRaises(CommandError):
                self.run_registered(
                    '_BOX_RFID_MAP_SET', **{**params, **change})
        for code in ('', ' '):
            with self.assertRaises(CommandError):
                self.run_registered('_BOX_RFID_MAP_DELETE', CODE=code)
        with mock.patch.object(store, 'save', side_effect=OSError('disk full')):
            with self.assertRaisesRegex(CommandError, 'disk full'):
                self.run_registered('_BOX_RFID_MAP_SET', **params)
            self.assertIsNone(store.rfid_mapping('TEST01'))
            with self.assertRaisesRegex(CommandError, 'disk full'):
                self.run_registered('_BOX_RFID_MAP_SET', **{
                    **params, 'MATERIAL': 'NEWFAMILY', 'TARGET_TEMP': '220'})
            self.assertNotIn('NEWFAMILY', store.materials)
        self.run_registered('_BOX_RFID_MAP_SET', **params)
        saved = store.rfid_mapping('TEST01')
        with mock.patch.object(store, 'save', side_effect=OSError('disk full')):
            with self.assertRaisesRegex(CommandError, 'disk full'):
                self.run_registered('_BOX_RFID_MAP_DELETE', CODE='TEST01')
        self.assertEqual(store.rfid_mapping('TEST01'), saved)
        self.run_registered('_BOX_RFID_MAP_DELETE', CODE='TEST01')
        self.assertIsNone(store.rfid_mapping('TEST01'))

    def test_older_live_read_does_not_overwrite_new_path(self):
        del self.box.read_live_state
        self.controller.path_present = self.controller.sensor = True
        driver = self.box.drivers[1]
        query = driver.query_buffer
        observed = []

        def interleave(*args, **kwargs):
            if not observed:
                observed.append(True)
                self.controller.path_present = self.controller.sensor = False
                with self.box._operation():
                    latest = self.box.read_live_state(include_topology=False)
                self.assertEqual(latest.loaded_slot, -1)
                self.assertFalse(latest.filament_detected)
            return query(*args, **kwargs)

        with mock.patch.object(driver, 'query_buffer', interleave):
            with self.assertRaisesRegex(box.BoxError, 'state changed'):
                self.box.read_live_state(
                    include_topology=False, strict=False, retry=False)
            self.assertEqual(self.box.snapshot.loaded_slot, -1)
            self.assertFalse(self.box.snapshot.filament_detected)
            # An operation reads again instead.
            observed.clear()
            self.controller.path_present = self.controller.sensor = True
            live = self.box.read_live_state(include_topology=False)
        self.assertEqual(live.loaded_slot, -1)
        self.assertIs(self.box.snapshot, live)

    def test_disconnected_read_keeps_unknown_snapshot(self):
        del self.box.read_live_state
        self.controller.path_present = self.controller.sensor = True
        driver = self.box.drivers[1]
        query = driver.query_buffer

        def interleave(*args, **kwargs):
            self.box._invalidate_transport()
            return query(*args, **kwargs)

        with mock.patch.object(driver, 'query_buffer', interleave):
            with self.assertRaisesRegex(box.BoxError, 'state changed'):
                self.box.read_live_state(include_topology=False)
        self.assertFalse(self.box.snapshot.data_ready)
        self.assertIsNone(self.box.snapshot.loaded_slot)

    def test_superseded_enumeration_cannot_clear_new_connection(self):
        b = self.box
        ids = {1: bytes(range(1, 13))}
        result = SimpleNamespace(evidence={}, errors=[], online=ids, known=ids)
        entered = []

        def initialize(evidence):
            if not entered:
                entered.append(True)
                b._connection_generation += 1
                b._enumerate(100., b._connection_generation)
                self.assertTrue(b.drivers_ready)

        with mock.patch.object(b, '_native_startup',
                               return_value=result), mock.patch.object(
                    b, '_initialize_rfid', side_effect=initialize):
            b._enumerate(100., b._connection_generation)
        self.assertTrue(b.drivers_ready)

    def _spoolman_callback(self):
        spool = dict(id=42, filament=dict(
            material='PETG', color_hex='ABCDEF', name='Example',
            vendor=dict(name='Vendor')))
        callbacks = self.printer.reactor.callbacks
        outcomes = []
        with mock.patch('extras.box.threading.Thread') as thread, mock.patch(
                'extras.box._fetch_spoolman_spool', return_value=spool):
            self.box._request_spoolman_profile(
                0, 42, 'X' * 40,
                {'reserve': '42', 'mat_id': 'TEST01'},
                on_resolved=outcomes.append)
            thread.call_args.kwargs['target']()
        return callbacks.pop(), outcomes

    def test_spoolman_persistence_failure_reports_without_escaping(self):
        callback, outcomes = self._spoolman_callback()
        with mock.patch.object(self.box.store, 'save',
                               side_effect=OSError('disk full')):
            callback(100.)
        self.assertEqual(outcomes, ['failed'])
        self.assertIsNone(self.box.profile(0)['spoolman_id'])

    def test_spoolman_result_cannot_edit_slot_locked_after_request(self):
        self.box.set_profile(0, dict(material='PLA', color='#111111'))
        callback, outcomes = self._spoolman_callback()
        stats = self.printer.objects['print_stats']
        stats.state, stats.print_start_time = 'printing', 100.
        engine = self.box.change_engine
        engine.mapping_filename, engine.active_slot = 'print.gcode', 0
        engine.tool_map = {0: 0}
        self.assertTrue(self.box.slot_print_edit_blocker(0))
        callback(101.)
        self.assertEqual(outcomes, ['stale'])
        self.assertEqual(self.box.profile(0)['material'], 'PLA')

    def _schedule_test_finish_unload(self):
        stats = self.printer.objects['print_stats']
        stats.state, stats.filename = 'complete', 'finished.gcode'
        self.box.finish_unload_job = (stats.filename, 100.)
        self.box.store.set_setting('unload_after_print_enabled', True)
        gcode = self.printer.gcode
        gcode.error = CommandError
        gcode.get_mutex.return_value = nullcontext()
        calls, heater_commands = [], []
        self.printer.reactor.register_callback = calls.append

        def dispatch(script):
            if script == 'CFS_FINISH_PRINT_UNLOAD':
                self.box.cmd_cfs_finish_print_unload(
                    GCodeCommand(gcode, script, script, {}, False))
            else:
                heater_commands.append(script)

        gcode.run_script_from_command.side_effect = dispatch
        self.box._schedule_finish_unload()
        return calls.pop(), heater_commands

    def test_failed_automatic_unload_cools_without_callback_error(self):
        callback, heater_commands = self._schedule_test_finish_unload()
        del self.box.read_live_state
        self.controller.drop_state = True
        with self.assertLogs(level='ERROR'):
            callback(101.)
        self.assertEqual(heater_commands, ['M104 S0'])
        self.assertIsNone(self.box.finish_unload_job)
        self.assertFalse(self.box.finish_unload_ready)

    def test_finish_reset_cools_once_without_running_old_unload(self):
        callback, heater_commands = self._schedule_test_finish_unload()
        self.printer.send_event('print_stats:reset')
        stats = self.printer.objects['print_stats']
        stats.state, stats.filename = 'standby', ''
        with mock.patch.object(self.box.change_engine, 'unload') as unload:
            callback(101.)
            unload.assert_not_called()
        self.assertEqual(heater_commands, ['M104 S0'])

    def test_old_unload_callback_cannot_claim_same_filename_next_job(self):
        first, heater_commands = self._schedule_test_finish_unload()
        self.printer.send_event('print_stats:reset')
        self.assertEqual(heater_commands, ['M104 S0'])
        stats = self.printer.objects['print_stats']
        stats.state, stats.filename = 'complete', 'finished.gcode'
        self.box.finish_unload_job = (stats.filename, 200.)
        callbacks = []
        self.printer.reactor.register_callback = callbacks.append
        self.box._schedule_finish_unload()
        second, = callbacks
        with mock.patch.object(self.box.change_engine, 'unload') as unload:
            first(201.)
            unload.assert_not_called()
            self.assertEqual(heater_commands, ['M104 S0'])
            self.assertTrue(self.box.finish_unload_ready)
            second(201.)
            unload.assert_called_once()
            second(201.)
            unload.assert_called_once()
        self.assertEqual(heater_commands, ['M104 S0', 'M104 S0'])

    def test_cfs_async_pause_uses_shared_fault_pause_path(self):
        pause = self.box.pause_resume
        pause.request_fault_pause.return_value = True
        self.assertTrue(self.box.pause_print(release_extruder=True))
        pause.request_fault_pause.assert_called_once_with(
            'PAUSE SKIP_RETRACT_WIPE=1\n'
            'SET_STEPPER_ENABLE STEPPER=extruder ENABLE=0', None)
        pause.request_fault_pause.reset_mock()
        pause.cancel_request_pending = True
        self.assertFalse(self.box.pause_print(release_extruder=True))
        pause.request_fault_pause.assert_not_called()

    def test_new_job_cannot_start_while_cancel_is_pending(self):
        self.box.pause_resume.cancel_request_pending = True
        with self.assertRaisesRegex(
                CommandError, 'Wait for print cancellation'):
            self.run_registered('BOX_PRINT_START')

    def test_rejected_start_before_cancel_preserves_map_and_recovery(self):
        stats = self.printer.objects['print_stats']
        engine = self.box.change_engine
        engine.mapping_filename = 'current.gcode'
        engine.tool_map = {0: 0}
        self.box.next_print_map = ({1: 1}, 200.)
        for state in ('printing', 'paused'):
            with self.subTest(state=state):
                stats.state = state
                self.box.pause_resume.is_paused = state == 'paused'
                with self.assertRaisesRegex(CommandError, 'current print'):
                    self.run_registered('BOX_PRINT_START')
                self.assertEqual(engine.mapping_filename, 'current.gcode')
                self.assertEqual(engine.tool_map, {0: 0})
                self.assertEqual(self.box.next_print_map, ({1: 1}, 200.))

    def test_cancel_cleanup_can_unload_after_base_cancel(self):
        stats = self.printer.objects['print_stats']
        stats.state = 'cancelled'
        self.box.pause_resume.cancel_request_pending = True
        with mock.patch.object(self.box.change_engine, 'unload') as unload:
            self.run_registered('BOX_UNLOAD', CFS_ONLY='1')
            unload.assert_called_once()
        # Existing physical safety checks remain usable inside cleanup.
        self.box.check_operation_abort(self.box.fault_generation)

    def test_pending_cancel_does_not_admit_runout_recovery(self):
        self.box.pause_resume.cancel_request_pending = True
        with mock.patch.object(self.box.change_engine, 'runout') as runout:
            self.run_registered('BOX_RUNOUT_CHECK')
            runout.assert_not_called()

    def test_load_verifies_arrival_and_buffer_before_tracking(self):
        self.assertFalse(self.box.physical_load(0))
        self.assertEqual(self.controller.stages, [0, 4, 5, 6, 7])
        self.assertEqual(self.controller.tracking_requests, [False, True])
        self.assertTrue(self.box.snapshot.tracking)
        self.assertEqual(self.box.snapshot.loaded_slot, 0)

    def test_buffer_failure_prevents_tracking_and_final_nudge(self):
        self.controller.stage6_status = protocol.STATUS_BUFFER_NOT_FULL
        with self.assertRaises(box.BoxError):
            self.box.physical_load(0)
        self.assertEqual(self.controller.stages, [0, 4, 5, 6, 6])
        self.assertEqual(self.controller.tracking_requests, [False])

    def test_missing_printhead_arrival_times_out_without_tracking(self):
        self.controller.report_arrival = False
        with self.assertRaisesRegex(box.BoxError, 'timed out'):
            self.box.physical_load(0)
        self.assertEqual(self.controller.stages[-1], 6)
        self.assertNotIn(7, self.controller.stages)
        self.assertEqual(self.controller.tracking_requests, [False])

    def test_transport_loss_cancels_remaining_load_stages(self):
        self.controller.on_feed = self.box._disconnect
        with self.assertRaisesRegex(box.BoxError, 'not ready'):
            self.box.physical_load(0)
        self.assertEqual(self.controller.stages, [0, 4, 5, 6])
        self.assertFalse(self.box.drivers_ready)
        self.assertEqual(self.controller.tracking_requests, [False])

    def setup_overtravel(self):
        controller = self.controller
        controller.path_present = True
        controller.state_status = protocol.STATUS_OVERTRAVEL
        self.box.rfid_presence[1] = 1
        self.box._begin_startup()
        del self.box.read_live_state
        original = controller.cmd_send_data_with_response

        def exchange(request, timeout):
            address, command, payload = request[0], request[3], request[4:]
            if command == protocol.CMD_BOX_STATE and controller.state_status:
                return build_485_frame(
                    address, command, bytes((32, 55, 0, 4, 1, 1)),
                    header_byte=controller.state_status)
            if command == protocol.CMD_BUFFER:
                return build_485_frame(address, command, b"\x00")
            if command == protocol.CMD_TRACKING and payload[0] == 0:
                controller.state_status = 0
            return original(request, timeout)

        controller.cmd_send_data_with_response = exchange
        self.box.read_live_state(include_topology=False)
        self.assertFalse(self.box.get_status(0.)["cfs_ready"])

    def test_overtravel_admits_only_unload_and_verifies_hardware(self):
        self.setup_overtravel()
        self.assertTrue(self.box.get_status(0.)["partial_unload_available"])
        self.assertEqual(self.box.api.require_manual_operation(unload=True), 0)
        with self.assertRaisesRegex(box.APIError, "OVERTRAVEL"):
            self.box.api.require_manual_operation()
        with self.assertRaisesRegex(box.APIError, "OVERTRAVEL"):
            self.box.api.require_manual_operation(unload=True, slot=1)
        self.printer.gcode.run_script_from_command.reset_mock()
        self.run_registered("BOX_UNLOAD")
        self.assertEqual(self.controller.unload_requests, [1])
        self.assertEqual(self.controller.tracking_requests, [False])
        self.assertEqual(self.controller.stages, [])
        self.assertEqual(self.box.snapshot.loaded_slot, -1)
        self.assertFalse(self.box.snapshot.filament_detected)
        for call in self.printer.gcode.run_script_from_command.call_args_list:
            self.assertTrue(
                call.args[0].startswith("SET_FILAMENT_SENSOR"), call)
        self.assertFalse(self.box.get_status(0.)["partial_unload_available"])
        self.assertFalse(self.box.get_status(0.)["cfs_ready"])
        for _ in range(2):
            self.printer.reactor.now += box.IDLE_POLL
            self.box.read_live_state(include_topology=False)
        self.assertTrue(self.box.get_status(0.)["cfs_ready"])

    def test_overtravel_api_unload_uses_same_physical_operation(self):
        self.setup_overtravel()
        api = self.box.api
        info = api.info()
        request = dict(api_version=1, request_id=info["next_request_id"],
                       topology=info["topology"], operation="unload",
                       slot="loaded")
        self.printer.gcode.create_gcode_command.return_value = mock.Mock(
            error=CommandError)
        self.printer.reactor.callbacks.clear()
        response = api.submit(request)
        self.assertEqual(response["operation"]["state"], "accepted")
        self.assertFalse(self.box.get_status(0.)["partial_unload_available"])
        self.printer.reactor.callbacks.pop(0)(100.)
        result = api.result(dict(api_version=1,
                                 request_id=request["request_id"]))
        self.assertEqual(result["operation"]["state"], "succeeded", result)
        self.assertEqual(self.controller.unload_requests, [1])
        self.assertEqual(self.box.snapshot.loaded_slot, -1)

    def test_overtravel_rejects_unsafe_cached_path(self):
        self.setup_overtravel()
        snapshot = self.box.snapshot
        for changes in (dict(filament_detected=True),
                        dict(filament_detected=None),
                        dict(loaded_slot=None), dict(loaded_mask=3),
                        dict(slot_mask=0), dict(buffer_state=3),
                        dict(tracking=True), dict(data_ready=False),
                        dict(conflict="multiple paths")):
            with self.subTest(changes=changes):
                self.box.snapshot = replace(snapshot, **changes)
                self.assertFalse(self.box.get_status(0.)[
                    "partial_unload_available"])
                with self.assertRaisesRegex(box.APIError, "OVERTRAVEL"):
                    self.box.api.require_manual_operation(unload=True)
        self.box.snapshot = snapshot
        for state in ("printing", "paused"):
            self.printer.objects["print_stats"].state = state
            self.assertFalse(
                self.box.get_status(0.)["partial_unload_available"])
        self.assertEqual(self.controller.tracking_requests, [])
        self.assertEqual(self.controller.unload_requests, [])

    def test_overtravel_changed_sensor_never_feeds_or_heats(self):
        self.setup_overtravel()
        self.controller.sensor = True
        with self.assertRaisesRegex(CommandError, "partial path changed"):
            self.run_registered("BOX_UNLOAD")
        self.assertEqual(self.controller.unload_requests, [])
        self.assertEqual(self.controller.tracking_requests, [])
        self.assertEqual(self.controller.stages, [])

    def test_overtravel_sensor_arrives_after_clear_no_retract(self):
        self.setup_overtravel()
        original = self.controller.cmd_send_data_with_response

        def exchange(request, timeout):
            result = original(request, timeout)
            if request[3] == protocol.CMD_TRACKING:
                self.controller.sensor = True
            return result

        self.controller.cmd_send_data_with_response = exchange
        with self.assertRaisesRegex(CommandError, "partial path changed"):
            self.run_registered("BOX_UNLOAD")
        self.assertEqual(self.controller.tracking_requests, [False])
        self.assertEqual(self.controller.unload_requests, [])
        self.assertEqual(self.controller.stages, [])

    def test_overtravel_unload_ack_without_verified_empty_fails(self):
        self.setup_overtravel()
        self.controller.drop_after_unload = True
        with self.assertRaisesRegex(CommandError, "fresh CFS state"):
            self.run_registered("BOX_UNLOAD")
        self.assertEqual(self.controller.unload_requests, [1])
        self.assertFalse(self.box.snapshot.data_ready)
        self.assertIsNone(self.box.snapshot.loaded_slot)
        self.assertFalse(self.box.get_status(0.)["cfs_ready"])

    def test_overtravel_sensor_changes_during_final_status_round_trips(self):
        self.setup_overtravel()
        original = self.controller.cmd_send_data_with_response

        def exchange(request, timeout):
            result = original(request, timeout)
            if (request[3] == protocol.CMD_BUFFER
                    and self.controller.tracking_requests):
                self.controller.sensor = True
            return result

        self.controller.cmd_send_data_with_response = exchange
        with self.assertRaisesRegex(CommandError, "partial path changed"):
            self.run_registered("BOX_UNLOAD")
        self.assertEqual(self.controller.tracking_requests, [False])
        self.assertEqual(self.controller.unload_requests, [])

    def test_overtravel_stalled_retract_never_repositions(self):
        self.setup_overtravel()
        self.controller.unload_status = protocol.STATUS_UNLOAD_MOTOR_BLOCKED
        with mock.patch.object(self.box, "_stalled_motors", return_value=[]), \
                mock.patch.object(self.box, "filament_retry_motion") as retry:
            with self.assertRaises(CommandError):
                self.run_registered("BOX_UNLOAD")
            retry.assert_not_called()
        self.assertEqual(self.controller.unload_requests, [1])

    def test_unload_requires_sensor_and_path_clear_before_success(self):
        self.box.physical_load(0)
        self.box.physical_unload(allow_extruder_retract=False)
        self.assertEqual(self.controller.unload_requests, [1])
        self.assertFalse(self.controller.tracking)
        self.assertEqual(self.box.snapshot.loaded_slot, -1)
        self.assertFalse(self.box.snapshot.filament_detected)

    def test_unload_refuses_success_with_filament_still_at_printhead(self):
        self.box.physical_load(0)
        self.controller.keep_sensor_on_unload = True
        with self.assertRaisesRegex(box.BoxError, 'still detects filament'):
            self.box.physical_unload(allow_extruder_retract=False)
        self.assertEqual(self.controller.unload_requests, [1])
        self.assertTrue(self.controller.sensor)

    def test_failed_unload_does_not_report_an_empty_path(self):
        self.box.physical_load(0)
        self.controller.unload_status = protocol.STATUS_UNLOAD_NO_FILAMENT
        with self.assertRaises(box.BoxError):
            self.box.physical_unload(allow_extruder_retract=False)
        self.assertTrue(self.controller.path_present)
        self.assertEqual(self.controller.unload_requests, [1])

    def test_real_live_snapshot_verifies_tracking_and_sensor_together(self):
        self.box.physical_load(0)
        del self.box.read_live_state
        snapshot = self.box.read_live_state(include_topology=False)
        self.assertEqual(snapshot.loaded_slot, 0)
        self.assertTrue(snapshot.tracking)
        self.assertTrue(snapshot.filament_detected)
        self.assertEqual(snapshot.encoder_mm, 100.)

    def test_conflicting_hub_paths_never_become_a_loaded_slot(self):
        self.box.physical_load(0)
        del self.box.read_live_state
        self.box.drivers[2] = protocol.BoxDriver(self.controller, 2)
        self.box.box_ids[2] = bytes(range(13, 25))
        with self.assertRaisesRegex(box.BoxError, 'filament'):
            self.box.read_live_state(include_topology=False)
        self.assertIsNotNone(self.box.snapshot.conflict)
        self.assertEqual(self.box.snapshot.loaded_slot, -1)

    def test_box_runout_retains_verified_tail_ownership(self):
        self.box.physical_load(0)
        del self.box.read_live_state
        extruder = self.printer.objects['toolhead'].get_extruder()
        extruder.find_past_position.return_value = 100.
        self.controller.state_status = protocol.STATUS_RUNOUT
        snapshot = self.box.read_live_state(include_topology=False)
        self.assertTrue(self.box.runout_active)
        self.assertEqual(self.box.runout_origin, 0)
        self.assertTrue(snapshot.filament_detected)

    def test_runout_matches_consumed_source_across_refill_and_live_edits(self):
        command = self.configure_hotend()
        stats = self.printer.objects['print_stats']
        stats.state, stats.print_start_time = 'printing', 100.
        profile = dict(material='PLA', color='#111111')
        other = dict(material='ABS', color='#222222')
        self.box.set_profile(0, profile)
        self.box.set_profile(1, profile)
        self.box.set_profile(2, other)
        self.box.change_engine.change(command, 0, flush=True)
        self.assertEqual(self.box.hotend_filament()['slot'], 0)
        owner = self.box.tracking_owner
        self.assertIsNotNone(owner)

        self.box.snapshot = replace(self.box.snapshot, path_box=1,
                                    status_code=protocol.STATUS_RUNOUT,
                                    slot_mask=0b111)
        self.box.read_live_state = lambda **kw: self.box.snapshot
        self.assertEqual(self.box.runout_recovery()['target_slot'], 1)
        # The actual presence event must continue clearing a new insertion.
        self.box.rfid_presence[1] = 0b111
        self.box._reconcile_presence(1, 0b110)
        self.box._reconcile_presence(1, 0b111)
        self.assertFalse(self.box.profile(0)['material'])
        self.assertEqual(self.box.runout_recovery()['target_slot'], 1)
        self.box.set_profile(0, other)
        # Never match the new, different spool at the source to slot 2.
        self.assertEqual(self.box.runout_recovery()['target_slot'], 1)

        # A candidate insertion clears its profile, so it no longer matches.
        self.box._reconcile_presence(1, 0b101)
        self.box._reconcile_presence(1, 0b111)
        self.assertFalse(self.box.runout_recovery()['recoverable'])
        self.box.set_profile(1, other)
        self.assertFalse(self.box.runout_recovery()['recoverable'])
        self.box.set_profile(1, profile)
        self.assertEqual(self.box.runout_recovery()['target_slot'], 1)

        # Verify live candidate selection across all four CFS units, without
        # accepting an absent matching slot or inventing a source identity.
        for count in range(1, 5):
            with self.subTest(cfs_count=count):
                address = count
                if address not in self.box.drivers:
                    self.box.drivers[address] = protocol.BoxDriver(
                        self.controller, address)
                    self.box.box_ids[address] = bytes([address] * 12)
                target = (address - 1) * 4 + 1
                self.box.set_profile(target, profile)
                self.box.snapshot = replace(
                    self.box.snapshot, slot_mask=(1 << 0) | (1 << target))
                self.assertEqual(
                    self.box.runout_recovery()['target_slot'], target)
        self.box.snapshot = replace(self.box.snapshot, slot_mask=1)
        self.assertFalse(self.box.runout_recovery()['recoverable'])

        # Neither a subsequent tracking owner nor a fresh print may inherit
        # this consumed-source history, even when the slot number is reused.
        self.box.snapshot = replace(self.box.snapshot, slot_mask=0b111)
        self.box._set_tracking_owner(1, 0, renew=True)
        self.assertFalse(self.box.runout_recovery()['recoverable'])
        stats.print_start_time = 200.
        self.assertFalse(self.box.runout_recovery()['recoverable'])
        self.box._reset_runout_defer()
        self.assertIsNone(self.box._runout_print_source)

    def _automatic_replacement_after_tail(self, change_target,
                                          before_print=None):
        command = self.configure_hotend()
        stats = self.printer.objects['print_stats']
        engine = self.box.change_engine
        profile = dict(material='PLA', color='#111111', target_temp=220)
        self.controller.slot_mask = 0b11
        self.box.rfid_presence[1] = 0b11
        self.box.set_profile(0, profile)
        self.box.set_profile(1, profile)
        if before_print is not None:
            before_print()
        stats.state, stats.print_start_time = 'printing', 100.
        engine.mapping_filename = 'mapped.gcode'
        engine.tool_map = {0: 0}
        engine.change(command, 0, flush=True, logical_tool=0)
        self.assertIsNotNone(self.box._runout_print_source)
        self.controller.stages.clear()
        self.controller.slot_mask = 0b10
        self.controller.state_status = protocol.STATUS_RUNOUT
        del self.box.read_live_state
        self.assertEqual(self.box.runout_recovery()['target_slot'], 1)

        def eject(*args, **kwargs):
            # A user replaces/removes the incoming slot while old-tail
            # ejection yields. The actual load then uses the live CFS bus.
            change_target()
            self.controller.sensor = self.controller.path_present = False
            self.controller.state_status = 0
            self.box._printhead_cleared()

        with (mock.patch.object(engine, '_capture_service_origin'),
              mock.patch.object(engine, '_enter_service'),
              mock.patch.object(engine, '_runout_retract_wipe',
                                return_value=False),
              mock.patch.object(engine, '_move_to_wastebin'),
              mock.patch.object(engine, '_feed_runout_tail'),
              mock.patch.object(engine, '_eject_tail', side_effect=eject),
              mock.patch.object(engine, '_prepare_filament',
                                return_value=True),
              mock.patch.object(engine, '_finish_runout'),
              mock.patch.object(self.box, 'pause_print', return_value=True)):
            return engine.runout(command)

    def test_automatic_replacement_removed_during_tail_ejection(self):
        def remove():
            self.controller.slot_mask = 0
        self.assertFalse(self._automatic_replacement_after_tail(remove))
        self.assertEqual(self.controller.stages, [])
        self.assertEqual(self.box.change_engine.tool_map, {0: 0})

    def test_automatic_replacement_changed_during_tail_ejection(self):
        def replace_target():
            self.box.store.set_setting('rfid_insert_reading_enabled', False)
            self.box._reconcile_presence(1, 0)
            self.box._reconcile_presence(1, 0b10)
            self.box.set_profile(1, dict(material='PETG', color='#222222'))
        self.assertFalse(self._automatic_replacement_after_tail(replace_target))
        self.assertEqual(self.controller.stages, [])
        self.assertEqual(self.box.change_engine.tool_map, {0: 0})

    def test_automatic_replacement_retry_after_correcting_identity(self):
        def replace_target():
            self.box.set_profile(1, dict(material='PETG', color='#222222'))
        self.assertFalse(self._automatic_replacement_after_tail(replace_target))
        engine = self.box.change_engine
        request = engine.pending
        self.assertEqual(request.replacement_identity, ('PLA', '#111111'))
        self.assertEqual(engine.resume_recovery.target, 1)
        self.assertEqual(engine.resume_recovery.action, 'Resume to try again.')
        self.box.set_profile(1, dict(material='PLA', color='#111111'))
        self.printer.objects['print_stats'].state = 'paused'
        self.box.pause_resume.is_paused = True
        command = self.configure_hotend()
        with (mock.patch.object(engine, '_move_to_wastebin'),
              mock.patch.object(engine, '_prepare_filament', return_value=True),
              mock.patch.object(engine, '_finish_runout')):
            self.assertTrue(engine.change(command, 1, within_resume=True))
        self.assertIn(4, self.controller.stages)
        self.assertEqual(engine.tool_map, {0: 1})
        self.assertIsNone(engine.pending)

    def test_manual_load_can_still_proceed_without_rfid_metadata(self):
        driver = self.box.drivers[1]
        self.box.rfid_pending.add(0)
        driver.query_rfid_records = mock.Mock(return_value=SimpleNamespace(
            status=0, records={'A': 'busy'}, fields={}))
        self.box.physical_load(0)
        self.assertIn(4, self.controller.stages)
        self.assertNotIn(0, self.box.rfid_pending)

    def test_automatic_replacement_still_matches_after_tail_ejection(self):
        self.assertTrue(self._automatic_replacement_after_tail(lambda: None))
        self.assertIn(4, self.controller.stages)
        self.assertEqual(self.box.change_engine.tool_map, {0: 1})

    def _deferred_replacement_rfid(self, material, color, record='R' * 40,
                                   reserve='', drain=False):
        def defer():
            self.box.rfid_pending.add(1)
            if drain:
                self.box.rfid_seen_invalid.add(1)
            driver = self.box.drivers[1]
            def query(*args, **kwargs):
                # Keep the replacement read busy through live-state reads.
                # Disabling tracking in physical_load lets the very next
                # _query_box_snapshot drain finish it, before force-read.
                value = ('busy' if drain and self.controller.tracking
                         else record)
                return SimpleNamespace(status=0, records={'B': value},
                                       fields={'B': dict(
                                           mat_id='TEST01', color=color,
                                           reserve=reserve, supplier='test')})
            driver.query_rfid_records = mock.Mock(side_effect=query)
            driver.force_rfid_read = mock.Mock(return_value=SimpleNamespace(
                status=0))
        with (mock.patch.object(self.box, '_resolve_rfid', return_value=(
                'TEST01', dict(material=material, target_temp=220))),
              mock.patch.object(self.box, '_mirror_rfid_remaining')):
            return self._automatic_replacement_after_tail(defer)

    def test_automatic_replacement_changed_by_deferred_rfid(self):
        self.assertFalse(self._deferred_replacement_rfid('PETG', '222222'))
        self.box.drivers[1].force_rfid_read.assert_called_once_with(2)
        self.assertEqual(self.controller.stages, [])
        self.assertEqual(self.box.profile(1)['material'], 'PETG')
        self.assertEqual(self.box.change_engine.tool_map, {0: 0})

    def test_automatic_replacement_deferred_rfid_same_identity(self):
        self.assertTrue(self._deferred_replacement_rfid('PLA', '111111'))
        self.box.drivers[1].force_rfid_read.assert_called_once_with(2)
        self.assertIn(4, self.controller.stages)
        self.assertEqual(self.box.change_engine.tool_map, {0: 1})

    def test_automatic_replacement_deferred_rfid_unresolved(self):
        self.assertFalse(self._deferred_replacement_rfid(
            'PLA', '111111', record='busy'))
        self.box.drivers[1].force_rfid_read.assert_not_called()
        self.assertIn(1, self.box.rfid_pending)
        self.assertEqual(self.controller.stages, [])
        self.assertEqual(self.box.change_engine.tool_map, {0: 0})

    def test_automatic_replacement_deferred_spoolman_not_yet_resolved(self):
        with mock.patch('extras.box.threading.Thread') as thread:
            self.assertFalse(self._deferred_replacement_rfid(
                'PLA', '111111', reserve='00000042'))
            thread.return_value.start.assert_called_once()
        self.assertEqual(self.controller.stages, [])
        self.assertIn(1, self.box.rfid_pending)
        self.assertEqual(self.box.change_engine.tool_map, {0: 0})

    def test_automatic_replacement_same_rfid_from_state_drain(self):
        self.assertTrue(self._deferred_replacement_rfid(
            'PLA', '111111', drain=True))
        self.box.drivers[1].force_rfid_read.assert_not_called()
        self.assertIn(4, self.controller.stages)
        self.assertEqual(self.box.change_engine.tool_map, {0: 1})

    def test_automatic_replacement_changed_rfid_from_state_drain(self):
        self.assertFalse(self._deferred_replacement_rfid(
            'PETG', '222222', drain=True))
        self.box.drivers[1].force_rfid_read.assert_not_called()
        self.assertEqual(self.controller.stages, [])
        self.assertEqual(self.box.change_engine.tool_map, {0: 0})

    def test_automatic_replacement_unresolved_spoolman_from_state_drain(self):
        with mock.patch('extras.box.threading.Thread') as thread:
            self.assertFalse(self._deferred_replacement_rfid(
                'PLA', '111111', reserve='00000042', drain=True))
            thread.return_value.start.assert_called_once()
        self.box.drivers[1].force_rfid_read.assert_not_called()
        self.assertIn(1, self.box.spoolman_unresolved)
        self.assertEqual(self.controller.stages, [])
        self.assertEqual(self.box.change_engine.tool_map, {0: 0})

    def test_automatic_replacement_prior_unresolved_profile_blocks_feed(self):
        def prior_lookup():
            # The tag's pending watch may already have been cleared by a
            # previous state drain, before the caller reaches physical_load.
            self.box.spoolman_unresolved.add(1)
        self.assertFalse(self._automatic_replacement_after_tail(prior_lookup))
        self.assertEqual(self.controller.stages, [])
        self.assertEqual(self.box.change_engine.tool_map, {0: 0})

    def test_automatic_replacement_explicitly_saved_unmapped_rfid(self):
        def manual_save():
            self.box._record_unknown_rfid(
                1, 'UNKNOWN', 'UNKNOWN', 'R' * 40, {'mat_id': 'UNKNOWN'})
            self.box.save_manual_profile(
                1, dict(material='PLA', color='#111111'))
        self.assertTrue(self._automatic_replacement_after_tail(
            lambda: None, before_print=manual_save))
        self.assertNotIn(1, self.box.unknown_rfid)
        self.assertIn(4, self.controller.stages)

    def test_automatic_replacement_unmapped_rfid_not_manually_saved(self):
        def unresolved():
            self.box._record_unknown_rfid(
                1, 'UNKNOWN', 'UNKNOWN', 'R' * 40, {'mat_id': 'UNKNOWN'})
        self.assertFalse(self._automatic_replacement_after_tail(
            lambda: None, before_print=unresolved))
        self.assertEqual(self.controller.stages, [])

    def test_automatic_replacement_removed_before_feed_stage(self):
        def remove_after_stage_zero():
            exchange = self.controller.cmd_send_data_with_response
            def change(request, timeout):
                result = exchange(request, timeout)
                if (request[3] == protocol.CMD_LOAD and request[5] == 0):
                    self.controller.slot_mask = 0
                return result
            self.controller.cmd_send_data_with_response = change
        self.assertFalse(self._automatic_replacement_after_tail(
            remove_after_stage_zero))
        self.assertIn(0, self.controller.stages)
        self.assertNotIn(4, self.controller.stages)
        self.assertNotIn(5, self.controller.stages)
        self.assertEqual(self.box.change_engine.tool_map, {0: 0})

    def test_duplicate_prepared_tool_retains_runout_identity(self):
        command = self.configure_hotend()
        stats = self.printer.objects['print_stats']
        stats.state, stats.print_start_time = 'printing', 100.
        stats.info_current_layer = 1
        engine = self.box.change_engine
        profile = dict(material='PLA', color='#C12E1F', target_temp=220)
        self.box.set_profile(0, profile)
        self.box.set_profile(3, profile)
        self.controller.slot_mask = 0b1001
        self.box.rfid_presence[1] = 0b1001
        engine.mapping_filename = 'mapped.gcode'
        engine.tool_map = {1: 0, 2: 2}
        engine.change(command, 0, flush=True, logical_tool=1)
        original = self.box._runout_print_source
        self.assertEqual(original[1], self.box.tracking_owner)
        # The file repeats T1 after its normal initial preparation. This
        # really re-arms the same CFS lane and renews its tracking owner.
        engine.change(command, 0, flush=True, logical_tool=1)
        current = self.box._runout_print_source
        self.assertNotEqual(original[1], self.box.tracking_owner)
        self.assertEqual(current, (original[0], self.box.tracking_owner,
                                   original[2], original[3]))
        self.assertIn(
            mock.call('T1 (CFS unit 1, slot 1) already loaded and primed'),
            command.respond_info.call_args_list)
        # The controller returns real six-byte RS485 status and inlet mask
        # replies, including the outgoing inlet becoming empty mid-print.
        del self.box.read_live_state
        self.controller.slot_mask = 0b1000
        self.controller.state_status = protocol.STATUS_RUNOUT
        live = self.box.read_live_state()
        self.assertEqual(self.box._runout_status(
            self.box._slot_statuses(live), live)['chain'], [3])
        self.assertEqual(self.box.runout_recovery()['target_slot'], 3)
        self.box.store.set_setting('rfid_insert_reading_enabled', False)
        self.controller.slot_mask = 0b1001
        self.box.read_live_state()
        self.assertEqual(self.box._runout_profile_editable_slots(), [0])
        self.box.set_profile(0, dict(material='PETG', color='#00FF00'))
        self.assertEqual(self.box.runout_recovery()['target_slot'], 3)
        self.controller.sensor = self.controller.path_present = False
        self.box._printhead_cleared()
        self.assertEqual(self.box.runout_recovery()['target_slot'], 3)

    def test_tracking_renewal_without_prepared_identity_cannot_rebind(self):
        command = self.configure_hotend()
        stats = self.printer.objects['print_stats']
        stats.state, stats.print_start_time = 'printing', 100.
        self.box.set_profile(0, dict(material='PLA', color='#C12E1F'))
        self.box.change_engine.change(command, 0, flush=True)
        original = self.box._runout_print_source
        # A generic renewal is not the verified already-prepared T branch.
        self.box.activate_tracking(0)
        self.assertEqual(self.box._runout_print_source, original)
        self.box.activate_tracking(0, prepared_source=True)
        self.assertEqual(self.box._runout_print_source, original)
        # A different print never inherits a prior print's identity even
        # if its captured owner is otherwise the same lane.
        self.box._runout_print_source = (original[0], self.box.tracking_owner,
                                       original[2], original[3])
        previous = self.box._runout_print_source
        stats.print_start_time = 200.
        self.box.activate_tracking(0, prepared_source=True)
        self.assertEqual(self.box._runout_print_source, previous)

    def test_runout_without_matching_candidate_keeps_same_slot_resume(self):
        command = self.configure_hotend()
        stats = self.printer.objects['print_stats']
        stats.state, stats.print_start_time = 'printing', 100.
        self.box.set_profile(0, dict(material='PLA', color='#111111'))
        self.box.change_engine.change(command, 0, flush=True)
        self.box.snapshot = replace(self.box.snapshot, path_box=1,
                                    status_code=protocol.STATUS_RUNOUT,
                                    slot_mask=0)
        self.box.read_live_state = lambda **kw: self.box.snapshot
        self.box.rfid_presence[1] = 1
        self.box._reconcile_presence(1, 0)
        self.box._reconcile_presence(1, 1)
        self.box.snapshot = replace(self.box.snapshot, slot_mask=1)
        engine = self.box.change_engine
        with mock.patch.object(self.box, 'pause_print', return_value=True), \
                mock.patch.object(engine, '_feed_runout_tail'):
            self.assertFalse(engine.runout(command))
        self.assertEqual(engine.resume_recovery.target, 0)
        self.assertTrue(engine.resume_recovery.automatic)
        self.assertFalse(self.box.profile(0)['material'])

    def test_external_runout_opens_native_attendance_with_reason(self):
        for fitted in (False, True):
            with self.subTest(fitted=fitted):
                command = self.configure_hotend()
                engine = self.box.change_engine
                self.box.last_loaded_slot = self.box.external_slot
                self.box.drivers = ({1: protocol.BoxDriver(self.controller, 1)}
                                    if fitted else {})
                self.controller.sensor = False
                self.box.pause_resume.is_paused = True
                with mock.patch.object(self.box, 'pause_print',
                                       return_value=True), \
                        mock.patch.object(engine, '_feed_runout_tail') as tail:
                    engine.runout(command)
                    tail.assert_called_once_with(command)
                prompt = engine.prompt_status(False)
                self.assertEqual(prompt['kind'], 'insert')
                self.assertEqual(prompt['title'], 'Insert filament')
                self.assertTrue(prompt['detail'].startswith(
                    'Filament ran out. '))
                self.assertFalse(prompt['ready'])
                for action in (
                        'prompt_begin Insert filament',
                        'prompt_text ' + prompt['detail'],
                        'prompt_button Continue print|RESUME|primary',
                        'prompt_button Cancel print|CANCEL_PRINT|error',
                        'prompt_show'):
                    engine.gcode.respond_raw.assert_any_call(
                        '// action:' + action)
                self.assertEqual(engine.resume_recovery.target,
                                 self.box.external_slot)
                engine.clear_resume_recovery()

    def test_runout_without_online_source_blocks_without_feed(self):
        command = self.configure_hotend()
        engine = self.box.change_engine
        for slot in (-1, 0):
            with self.subTest(slot=slot):
                self.box.last_loaded_slot = slot
                self.box.box_misses[1] = 100
                self.box.pause_resume.is_paused = True
                with mock.patch.object(self.box, 'pause_print',
                                       return_value=True), \
                        mock.patch.object(
                            engine, '_feed_runout_tail') as tail, \
                        mock.patch.object(self.box, 'runout_recovery') as read:
                    self.assertFalse(engine.runout(command))
                    tail.assert_not_called()
                    read.assert_not_called()
                self.assertTrue(engine.recovery_status()['blocked'])
                self.assertIn('no online CFS',
                              engine.recovery_status()['reason'])
                self.assertIsNone(engine.filament_prompt_open)
                engine.clear_resume_recovery()

    def test_external_preparation_does_not_create_cfs_runout_identity(self):
        stats = self.printer.objects['print_stats']
        stats.state, stats.print_start_time = 'printing', 100.
        self.box.drivers = {}
        self.box.set_hotend_filament(self.box.external_slot, 220,
                                     prepared=True)
        self.assertIsNone(self.box._runout_print_source)
        self.assertFalse(self.box.runout_recovery()['recoverable'])

    def test_measured_tail_ejection_failure_blocks_incoming_cfs_feed(self):
        from extras import box_change
        cmd = self.configure_hotend()
        engine = self.box.change_engine
        self.box._startup_pending = False
        self.controller.sensor = self.controller.path_present = True
        self.box.path_owner = self.box.runout_origin = 0
        self.box.runout_active = True
        self.box._note_tail(0, ran_out_now=True)
        for length in (1500., 1530., 1540.):
            self.box._save_path_length(1, length)
        extruder = self.printer.objects["toolhead"].get_extruder()
        extruder.find_past_position.return_value = 0.
        self.box.tail_budget()
        extruder.find_past_position.return_value = 1152.
        stats = self.printer.objects["print_stats"]
        stats.state, stats.print_start_time = "printing", 1.
        sd = self.printer.objects["virtual_sdcard"]
        sd.is_active = sd.is_cmd_from_sd = lambda: True
        engine.gcode.respond_raw.reset_mock()
        with (mock.patch.object(engine, "_capture_service_origin"),
              mock.patch.object(engine, "_start_heat_home_and_wait"),
              mock.patch.object(engine, "_move_to_wastebin"),
              mock.patch.object(self.box, "flush_clean_snap") as clean,
              mock.patch.object(self.box, "pause_print") as pause,
              mock.patch.object(box_change, "service_extrude") as extrude):
            self.assertFalse(engine.change(cmd, 1, flush=True))
        self.assertEqual([call.args[2] for call in extrude.call_args_list],
                         [100.] * 30)
        self.assertEqual(clean.call_count, 30)
        self.assertTrue(self.controller.sensor)
        self.assertEqual(self.controller.stages, [])
        self.assertNotIn(True, self.controller.tracking_requests)
        self.assertIsNone(self.box.tail_slot)
        self.assertEqual(self.box.last_loaded_slot, self.box.external_slot)
        self.assertIsNotNone(engine.resume_recovery)
        self.assertIn("printhead sensor still detects",
                      engine.resume_recovery.reason)
        self.assertEqual(engine.resume_recovery.action,
                         box_change.RETRY_ACTION)
        pause.assert_called_once()
        warnings = [call.args[0] for call in
                    engine.gcode.respond_raw.call_args_list
                    if call.args[0].startswith("!! ")]
        self.assertEqual(warnings, [
            "!! " + engine.resume_recovery.reason + "."])
        self.assertIn("unload again to pull it out by hand", warnings[0])
        self.assertNotIn("Print paused", warnings[0])
        self.assertNotIn("Resume to try again", warnings[0])

        # The live CFS path is now empty, but the sensor still reads true.
        # Retry must prepare a manual pull before starting the new CFS load.
        self.controller.path_present = False
        stats.state = "paused"
        self.box.pause_resume.is_paused = True
        sd.is_active = sd.is_cmd_from_sd = lambda: False
        with (mock.patch.object(engine, "_capture_service_origin"),
              mock.patch.object(engine, "_release_external") as release):
            with self.assertRaisesRegex(RuntimeError, "Pull"):
                engine.resume_check(cmd, retry=True)
        release.assert_called_once()
        self.assertEqual(engine.prompt_status(True)["kind"], "pull")
        self.assertFalse(engine.prompt_status(True)["ready"])
        self.assertEqual(self.controller.stages, [])

    def test_automatic_runout_failure_emits_one_original_error(self):
        from extras import box_change
        cmd = self.configure_hotend()
        engine = self.box.change_engine
        stats = self.printer.objects["print_stats"]
        stats.state = "printing"
        self.box.pause_resume.is_paused = True
        self.box.runout_active = True
        self.box.runout_origin = 0
        engine.gcode.respond_raw.reset_mock()
        with (mock.patch.object(self.box, "runout_recovery", return_value={
                    "recoverable": True, "loaded_slot": 0, "target_slot": 1,
                    "replacement_identity": ("PLA", "#111111")}),
              mock.patch.object(engine, "_capture_service_origin"),
              mock.patch.object(engine, "_enter_service"),
              mock.patch.object(engine, "_runout_retract_wipe"),
              mock.patch.object(engine, "_move_to_wastebin"),
              mock.patch.object(engine, "_feed_runout_tail"),
              mock.patch.object(engine, "_execute_runout", side_effect=(
                  RuntimeError("sensor still detects"))),
              mock.patch.object(self.box, "pause_print", return_value=True)):
            self.assertFalse(engine.runout(cmd))
        self.assertEqual(engine.resume_recovery.action,
                         box_change.RETRY_ACTION)
        self.assertIsNone(engine.filament_prompt_open)
        warnings = [call.args[0] for call in
                    engine.gcode.respond_raw.call_args_list
                    if call.args[0].startswith("!! ")]
        self.assertEqual(warnings, [
            "!! " + engine.resume_recovery.reason + "."])

    def test_recovery_warning_preserves_multiline_cause_once(self):
        engine = self.box.change_engine
        engine.gcode.respond_raw.reset_mock()
        engine.block_resume("CFS communication failed\nCheck the cable",
                            target=0, automatic=True)
        engine._warn(engine.recovery_notice())
        engine.gcode.respond_raw.assert_called_once_with(
            "!! CFS communication failed Check the cable.")
        self.assertEqual(engine.recovery_instruction(),
                         "CFS communication failed\nCheck the cable. "
                         "Resume to try again.")

    def _run_empty_tail_change(self, target, *, failure=None, automatic=False):
        from extras import box_change

        cmd = self.configure_hotend()
        engine = self.box.change_engine
        self.box._startup_pending = False
        old = self.controller
        old.loaded_local = 1
        old.sensor = old.path_present = True
        old.slot_mask = 1 << target if target < 4 else 0
        controllers = {1: old}
        address, local = self.box._address_slot(target)
        if address != 1:
            incoming = controllers[address] = LoadController()
            incoming.slot_mask = 1 << local
            self.box.drivers[address] = protocol.BoxDriver(incoming, address)
            self.box.box_ids[address] = bytes([address] * 12)
        else:
            incoming = old

        def live(**kwargs):
            occupied = [(a, c) for a, c in controllers.items()
                        if c.path_present]
            if occupied:
                a, c = occupied[0]
                loaded = self.box._global_slot(a, c.loaded_local)
                return box.BoxSnapshot(
                    data_ready=True, loaded_slot=loaded,
                    filament_detected=c.sensor, tracking=c.tracking)
            return box.BoxSnapshot(data_ready=True, loaded_slot=-1,
                                   filament_detected=False, tracking=False)

        self.box.read_live_state = live
        self.printer.objects[
            "filament_switch_sensor filament_sensor"
        ].get_status = lambda time: {
            "filament_detected": any(c.sensor for c in controllers.values())}
        self.box.path_owner = self.box.runout_origin = 1
        self.box.runout_active = True
        self.box._note_tail(1, ran_out_now=True)
        for length in (1500., 1530., 1540.):
            self.box._save_path_length(1, length)
        extruder = self.printer.objects["toolhead"].get_extruder()
        extruder.find_past_position.return_value = 0.
        self.box.tail_budget()
        extruder.find_past_position.return_value = 1152.
        stats = self.printer.objects["print_stats"]
        stats.state, stats.print_start_time = "printing", 1.
        sd = self.printer.objects["virtual_sdcard"]
        sd.is_active = sd.is_cmd_from_sd = lambda: True
        cleared = []

        def extrude(*args):
            if failure == "cancel":
                raise RuntimeError("cancelled")
            if failure == "refill":
                old.slot_mask |= 2
                return
            if failure == "foreign path":
                incoming.path_present = True
                return
            if old.sensor:
                # The emulated gear releases only while its original empty
                # lane is selected. Host E motion cannot pull against IDLE.
                if old.tracking_modes[-1] == (1, 2, 0):
                    old.sensor = old.path_present = False
                    cleared.append(True)

        def new_feed():
            self.assertTrue(cleared)
            self.assertFalse(old.tracking)

        incoming.on_feed = new_feed
        exchange = old.cmd_send_data_with_response

        def unreliable(request, timeout):
            addr, command, payload = request[0], request[3], request[4:]
            before = old.tracking
            if failure == "unknown inlet" and command == protocol.CMD_SLOT_MASK:
                return None
            if (failure == "initial idle ack"
                    and command == protocol.CMD_TRACKING
                    and payload[0] == 0 and not old.tracking_modes):
                old.tracking_modes.append((addr, payload[0], payload[1]))
                return None
            if (failure == "idle ack" and command == protocol.CMD_TRACKING
                    and payload[0] == 0 and before):
                old.tracking_modes.append((addr, payload[0], payload[1]))
                return None
            result = exchange(request, timeout)
            if (failure == "arm ack" and command == protocol.CMD_TRACKING
                    and payload[0] == 2):
                return None  # Controller accepted mode; host cannot verify it.
            return result

        old.cmd_send_data_with_response = unreliable
        with (mock.patch.object(engine, "_capture_service_origin"),
              mock.patch.object(engine, "_start_heat_home_and_wait"),
              mock.patch.object(engine, "_move_to_wastebin"),
              mock.patch.object(engine, "_return_from_service"),
              mock.patch.object(engine, "repush_after_filament_prepare"),
              mock.patch.object(engine, "_prepare_filament", return_value=True),
              mock.patch.object(self.box, "flush_clean_snap"),
              mock.patch.object(self.box, "pause_print") as pause,
              mock.patch.object(box_change, "service_extrude",
                                side_effect=extrude) as motions):
            if automatic:
                request = ChangeRequest(
                    source=1, target=target, flush=True, print_context=True,
                    kind="runout", pre_box_target=220.)
                engine._execute_runout(cmd, request, live(),
                                       self.box.fault_generation)
                success = True
            else:
                success = engine.change(cmd, target, flush=False)
        return success, old, incoming, motions, pause, cleared

    def test_empty_tail_cooperates_before_same_box_tool_change(self):
        success, old, incoming, motions, pause, cleared = (
            self._run_empty_tail_change(2))
        self.assertTrue(success)
        self.assertTrue(cleared)
        self.assertEqual(old.tracking_modes[:3],
                         [(1, 0, 1), (1, 2, 0), (1, 0, 1)])
        self.assertEqual(old.tracking_modes[-1], (1, 4, 0))
        self.assertEqual(incoming.stages, [0, 4, 5, 6, 7])
        self.assertEqual(motions.call_count, 2)
        pause.assert_not_called()

    def test_empty_tail_cooperates_before_other_box_tool_change(self):
        success, old, incoming, motions, pause, cleared = (
            self._run_empty_tail_change(4))
        self.assertTrue(success)
        self.assertTrue(cleared)
        self.assertEqual(old.tracking_modes,
                         [(1, 0, 1), (1, 2, 0), (1, 0, 1)])
        self.assertEqual(incoming.tracking_modes, [(2, 0, 1), (2, 1, 0)])
        self.assertEqual(incoming.stages, [0, 4, 5, 6, 7])
        pause.assert_not_called()

    def test_auto_refill_uses_same_old_tail_cooperation(self):
        success, old, incoming, motions, pause, cleared = (
            self._run_empty_tail_change(4, automatic=True))
        self.assertTrue(success)
        self.assertTrue(cleared)
        self.assertEqual(old.tracking_modes,
                         [(1, 0, 1), (1, 2, 0), (1, 0, 1)])
        self.assertEqual(incoming.tracking_modes, [(2, 0, 1), (2, 1, 0)])
        self.assertEqual(incoming.stages, [0, 4, 5, 6, 7])
        pause.assert_not_called()

    def test_empty_tail_cancel_returns_old_box_idle_without_load(self):
        success, old, incoming, motions, pause, cleared = (
            self._run_empty_tail_change(4, failure="cancel"))
        self.assertFalse(success)
        self.assertEqual(old.tracking_modes,
                         [(1, 0, 1), (1, 2, 0), (1, 0, 1)])
        self.assertFalse(old.tracking)
        self.assertFalse(cleared)
        self.assertEqual(incoming.tracking_modes, [])
        self.assertEqual(incoming.stages, [])

    def test_refill_during_empty_tail_feed_stops_old_mode(self):
        success, old, incoming, motions, pause, cleared = (
            self._run_empty_tail_change(4, failure="refill"))
        self.assertFalse(success)
        self.assertEqual(motions.call_count, 1)
        self.assertFalse(cleared)
        self.assertEqual(old.tracking_modes,
                         [(1, 0, 1), (1, 2, 0), (1, 0, 1)])
        self.assertFalse(old.tracking)
        self.assertEqual(incoming.stages, [])

    def test_foreign_lane_during_tail_feed_stops_before_next_chunk(self):
        success, old, incoming, motions, pause, cleared = (
            self._run_empty_tail_change(4, failure="foreign path"))
        self.assertFalse(success)
        self.assertFalse(cleared)
        self.assertEqual(motions.call_count, 1)
        self.assertFalse(old.tracking)
        self.assertEqual(incoming.tracking_modes, [])
        self.assertEqual(incoming.stages, [])

    def test_empty_tail_unknown_inlet_never_arms_or_loads(self):
        success, old, incoming, motions, pause, cleared = (
            self._run_empty_tail_change(4, failure="unknown inlet"))
        self.assertFalse(success)
        self.assertTrue(all(mask == 0 for _, mask, _ in old.tracking_modes))
        motions.assert_not_called()
        self.assertEqual(incoming.tracking_modes, [])
        self.assertEqual(incoming.stages, [])

    def test_empty_tail_lost_initial_idle_ack_stops_before_motion(self):
        success, old, incoming, motions, pause, cleared = (
            self._run_empty_tail_change(4, failure="initial idle ack"))
        self.assertFalse(success)
        self.assertEqual(old.tracking_modes, [(1, 0, 1)])
        motions.assert_not_called()
        self.assertEqual(incoming.tracking_modes, [])
        self.assertEqual(incoming.stages, [])

    def test_empty_tail_lost_arm_ack_attempts_idle_without_load(self):
        success, old, incoming, motions, pause, cleared = (
            self._run_empty_tail_change(4, failure="arm ack"))
        self.assertFalse(success)
        self.assertEqual(old.tracking_modes,
                         [(1, 0, 1), (1, 2, 0), (1, 0, 1)])
        self.assertFalse(old.tracking)
        motions.assert_not_called()
        self.assertEqual(incoming.stages, [])

    def test_empty_tail_lost_idle_ack_after_sensor_clear_blocks_load(self):
        success, old, incoming, motions, pause, cleared = (
            self._run_empty_tail_change(4, failure="idle ack"))
        self.assertFalse(success)
        self.assertTrue(cleared)
        self.assertEqual(old.tracking_modes[:3],
                         [(1, 0, 1), (1, 2, 0), (1, 0, 1)])
        self.assertEqual(old.tracking_modes[-1], (1, 0, 1))
        self.assertEqual(incoming.tracking_modes, [])
        self.assertEqual(incoming.stages, [])
        self.assertIsNotNone(self.box.change_engine.resume_recovery)

    def test_missing_steady_feed_progress_pauses_and_blocks_resume(self):
        self.box.physical_load(0)
        del self.box.read_live_state
        self.printer.objects['print_stats'].state = 'printing'
        extruder = self.printer.objects['toolhead'].get_extruder()
        extruder.find_past_position.return_value = 0.
        snapshot = self.box.read_live_state(include_topology=False)
        self.assertFalse(self.box.clog_detection)
        self.box._poll_clog(99., snapshot)
        self.assertIsNone(self.box.clog_baseline)
        self.box.clog_detection = True
        self.box._poll_clog(100., snapshot)
        extruder.find_past_position.return_value = 100.
        self.box._poll_clog(101., snapshot)
        self.assertEqual(self.box.clog_event_count, 1)
        recovery = self.box.change_engine.resume_recovery
        self.assertEqual(recovery.target, 0)
        self.assertTrue(recovery.automatic)
        self.box.pause_resume.request_fault_pause.assert_called_once()
        command = mock.Mock()
        command.error = RuntimeError
        with self.assertRaises(RuntimeError):
            self.box.change_engine.resume_check(command, retry=False)

    def test_change_retries_from_its_failed_load_checkpoint(self):
        command = mock.Mock()
        command.error = RuntimeError
        engine = self.box.change_engine
        self.controller.stage6_status = protocol.STATUS_BUFFER_NOT_FULL
        with self.assertRaisesRegex(RuntimeError, 'Nozzle heater off') as err:
            engine.change(command, 0, flush=False)
        self.assertNotIn('[CFS]', str(err.exception))
        pending = engine.pending
        self.assertEqual(pending.target, 0)
        self.assertEqual(pending.last_step, 'load')
        self.controller.stage6_status = 0
        engine.change(command, 0, flush=False)
        self.assertIsNone(engine.pending)
        self.assertEqual(self.box.last_loaded_slot, 0)
        self.assertEqual(self.controller.stages, [0, 4, 5, 6, 6, 6])

    def configure_hotend(self):
        heater = SimpleNamespace(
            can_extrude=True, get_temp=lambda time: (220., 220.),
            get_status=lambda time: {'temperature': 220., 'target': 220.})
        self.printer.objects['heaters'] = SimpleNamespace(
            lookup_heater=lambda name: heater)
        self.printer.objects['extruder'] = SimpleNamespace(
            get_heater=lambda: heater)
        toolhead = self.printer.objects['toolhead']
        toolhead.get_position.return_value = [133., 378., 5., 0.]
        toolhead.get_status.return_value = {
            'homed_axes': 'xyz', 'max_velocity': 300., 'max_accel': 3000.,
            'minimum_cruise_ratio': .5, 'square_corner_velocity': 5.}
        self.box.service_zone.service_position.return_value = (
            [133., 378., 5., 0.])
        toolhead.get_status.return_value.update({
            'position': Coord([133., 378., 5., 0.]),
            'axis_maximum': Coord([350., 380., 350., 0.])})
        move = self.printer.objects['gcode_move'] = mock.Mock()
        move.saved_states = {}
        move.get_status.return_value = {
            'gcode_position': Coord([133., 378., 5., 0.]),
            'extrude_factor': 1., 'speed_factor': 1.}
        self.printer.objects['fan'] = SimpleNamespace(
            get_status=lambda time: {'speed': .2, 'rpm': 1000.},
            fan=SimpleNamespace(set_speed_from_command=mock.Mock()))
        command = mock.Mock()
        command.error = RuntimeError
        return command

    def test_manual_external_motion(self):
        command = self.configure_hotend()
        self.box.drivers.clear()
        self.box.box_ids.clear()
        self.controller.sensor = True
        engine = self.box.change_engine
        self.printer.objects['prtouch'] = SimpleNamespace(home_xy=(150., 150.))
        motion = mock.Mock()
        engine._start_heat = motion.heat
        engine._move_to_wastebin = motion.park
        engine._wait_for_heat = motion.wait
        engine._relative_extrude = motion.extrude
        engine._cutter_ready = lambda: True
        engine._cut_filament = motion.cut
        engine._wait_for_sensor = motion.sensor
        self.box.service_zone.service_move = motion.move
        self.box.nozzle_clean = motion.wipe
        engine.select_slot(command, self.box.external_slot)
        self.assertEqual([c[0] for c in motion.mock_calls[:5]],
                         ['heat', 'park', 'wait', 'sensor', 'extrude'])
        self.assertNotIn(mock.call.move(x=150., y=150.,
                                       velocity=self.box.travel_velocity),
                         motion.mock_calls)
        motion.reset_mock()
        engine.unload(command)
        self.assertEqual([c[0] for c in motion.mock_calls], [
            'heat', 'park', 'wait', 'extrude', 'cut', 'park', 'extrude',
            'extrude', 'extrude', 'sensor', 'wipe'])
        self.assertEqual(
            [call.args[1] for call in motion.extrude.call_args_list],
            [-engine.retract_length, 2., -2., -125.])
        motion.cut.assert_called_once_with(None)
        motion.move.assert_not_called()
        self.assertFalse(motion.sensor.call_args.args[1])

    def test_aborted_external_unload_does_not_prompt(self):
        command = self.configure_hotend()
        engine = self.box.change_engine
        engine._free_filament = mock.Mock()
        engine._check_abort = mock.Mock(
            side_effect=[None, RuntimeError('cancelled')])
        engine._wait_for_sensor = mock.Mock()
        with self.assertRaisesRegex(RuntimeError, 'cancelled'):
            engine._unload_external(command, self.box.fault_generation)
        engine._free_filament.assert_called_once()
        engine._wait_for_sensor.assert_not_called()

    def test_external_motion_exclusions(self):
        from extras.box_change import ChangeRequest
        command = self.configure_hotend()
        engine = self.box.change_engine
        self.controller.sensor = True
        motion = mock.Mock()
        engine._start_heat = motion.heat
        engine._move_to_wastebin = motion.park
        engine._wait_for_heat = motion.wait
        engine._relative_extrude = mock.Mock()
        engine._cutter_ready = lambda: False
        engine._wait_for_sensor = mock.Mock()
        for case in ('fitted', 'printing', 'paused', 'sd', 'recovery'):
            with self.subTest(case=case):
                if case != 'fitted':
                    self.box.drivers.clear()
                    self.box.box_ids.clear()
                self.printer.objects['print_stats'].state = (
                    'printing' if case == 'printing' else 'standby')
                self.box.pause_resume.is_paused = case == 'paused'
                sd = self.printer.objects['virtual_sdcard']
                sd.is_cmd_from_sd = lambda: case == 'sd'
                engine.resume_recovery = (
                    object() if case == 'recovery' else None)
                request = ChangeRequest(self.box.external_slot, None, True,
                                        False, manual_load=True)
                motion.reset_mock()
                engine._load_external(command, None, self.box.fault_generation,
                                      request)
                expected = (['heat', 'park', 'wait'] if case == 'fitted'
                            else ['heat', 'wait', 'park'])
                self.assertEqual([c[0] for c in motion.mock_calls], expected)
                motion.reset_mock()
                engine._unload_external(command, self.box.fault_generation)
                self.assertEqual([c[0] for c in motion.mock_calls],
                                 ['heat', 'park', 'wait', 'park'])

    def test_external_unload_cut_and_tip_follow_raw_sensor(self):
        command = self.configure_hotend()
        engine = self.box.change_engine
        motion = mock.Mock()
        engine._start_heat_home_and_wait = motion.prepare
        engine._move_to_wastebin = motion.park
        engine._relative_extrude = motion.extrude
        engine._cut_filament = motion.cut
        engine._cutter_ready = lambda: True
        self.box.retract_for_cut = motion.buffer
        self.box.physical_unload = motion.rewind
        for detected, cut, expected in (
            (False, False, []),
            (True, False, ['prepare', 'extrude', 'cut', 'park', 'extrude']),
            (True, True, ['prepare', 'extrude', 'cut', 'park',
                          'extrude', 'extrude', 'extrude']),
        ):
            with self.subTest(detected=detected, cut=cut):
                motion.reset_mock()
                self.controller.sensor = detected
                motion.cut.return_value = cut
                result = engine._free_filament(
                    command, None, self.box.fault_generation,
                    self.box.external_slot)
                self.assertEqual(result, detected)
                self.assertEqual([c[0] for c in motion.mock_calls], expected)
        motion.buffer.assert_not_called()
        motion.rewind.assert_not_called()

    def test_external_unload_uses_model_chute_without_centering(self):
        command = self.configure_hotend()
        engine = self.box.change_engine
        engine._start_heat = mock.Mock()
        engine._wait_for_heat = mock.Mock()
        engine._enter_service = mock.Mock()
        engine._relative_extrude = mock.Mock()
        engine._cutter_ready = lambda: True
        self.box._clean_motion = lambda name: nullcontext()
        zone = self.box.service_zone
        for model, x, y, approach in (
            ('Plus', 133., 378., 350.),
            ('Pro', 124., 329., 300.),
        ):
            for fitted in (True, False):
                with self.subTest(model=model, fitted=fitted):
                    self.box.drivers = (
                        {1: protocol.BoxDriver(self.controller, 1)}
                        if fitted else {})
                    self.box.wastebin_x, self.box.wastebin_y = x, y
                    self.box.wastebin_approach_y = approach
                    self.controller.sensor = True
                    position = [100., 100., 5., 0.]
                    zone.service_position.side_effect = lambda: position[:]
                    def move(**kwargs):
                        for axis, name in enumerate(('x', 'y')):
                            if name in kwargs:
                                position[axis] = kwargs[name]
                    zone.service_move.side_effect = move
                    zone.service_move.reset_mock()
                    def cut(request):
                        position[:2] = [10., 200.]
                        return True
                    engine._cut_filament = mock.Mock(side_effect=cut)
                    def sensor(*args, **kwargs):
                        self.assertEqual(position[:2], [x, y])
                        self.controller.sensor = False
                    engine._wait_for_sensor = mock.Mock(side_effect=sensor)
                    self.assertTrue(engine._unload_external(
                        command, self.box.fault_generation))
                    self.assertEqual(position[:2], [x, y])
                    self.assertEqual(zone.service_move.call_args_list, [
                        mock.call(x=self.box.wastebin_approach_x, y=approach,
                                  velocity=self.box.travel_velocity),
                        mock.call(y=y, velocity=self.box.travel_velocity),
                        mock.call(x=x, velocity=self.box.clean_velocity),
                    ] * 2)

    def test_external_unload_wait_failure_does_not_wipe(self):
        command = self.configure_hotend()
        self.controller.sensor = True
        engine = self.box.change_engine
        engine._free_filament = mock.Mock(return_value=True)
        engine._wait_for_sensor = mock.Mock(side_effect=RuntimeError(
            'sensor unavailable'))
        self.box.nozzle_clean = mock.Mock()
        with self.assertRaisesRegex(RuntimeError, 'sensor unavailable'):
            engine.unload(command)
        self.box.nozzle_clean.assert_not_called()
        self.assertIn(mock.call("SET_STEPPER_ENABLE STEPPER=extruder ENABLE=1"),
                      self.printer.gcode.run_script_from_command.mock_calls)

    def test_preflight_cancel_restores_only_previous_nozzle_setpoint(self):
        engine = self.box.change_engine
        gcode = engine.gcode
        self.printer.objects["print_stats"].state = "standby"
        engine._extruder_target = mock.Mock(return_value=0.)
        engine._open_prompt("insert", 0, start=True)
        self.assertEqual(engine.startup_service_temperature, 0.)
        engine._extruder_target.return_value = 210.
        engine.startup_service_target_applied = 210.
        gcode.run_script_from_command.reset_mock()
        engine.reset_print_recovery()
        gcode.run_script_from_command.assert_called_once_with("M104 S0")
        self.assertIsNone(engine.filament_prompt_open)
        self.assertIsNone(engine.startup_service_temperature)
        # A later target not owned by this attendance must be preserved.
        engine._open_prompt("insert", 0, start=True)
        engine.startup_service_target_applied = 220.
        engine._extruder_target.return_value = 230.
        gcode.run_script_from_command.reset_mock()
        engine.reset_print_recovery()
        gcode.run_script_from_command.assert_not_called()
        # Continue closes the preflight prompt without changing its target;
        # START_PRINT is responsible for normal preparation.
        engine._open_prompt("insert", 0, start=True)
        gcode.run_script_from_command.reset_mock()
        engine.clear_resume_recovery()
        gcode.run_script_from_command.assert_not_called()

    def test_manual_load_restores_temperature_after_attended_change(self):
        from extras.box_change import ChangeRequest
        command = self.configure_hotend()
        engine = self.box.change_engine
        self.box.drivers.clear()
        self.box.box_ids.clear()
        flow = mock.Mock()
        engine._start_heat = flow.heat
        engine._move_to_wastebin = flow.park
        engine._wait_for_heat = flow.wait
        engine._wait_for_sensor = flow.sensor
        flow.sensor.return_value = True
        self.controller.sensor = True
        engine._relative_extrude = flow.feed
        target = self.box.external_slot
        request = ChangeRequest(target, None, True, False, manual_load=True)
        temperature = engine._load_external(command, None,
                                            self.box.fault_generation, request)
        self.assertEqual([c[0] for c in flow.mock_calls],
                         ['heat', 'park', 'wait', 'sensor', 'heat', 'wait',
                          'feed'])
        self.assertEqual(flow.heat.call_args_list,
                         [mock.call(temperature), mock.call(temperature)])

    def setup_confirmed_external_load(self):
        from extras.box_change import BoxChangeEngine, ChangeRequest
        command = self.configure_hotend()
        engine = self.box.change_engine
        flow = mock.Mock()
        engine._start_heat = flow.heat
        engine._enter_service = flow.clearance
        engine.gcode.run_script_from_command = flow.gcode
        engine._move_to_wastebin = flow.park
        self.printer.objects["toolhead"].wait_moves = flow.settle
        engine._wait_for_heat = flow.wait_heat
        self.box.enable_filament_sensor = flow.enable_sensor
        self.box.filament_detected = flow.detected
        flow.detected.return_value = True
        flow.wait_sensor.side_effect = lambda *args, **kwargs: (
            BoxChangeEngine._wait_for_sensor(engine, *args, **kwargs))
        engine._wait_for_sensor = flow.wait_sensor
        engine._relative_extrude = flow.feed
        slot = self.box.external_slot
        request = ChangeRequest(slot, slot, True, True, last_step="load")
        return command, engine, flow, request

    def test_confirmed_external_retry_parks_during_reheat(self):
        command, engine, flow, request = self.setup_confirmed_external_load()
        engine._load_external(command, request.source,
                              self.box.fault_generation, request,
                              resume_attendance=True)
        self.assertEqual([c[0] for c in flow.mock_calls], [
            "heat", "clearance", "gcode", "park", "settle", "wait_heat",
            "enable_sensor", "detected", "feed"])
        flow.gcode.assert_called_once_with("HOME_IF_NEEDED AXIS=XY")
        flow.wait_sensor.assert_not_called()
        # Unconfirmed ordinary print startup keeps its existing ordering.
        flow.reset_mock()
        engine._load_external(command, request.source,
                              self.box.fault_generation, request)
        self.assertEqual([c[0] for c in flow.mock_calls], [
            "heat", "clearance", "gcode", "wait_heat", "park",
            "enable_sensor", "detected", "feed"])

    def test_confirmed_external_retry_requires_fresh_sensor_before_feed(self):
        from extras.box_change import UserStep
        for sensor in (False, None):
            with self.subTest(sensor=sensor):
                command, engine, flow, request = (
                    self.setup_confirmed_external_load())
                flow.detected.return_value = sensor
                with self.assertRaises(UserStep) as result:
                    engine._load_external(command, request.source,
                                          self.box.fault_generation, request,
                                          resume_attendance=True)
                self.assertEqual(result.exception.prompt_kind, "insert")
                self.assertEqual(request.last_step, "attendance")
                flow.detected.assert_called_once_with()
                flow.feed.assert_not_called()
                flow.wait_sensor.assert_not_called()

    def test_confirmed_external_retry_abort_before_feed(self):
        for step in ("park", "settle", "wait_heat"):
            with self.subTest(step=step):
                command, engine, flow, request = (
                    self.setup_confirmed_external_load())
                getattr(flow, step).side_effect = RuntimeError("cancelled")
                with self.assertRaisesRegex(RuntimeError, "cancelled"):
                    engine._load_external(command, request.source,
                                          self.box.fault_generation, request,
                                          resume_attendance=True)
                flow.detected.assert_not_called()
                flow.feed.assert_not_called()

    def test_only_confirmed_attendance_selects_early_repark(self):
        from extras.box_change import ChangeRequest
        command = self.configure_hotend()
        engine = self.box.change_engine
        slot = self.box.external_slot
        self.controller.sensor = True
        engine._target_ready = mock.Mock(return_value=True)
        engine._needs_external_feed = mock.Mock(return_value=True)
        engine._capture_service_origin = mock.Mock()
        live = SimpleNamespace(loaded_slot=slot, filament_detected=True)
        for within_resume, step, expected in (
                (True, "attendance", True),
                (False, "attendance", False), (True, "load", False)):
            with self.subTest(resume=within_resume, step=step):
                request = ChangeRequest(
                    slot, slot, False, True, source_tool=0, target_tool=1,
                    last_step=step)
                engine._load_external = mock.Mock(
                    side_effect=RuntimeError("reached external load"))
                with self.assertRaisesRegex(RuntimeError, "external load"):
                    engine._execute(command, request, live,
                                    self.box.fault_generation, False,
                                    within_resume=within_resume)
                self.assertEqual(engine._load_external.call_args.kwargs,
                                 {"resume_attendance": expected})
    def test_manual_load_checks_sensor_after_temperature_restore(self):
        from extras.box_change import ChangeRequest
        command = self.configure_hotend()
        engine = self.box.change_engine
        self.controller.sensor = False
        engine._start_heat_home_and_wait = mock.Mock()
        engine._move_to_wastebin = mock.Mock()
        engine._start_heat = mock.Mock()
        engine._relative_extrude = mock.Mock()
        def wait_sensor(*args, **kwargs):
            self.assertFalse(self.controller.sensor)
            engine._relative_extrude.assert_not_called()
            self.controller.sensor = True
            return engine._wait_for_sensor.call_count == 1
        engine._wait_for_sensor = mock.Mock(side_effect=wait_sensor)
        def removed(*args, **kwargs):
            self.controller.sensor = False
        engine._wait_for_heat = mock.Mock(side_effect=removed)
        request = ChangeRequest(self.box.external_slot, None, True, False,
                                manual_load=True)
        engine._load_external(command, None, self.box.fault_generation,
                              request)
        self.assertEqual(engine._wait_for_sensor.call_count, 2)
        engine._wait_for_heat.assert_called_once()
        engine._relative_extrude.assert_called_once()
        self.assertTrue(self.controller.sensor)

    def test_external_only_sensor_requires_one_feed(self):
        command = self.configure_hotend()
        self.box.drivers.clear()
        self.box.box_ids.clear()
        self.controller.sensor = True
        self.box.snapshot = self.box.read_live_state()
        engine = self.box.change_engine
        slot = self.box.external_slot
        self.assertFalse(self.box.get_status(0.)['external_primed'])
        with mock.patch.object(engine, '_load_external',
                               wraps=engine._load_external) as feed:
            engine.select_slot(command, slot)
            feed.assert_called_once()
            self.assertTrue(self.box.get_status(0.)['external_primed'])
            self.assertFalse(self.box.hotend_feed_pending(slot))
            engine.select_slot(command, slot)
            feed.assert_called_once()
            self.box._printhead_cleared()
            self.assertFalse(self.box.get_status(0.)['external_primed'])
            engine.select_slot(command, slot)
            self.assertEqual(feed.call_count, 2)

    def test_external_print_load_respects_restart_and_feed_checkpoint(self):
        from extras.box_change import ChangeRequest
        self.configure_hotend()
        self.box.drivers.clear()
        self.box.box_ids.clear()
        self.controller.sensor = True
        engine = self.box.change_engine
        live = self.box.read_live_state()
        slot = self.box.external_slot
        request = ChangeRequest(slot, slot, True, True)
        self.assertNotIn('load', engine._change_plan(request, live))
        self.box._printhead_cleared()
        self.assertIn('load', engine._change_plan(request, live))
        self.box.mark_hotend_feed_pending(slot)
        self.assertNotIn('load', engine._change_plan(request, live))

    def test_fitted_external_still_uses_existing_ready_check(self):
        command = self.configure_hotend()
        self.controller.sensor = True
        engine = self.box.change_engine
        with mock.patch.object(engine, '_load_external') as feed:
            engine.select_slot(command, self.box.external_slot)
            feed.assert_not_called()
            self.assertIsNone(self.box.get_status(0.)['external_primed'])

    def test_full_load_primes_hotend_and_clears_feed_checkpoint(self):
        command = self.configure_hotend()
        self.box.change_engine.change(command, 0, flush=True)
        self.assertIsNone(self.box.change_engine.pending)
        self.assertEqual(self.box.hotend_filament()['slot'], 0)
        self.assertFalse(self.box.hotend_feed_pending(0))
        scripts = [item.args[0] for item in
                   self.printer.gcode.run_script_from_command.call_args_list]
        self.assertIn('G1 E50.0000 F498.9', scripts)
        self.assertTrue(any(line.startswith('G1 E13.') for line in scripts))
        self.assertIn('M83\nM220 S100\nM221 S100', scripts)
        self.assertIn('M104 S0', scripts)

    def test_print_change_publishes_slicer_flush_length_during_moves(self):
        from extras.box_change import FILAMENT_AREA
        from extras.display_status import DisplayStatus
        from test_thermal_supervision import config_for

        command = self.configure_hotend()
        display = DisplayStatus(config_for(self.printer, "display_status"))
        self.printer.objects["display_status"] = display
        self.printer.objects["print_stats"].state = "printing"
        sd = self.printer.objects["virtual_sdcard"]
        sd.is_cmd_from_sd = lambda: True
        sd.get_status = lambda now: {"progress": 0.5}
        engine = self.box.change_engine
        engine.flush_multiplier = 1.
        seen = []
        original_purge = engine._purge_moves

        def observe(distance, *args, **kwargs):
            seen.append((distance, display.get_status(0.)["message"]))
            return original_purge(distance, *args, **kwargs)

        with mock.patch.object(engine, "_purge_moves", side_effect=observe):
            success = engine.change(command, 0, flush=True,
                                    chute_flush_volume=42.5 * FILAMENT_AREA)
        self.assertTrue(success, engine.pending and engine.pending.last_error)
        self.assertIn((42.5, "Flushing 42.5 mm of filament"), seen)
        self.assertIsNone(display.get_status(0.)["message"])

    def configure_cutter(self):
        self.box.cut_x = -7.
        self.box.cut_sensor_state = True
        self.box.service_zone.widened_x_min.side_effect = (
            lambda x: nullcontext())
        self.printer.objects['gcode_move'] = mock.Mock()
        toolhead = self.printer.objects['toolhead']
        toolhead.get_position.return_value = [10., 200., 5., 0.]
        toolhead.get_status.return_value = {
            'homed_axes': 'xyz', 'max_velocity': 300., 'max_accel': 3000.,
            'minimum_cruise_ratio': .5, 'square_corner_velocity': 5.}
        self.printer.objects['extruder'] = SimpleNamespace(
            get_heater=lambda: SimpleNamespace(
                get_status=lambda time: {'temperature': 20.}))
        return toolhead

    def test_standby_cut_stops_before_motion_on_clearance_error(self):
        self.configure_cutter()
        sequence = self.printer.objects['k2_homing_sequence'] = mock.Mock()
        sequence.ensure_service_clearance.side_effect = RuntimeError("bottom")
        with self.assertRaisesRegex(RuntimeError, "bottom"):
            self.box.cut_filament(force=True)
        self.box.service_zone.service_move.assert_not_called()

    def test_standby_service_skips_relative_hop_after_clearance(self):
        sequence = self.printer.objects['k2_homing_sequence'] = mock.Mock()
        request = SimpleNamespace(print_context=False, service_z=None)
        self.box.change_engine._enter_service(request)
        sequence.ensure_service_clearance.assert_called_once_with()
        self.assertIsNone(request.service_z)

    def test_cut_uses_service_corridor_and_requires_standby_return(self):
        self.configure_cutter()
        self.box.cut_filament(force=True)
        zone = self.box.service_zone
        self.assertEqual(zone.service_move.call_args_list, [
            mock.call(x=10., y=200., velocity=self.box.travel_velocity),
            mock.call(x=-7., velocity=self.box.cut_velocity),
            mock.call(x=10., velocity=self.box.travel_velocity)])
        zone.widened_x_min.assert_called_once_with(-12.)

    def test_stuck_cutter_blocks_completion_after_bounded_retries(self):
        self.configure_cutter()

        def move(**kwargs):
            if kwargs.get('x') == self.box.cut_x:
                self.box.cut_sensor_state = False

        zone = self.box.service_zone
        zone.service_move.side_effect = move
        with self.assertRaisesRegex(box.BoxError, 'Cutter did not return'):
            self.box.cut_filament(force=True)
        strokes = [call for call in zone.service_move.call_args_list
                   if call.kwargs.get('x') == -7.]
        self.assertEqual(len(strokes), 3)

    def test_cut_z_restore_failure_does_not_report_success(self):
        toolhead = self.configure_cutter()
        toolhead.get_position.return_value = [10., 200., 1., 0.]
        self.printer.objects['gcode_move'].get_status.return_value = {
            'gcode_position': [10., 200., 1., 0.]}

        def command(text):
            if text.startswith('G0 Z1.'):
                raise RuntimeError('Z return failed')

        self.printer.gcode.run_script_from_command.side_effect = command
        with self.assertRaisesRegex(RuntimeError, 'Z return failed'):
            self.box.cut_filament(force=True)

    def test_unload_ack_without_fresh_state_cannot_verify_empty_path(self):
        self.box.physical_load(0)
        del self.box.read_live_state
        self.controller.drop_after_unload = True
        with self.assertRaisesRegex(box.BoxError, 'fresh CFS state'):
            self.box.physical_unload(allow_extruder_retract=False)
        self.assertEqual(self.box.box_replies, {})
        self.assertFalse(self.box.snapshot.data_ready)
        self.assertIsNone(self.box.snapshot.loaded_slot)

    def test_wire_error_state_cannot_verify_unload(self):
        self.box.physical_load(0)
        del self.box.read_live_state
        self.controller.bad_after_unload = True
        with self.assertRaisesRegex(box.BoxError, 'fresh CFS state'):
            self.box.physical_unload(allow_extruder_retract=False)
        self.assertFalse(self.box.snapshot.data_ready)
        self.assertIsNone(self.box.snapshot.loaded_slot)

    def test_unknown_printhead_sensor_blocks_load_before_stage_commands(self):
        del self.box.read_live_state
        sensor = self.printer.objects['filament_switch_sensor filament_sensor']
        sensor.get_status = mock.Mock(side_effect=RuntimeError('unavailable'))
        with self.assertRaisesRegex(box.BoxError, 'verify printhead sensor'):
            self.box.physical_load(0)
        self.assertEqual(self.controller.stages, [])
        self.assertEqual(self.controller.tracking_requests, [])
        self.assertFalse(self.box.snapshot.data_ready)

    def test_pre_tx_defer_is_not_a_miss_or_recovered_state(self):
        b=self.box
        del b.read_live_state
        self.controller.sensor=self.controller.path_present=True
        self.controller.tracking=True
        b.read_live_state(include_topology=False)
        self.assertEqual(b.path_owner,0)
        b.box_misses[1]=1
        b.pause_print=mock.Mock()
        self.printer.objects['print_stats'].state='printing'
        with mock.patch.object(b,'_query_box_snapshot',
                               side_effect=BusDeferred("busy")):
            snap=b.read_live_state(
                include_topology=False,strict=False,retry=False)
        self.assertFalse(snap.data_ready)
        self.assertIsNone(snap.loaded_slot)
        self.assertEqual(b.path_owner,0)
        self.assertEqual(b.box_misses[1],1)
        self.assertTrue(b._box_online(1))
        status=b._boxes_status()[0]
        self.assertTrue(status['online'])
        self.assertIsNone(status['state_code'])
        b._watch_loaded_box_offline(snap)
        b.pause_print.assert_not_called()

    def test_sustained_defer_pauses_only_after_active_freshness_budget(self):
        b=self.box
        del b.read_live_state
        self.controller.sensor=self.controller.path_present=True
        self.controller.tracking=True
        b.pause_print=mock.Mock()
        self.printer.objects['print_stats'].state='printing'
        clock=100.
        with mock.patch.object(b.reactor,'monotonic',side_effect=lambda:clock):
            b.read_live_state(include_topology=False)
            budget=box.ACTIVE_POLL * box.OFFLINE_POLLS
            with mock.patch.object(b,'_query_box_snapshot',
                                   side_effect=BusDeferred("busy")):
                for elapsed in (0.5, budget-0.01):
                    clock=100.+elapsed
                    snap=b.read_live_state(
                        include_topology=False,strict=False,retry=False)
                    b._watch_loaded_box_offline(snap)
                    b.pause_print.assert_not_called()
                for elapsed in (budget, budget+1):
                    clock=100.+elapsed
                    snap=b.read_live_state(
                        include_topology=False,strict=False,retry=False)
                    b._watch_loaded_box_offline(snap)
            # Event-only communication does not make the path current or
            # end the outstanding protective-pause episode.
            with mock.patch.object(b,'_query_box_snapshot',
                                   return_value=box._DRAINING):
                b.read_live_state(
                    include_topology=False,strict=False,retry=False)
            self.assertIn(1,b.offline_handled)
            self.assertEqual(b.box_misses[1],0)
            self.assertEqual(b.path_owner,0)
            self.assertFalse(snap.data_ready)
            self.assertIsNone(snap.loaded_slot)
            b.pause_print.assert_called_once()
            recovery=b.change_engine.resume_recovery
            self.assertIn("Required CFS path unverified",recovery.reason)
            b.read_live_state(include_topology=False)
            self.assertNotIn(1,b._state_defer_since)
            self.assertIs(b.change_engine.resume_recovery,recovery)

    def test_owned_path_operation_suspends_normal_poll_freshness(self):
        b=self.box
        del b.read_live_state
        self.controller.sensor=self.controller.path_present=True
        self.controller.tracking=True
        b.pause_print=mock.Mock()
        self.printer.objects['print_stats'].state='printing'
        clock=100.
        budget=box.ACTIVE_POLL * box.OFFLINE_POLLS
        with mock.patch.object(b.reactor,'monotonic',side_effect=lambda:clock):
            b.read_live_state(include_topology=False)
            with b._operation():
                clock=130.
                with mock.patch.object(b,'_query_box_snapshot') as query:
                    b._poll(clock)
                query.assert_not_called()
                b._watch_loaded_box_offline(b.snapshot)
                b.pause_print.assert_not_called()
            with mock.patch.object(b,'_query_box_snapshot',
                                   side_effect=BusDeferred("busy")):
                clock=130.5
                snap=b.read_live_state(
                    include_topology=False,strict=False,retry=False)
                b._watch_loaded_box_offline(snap)
                b.pause_print.assert_not_called()
                self.assertTrue(b._required_poll_owed())
                clock=130.+budget
                snap=b.read_live_state(
                    include_topology=False,strict=False,retry=False)
                b._watch_loaded_box_offline(snap)
        b.pause_print.assert_called_once()
        self.assertEqual(b.box_misses[1],0)
        self.assertEqual(b.path_owner,0)

    def test_unrelated_sustained_defer_never_pauses_verified_source(self):
        b=self.box
        del b.read_live_state
        self.controller.sensor=self.controller.path_present=True
        self.controller.tracking=True
        b.drivers[2]=protocol.BoxDriver(self.controller,2)
        b.box_ids[2]=b"b"*12
        original=b._query_box_snapshot
        def query(address,driver,topology):
            if address==2:
                raise BusDeferred("optional")
            return original(address,driver,topology)
        b.pause_print=mock.Mock()
        self.printer.objects['print_stats'].state='printing'
        clock=100.
        with mock.patch.object(b.reactor,'monotonic',side_effect=lambda:clock):
            with mock.patch.object(b,'_query_box_snapshot',side_effect=query):
                for elapsed in (0.5, 30):
                    clock=100.+elapsed
                    snap=b.read_live_state(
                        include_topology=False,strict=False,retry=False)
                    b._watch_loaded_box_offline(snap)
        self.assertEqual(b.path_owner,0)
        self.assertTrue(snap.tracking)
        self.assertIsNone(b._boxes_status()[1]['state_code'])
        self.assertEqual(b.box_misses.get(2,0),0)
        b.pause_print.assert_not_called()

    def test_actual_ambiguity_then_fenced_required_source_pauses_once(self):
        b=self.box
        del b.read_live_state
        self.controller.sensor=self.controller.path_present=True
        self.controller.tracking=True
        b.read_live_state(include_topology=False)
        b.pause_print=mock.Mock()
        self.printer.objects['print_stats'].state='printing'
        with mock.patch.object(b,'_query_box_snapshot',side_effect=[
                BusReadAmbiguous("transmitted uncertain"),
                BusReadFenced("no tx")]):
            first=b.read_live_state(
                include_topology=False,strict=False,retry=False)
            b._watch_loaded_box_offline(first)
            second=b.read_live_state(
                include_topology=False,strict=False,retry=False)
            b._watch_loaded_box_offline(second)
        self.assertEqual(b.box_misses[1],1)
        self.assertFalse(b._box_online(1))
        self.assertEqual(b.path_owner,0)
        self.assertIsNone(second.loaded_slot)
        self.assertFalse(second.data_ready)
        b.pause_print.assert_called_once()
        self.assertIn("Required CFS path unverified",
                      b.change_engine.resume_recovery.reason)

    def test_unrelated_fenced_unit_degrades_without_pausing_feeder(self):
        b=self.box
        del b.read_live_state
        self.controller.sensor=self.controller.path_present=True
        self.controller.tracking=True
        b.read_live_state(include_topology=False)
        b.drivers[2]=protocol.BoxDriver(self.controller,2)
        b.box_ids[2]=b"b"*12
        original=b._query_box_snapshot
        def query(address,driver,topology):
            if address==2:
                raise BusReadFenced("optional unit no tx")
            return original(address,driver,topology)
        b.pause_print=mock.Mock()
        self.printer.objects['print_stats'].state='printing'
        with mock.patch.object(b,'_query_box_snapshot',side_effect=query):
            snap=b.read_live_state(
                include_topology=False,strict=False,retry=False)
        self.assertFalse(snap.data_ready)
        self.assertEqual(b.path_owner,0)
        self.assertTrue(snap.tracking)
        self.assertTrue(b._box_online(1))
        self.assertFalse(b._box_online(2))
        self.assertEqual(b.box_misses.get(2,0),0)
        b._watch_loaded_box_offline(snap)
        b.pause_print.assert_not_called()

    def test_first_admitted_timeout_retains_active_source_even_if_other_lane(
            self):
        b=self.box
        del b.read_live_state
        self.controller.sensor=self.controller.path_present=True
        self.controller.tracking=True
        b.read_live_state(include_topology=False)
        old=b.tracking_owner
        b.drivers[2]=protocol.BoxDriver(self.controller,2)
        b.box_ids[2]=b"b"*12
        original=b._query_box_snapshot
        def query(address,driver,topology):
            if address==1:
                raise BusReadTimeout("admitted state timed out")
            return original(address,driver,topology)
        b.pause_print=mock.Mock()
        self.printer.objects['print_stats'].state='printing'
        with mock.patch.object(b,'_query_box_snapshot',side_effect=query):
            snap=b.read_live_state(
                include_topology=False,strict=False,retry=False)
        self.assertEqual(b.path_owner,0)
        self.assertEqual(b.tracking_owner,old)
        self.assertEqual(b.box_misses[1],1)
        self.assertFalse(snap.data_ready)
        self.assertIsNone(snap.loaded_slot)
        b._watch_loaded_box_offline(snap)
        b.pause_print.assert_called_once()

    def test_unknown_retained_owner_is_not_rebound_to_other_box(self):
        b=self.box
        del b.read_live_state
        self.controller.sensor=self.controller.path_present=True
        self.controller.tracking=True
        b.read_live_state(include_topology=False)
        old=b.tracking_owner
        b.drivers[2]=protocol.BoxDriver(self.controller,2)
        b.box_ids[2]=b"b"*12
        original=b._query_box_snapshot
        def query(address,driver,topology):
            if address==1:
                raise BusReadFenced("required owner")
            return original(address,driver,topology)
        with mock.patch.object(b,'_query_box_snapshot',side_effect=query):
            snap=b.read_live_state(
                include_topology=False,strict=False,retry=False)
        self.assertEqual(b.path_owner,0)
        self.assertEqual(b.tracking_owner,old)
        self.assertIsNone(snap.loaded_slot)
        with mock.patch.object(b,'_release_box') as release:
            b._release_unused_boxes()
        release.assert_not_called()

    def test_fence_not_cleared_by_event_only_reply(self):
        b=self.box
        del b.read_live_state
        b._state_fenced.add(1)
        with mock.patch.object(b,'_query_box_snapshot',
                               return_value=box._DRAINING):
            b.read_live_state(include_topology=False,strict=False,retry=False)
        self.assertFalse(b._box_online(1))
        b.read_live_state(include_topology=False,strict=False,retry=False)
        self.assertTrue(b._box_online(1))

    def test_presence_fence_blocks_stale_rfid_application(self):
        b=self.box
        driver=mock.Mock()
        b.drivers[1]=driver
        b.rfid_presence[1]=1
        b.rfid_pending.add(0)
        b.rfid_identified.add(0)
        b.set_profile(0,dict(material='PLA',color='#112233'))
        driver.query_slot_mask.side_effect=BusReadFenced("presence")
        with self.assertRaises(BusReadFenced):
            b._query_presence(1,driver)
        self.assertNotIn(1,b.rfid_presence)
        self.assertNotIn(0,b.rfid_identified)
        self.assertIn(0,b.rfid_pending)
        b._watch_pending_rfid(1,driver)
        b._finish_pending_rfid(1,SimpleNamespace(box_state=0))
        b._handle_slot_events(1,(1,0,0,0))
        driver.query_rfid_records.assert_not_called()
        self.assertEqual(b.profile(0)['color'],'#112233')

    def test_admitted_presence_timeout_cannot_apply_stale_pending_metadata(
            self):
        b=self.box
        driver=mock.Mock()
        b.drivers[1]=driver
        b.rfid_presence[1]=1
        b.rfid_pending.add(0)
        b.rfid_identified.add(0)
        b.set_profile(0,dict(material='PLA',color='#112233'))
        key=b._runtime_slot_key(0)
        b.spoolman_tokens[key]=10
        driver.query_slot_mask.side_effect=BusReadTimeout("presence")
        with self.assertRaises(BusReadTimeout):
            b._query_presence(1,driver)
        self.assertEqual(b.spoolman_tokens[key],11)
        self.assertNotIn(1,b.rfid_presence)
        self.assertNotIn(0,b.rfid_identified)
        b._watch_pending_rfid(1,driver)
        b._mirror_rfid_remaining(1,driver,1)
        driver.query_rfid_records.assert_not_called()
        self.assertEqual(b.profile(0)['color'],'#112233')

    def test_admitted_cache_timeout_invalidates_live_tokens_and_no_repeat(self):
        b=self.box
        driver=mock.Mock()
        b.drivers[1]=driver
        b.rfid_presence[1]=1
        b.rfid_pending.add(0)
        b.rfid_identified.add(0)
        b.rfid_percent[0]=50
        b.set_profile(0,dict(material='PLA',color='#112233'))
        key=b._runtime_slot_key(0)
        b.spoolman_tokens[key]=10
        driver.query_rfid_records.side_effect=BusReadTimeout("records")
        b._mirror_rfid_remaining(1,driver,1)
        self.assertIn(1,b._rfid_cache_fenced)
        self.assertEqual(b.spoolman_tokens[key],11)
        self.assertNotIn(0,b.rfid_percent)
        self.assertNotIn(0,b.rfid_identified)
        b._watch_pending_rfid(1,driver)
        b._finish_pending_rfid(1,SimpleNamespace(box_state=0))
        b._mirror_rfid_remaining(1,driver,1)
        driver.query_rfid_records.assert_called_once()
        driver.query_rfid_remaining.assert_not_called()
        self.assertIn(0,b.rfid_pending)
        self.assertEqual(b.profile(0)['color'],'#112233')

    def test_admitted_remaining_timeout_fences_only_percentage(self):
        b=self.box
        driver=mock.Mock()
        b.drivers[1]=driver
        b.rfid_presence[1]=1
        b.rfid_identified.add(0)
        b.rfid_percent[0]=50
        b.set_profile(0,dict(material='PLA',color='#112233'))
        name=protocol.RFID_SLOT_NAMES[0]
        driver.query_rfid_records.return_value=SimpleNamespace(
            status=protocol.STATUS_OK,records={name:'R'*40})
        driver.query_rfid_remaining.side_effect=BusReadTimeout("remaining")
        b._mirror_rfid_remaining(1,driver,1)
        self.assertIn(1,b._rfid_remaining_fenced)
        self.assertNotIn(1,b._rfid_cache_fenced)
        self.assertIn(0,b.rfid_identified)
        self.assertNotIn(0,b.rfid_percent)
        b._mirror_rfid_remaining(1,driver,1)
        driver.query_rfid_remaining.assert_called_once()
        self.assertEqual(b.profile(0)['color'],'#112233')

    def test_offline_loaded_box_uses_retained_owner(self):
        self.box.path_owner = 0
        self.box._box_online = lambda address: False
        self.box.pause_print = mock.Mock()
        self.printer.objects['print_stats'].state = 'printing'
        self.box._watch_loaded_box_offline(box.BoxSnapshot(loaded_slot=None))
        self.box.pause_print.assert_called_once()
        self.assertIsNotNone(self.box.change_engine.resume_recovery)
        self.box._watch_loaded_box_offline(box.BoxSnapshot(loaded_slot=None))
        self.box.pause_print.assert_called_once()

    def test_loaded_unload_parks_before_wait_and_shapes_after_cut(self):
        from extras.box_change import ChangeRequest

        engine = self.box.change_engine
        request = ChangeRequest(target=None, source=0, flush=False,
                                print_context=False)
        live = box.BoxSnapshot(loaded_slot=0, filament_detected=True)
        motion = mock.Mock()
        engine._remember_hotend_filament = mock.Mock()
        engine._clear_active_spool = mock.Mock()
        engine._purge_temperature = mock.Mock(return_value=220)
        engine._enter_service = mock.Mock()
        engine._start_heat = motion.heat
        engine._wait_for_heat = motion.wait
        engine._move_to_wastebin = motion.park
        engine._cutter_ready = lambda: True
        engine._cut_filament = motion.cut
        engine._relative_extrude = motion.extrude
        self.box.tail_loaded = lambda snapshot: False
        self.box.filament_detected = lambda: True
        self.box.retract_for_cut = motion.retract
        self.box.physical_unload = motion.rewind
        generation = self.box.fault_generation

        engine._unload_physical(None, request, live, generation)

        self.assertEqual([call[0] for call in motion.mock_calls], [
            'heat', 'park', 'wait', 'retract', 'cut', 'park',
            'extrude', 'extrude', 'rewind',
        ])
        self.assertEqual(
            [call.args[1] for call in motion.extrude.call_args_list],
            [2.0, -2.0],
        )

    def test_print_cut_parks_only_when_needed(self):
        from extras.box_change import ChangeRequest

        engine = self.box.change_engine
        live = box.BoxSnapshot(loaded_slot=0, filament_detected=True)
        engine._capture_service_origin = mock.Mock()
        engine._remember_hotend_filament = mock.Mock()
        engine._purge_temperature = lambda source, target, request=None: 220
        engine._cutter_ready = lambda: True
        self.box.tail_loaded = lambda snapshot: False
        self.box.filament_detected = lambda: True
        heater = mock.Mock()
        self.printer.objects['heaters'] = mock.Mock()
        self.printer.objects['heaters'].lookup_heater.return_value = heater
        motion = mock.Mock()
        engine._enter_service = motion.clearance
        engine._wait_for_heat = motion.wait
        engine._move_to_wastebin = motion.park
        engine._cut_filament = motion.cut
        self.box.retract_for_cut = motion.retract
        engine._shape_unload_tip = motion.shape
        self.box.physical_unload = motion.rewind
        motion.rewind.side_effect = StopIteration

        self.printer.objects["print_stats"].state = "printing"
        for temp, fresh, paused, from_sd, park in (
            (218, True, False, True, False),
            (217, True, False, True, True),
            (float('nan'), True, False, True, True),
            (220, False, False, True, True),
            (220, True, True, True, True),
            (220, True, False, False, True),
        ):
            with self.subTest(temp=temp, fresh=fresh, paused=paused,
                              from_sd=from_sd):
                motion.reset_mock()
                heater.get_temp.return_value = (temp, 220)
                self.printer.objects['pause_resume'].is_paused = paused
                self.printer.objects['virtual_sdcard'].is_cmd_from_sd = (
                    mock.Mock(return_value=from_sd))
                request = ChangeRequest(target=1, source=0, flush=False,
                                        print_context=True)
                with self.assertRaises(StopIteration):
                    engine._execute(None, request, live,
                                    self.box.fault_generation, fresh)
                self.assertEqual([call[0] for call in motion.mock_calls],
                                 ['clearance'] + (['park'] if park else [])
                                 + ['wait', 'retract', 'cut', 'park',
                                    'shape', 'rewind'])

    def test_unload_retry_requires_independent_release_checkpoint(self):
        from extras.box_change import ChangeRequest
        engine = self.box.change_engine
        request = ChangeRequest(target=1, source=0, flush=False,
                                print_context=False, retracted_source=0,
                                cut_source=0)
        live = box.BoxSnapshot(loaded_slot=0, filament_detected=True)
        engine._remember_hotend_filament = mock.Mock()
        engine._start_heat_home_and_wait = mock.Mock()
        engine._cutter_ready = lambda: True
        engine._move_to_wastebin = mock.Mock()
        engine._clear_active_spool = mock.Mock()
        self.box.tail_loaded = lambda snapshot: False
        calls = []

        def unload(**kwargs):
            calls.append(kwargs['allow_extruder_retract'])
            if len(calls) == 1:
                raise box.BoxError('tracking timeout before release')
            kwargs['extruder_released']()
            if len(calls) == 2:
                raise box.BoxError('path pull timeout after release')

        self.box.physical_unload = unload
        for message in ('tracking timeout', 'path pull timeout'):
            with self.assertRaisesRegex(box.BoxError, message):
                engine._unload_physical(None, request, live,
                                        self.box.fault_generation)
        self.assertEqual(request.extruder_released_source, 0)
        engine._unload_physical(None, request, live, self.box.fault_generation)
        self.assertEqual(calls, [True, True, False])
        self.assertEqual(engine._start_heat_home_and_wait.call_count, 2)


    def test_cutter_lift_and_return_use_gcode_coordinates(self):
        for offset in (.5, -.25, 0.):
            toolhead = self.configure_cutter()
            toolhead.get_position.return_value = [10., 200., 1., 0.]
            self.printer.objects['gcode_move'].get_status.return_value = {
                'gcode_position': [10., 200., 1. - offset, 0.]}
            self.printer.gcode.run_script_from_command.reset_mock()
            self.box.cut_filament(force=True)
            calls = self.printer.gcode.run_script_from_command.call_args_list
            commands = [call.args[0] for call in calls]
            self.assertIn('G0 Z%.3f F%.0f' % (
                box.CUT_SAFE_Z - offset, self.box.z_velocity), commands)
            self.assertIn('G0 Z%.3f F%.0f' % (
                1. - offset, self.box.z_velocity), commands)

    def test_runout_replacement_persists_for_later_logical_tool_selection(self):
        from extras.box_change import ChangeRequest
        engine = self.box.change_engine
        engine.mapping_filename = 'synthetic.gcode'
        engine.tool_map = {0: 0, 1: 1}
        engine.active_tool, engine.active_slot = 0, 0
        # Two successful swaps of the same logical tool, with other tool
        # selections in between, must keep the current replacement mapped.
        command = mock.Mock()
        command.get_int.return_value = 1
        for source, target in ((0, 2), (2, 3)):
            with self.subTest(source=source, target=target):
                self.box.runout_active, self.box.runout_origin = True, source
                recovery = dict(recoverable=True, loaded_slot=source,
                                target_slot=target,
                                replacement_identity=("PLA", "#111111"))
                # Stub physical I/O, not runout finish/commit ordering.
                with mock.patch.object(self.box, 'runout_recovery',
                                       return_value=recovery), \
                        mock.patch.multiple(
                            engine, _capture_service_origin=mock.DEFAULT,
                            _enter_service=mock.DEFAULT,
                            _runout_retract_wipe=mock.DEFAULT,
                            _move_to_wastebin=mock.DEFAULT,
                            _feed_runout_tail=mock.DEFAULT,
                            _execute_runout=mock.DEFAULT,
                            _return_from_service=mock.DEFAULT,
                            repush_after_filament_prepare=mock.DEFAULT):
                    self.assertTrue(engine.runout(command))
                self.assertEqual(engine.tool_map, {0: target, 1: 1})
                self.assertEqual(engine.mapping_checkpoint()['map'],
                                 {'0': target, '1': 1})
                with mock.patch.object(engine, 'change',
                                       return_value=True) as change:
                    engine.select_tool(command, 1)
                    engine.select_tool(command, 0)
                    self.assertEqual(change.call_args_list, [
                        mock.call(command, 1, True, logical_tool=1,
                                  chute_flush_volume=None,
                                  purge_in_prime_tower=False),
                        mock.call(command, target, True, logical_tool=0,
                                  chute_flush_volume=None,
                                  purge_in_prime_tower=False),
                    ])
        # An ordinary non-runout change is not a mapping reassignment.
        request = ChangeRequest(target=0, source=3, target_tool=0,
                                source_tool=0, flush=False, print_context=True)
        engine._commit_print_tool(request)
        self.assertEqual(engine.tool_map, {0: 3, 1: 1})

    def test_runout_restore_failure_keeps_mapping_pending_for_resume(self):
        engine = self.box.change_engine
        engine.mapping_filename = 'synthetic.gcode'
        engine.tool_map = {0: 0, 1: 1}
        engine.active_tool, engine.active_slot = 0, 0
        self.box.runout_active, self.box.runout_origin = True, 0
        command = mock.Mock()
        recovery = dict(recoverable=True, loaded_slot=0, target_slot=2,
                        replacement_identity=("PLA", "#111111"))

        def abort_after_finish():
            self.box.fault_generation += 1

        with mock.patch.object(self.box, 'runout_recovery',
                               return_value=recovery), mock.patch.multiple(
                engine, _capture_service_origin=mock.DEFAULT,
                _enter_service=mock.DEFAULT,
                _runout_retract_wipe=mock.DEFAULT,
                _move_to_wastebin=mock.DEFAULT,
                _feed_runout_tail=mock.DEFAULT,
                _execute_runout=mock.DEFAULT,
                _return_from_service=mock.DEFAULT,
                _pause_runout=mock.DEFAULT,
                repush_after_filament_prepare=mock.Mock(
                    side_effect=abort_after_finish)) as operations:
            operations['_pause_runout'].return_value = False
            self.assertFalse(engine.runout(command))
            self.assertEqual(engine.tool_map, {0: 0, 1: 1})
            request = engine.pending
            self.assertTrue(request.runout_recovery)
            self.assertEqual(request.last_step, 'restore')
            self.printer.objects['pause_resume'].is_paused = True
            self.printer.objects['print_stats'].state = 'paused'
            self.assertTrue(engine.change(command, 2, within_resume=True))
            operations['_execute_runout'].assert_called_once()
            self.assertIsNone(engine.pending)
        self.assertEqual(engine.tool_map, {0: 2, 1: 1})
        self.assertFalse(request.runout_recovery)

    def test_stock_m8200_prefers_an_early_profile_error(self):
        engine = self.box.change_engine
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'stock.gcode'
            path.write_text('; M8200 P S0\nSTART_PRINT\nT0\n')
            metadata = box_gcode.read_metadata(path)
            self.assertFalse(metadata['stock_cfs_commands'])
            path.write_text('START_PRINT\nM8200 P S0\nT0\n')
            sd = self.printer.objects['virtual_sdcard']
            sd.get_status = lambda now: {'file_path': str(path)}
            name = 'CFS_READ_PRINT_SETTINGS'
            command = GCodeCommand(self.printer.gcode, name, name, {}, False)
            with self.assertRaisesRegex(CommandError, 'stock Creality M8200'):
                engine.parse_flush_volumes(command)

    def test_slicer_flush_multiplier_is_applied_once(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'slicer.gcode'
            for slicer, matrix in (
                ('Creality_Print V7.3.3', '0,80,120,0'),
                ('OrcaSlicer 2.5.4', '0,40,60,0'),
            ):
                with self.subTest(slicer=slicer):
                    path.write_text(
                        '; generated by %s\n; flush_multiplier = 0.5\n'
                        '; flush_volumes_matrix = %s\n' % (slicer, matrix)
                    )
                    self.assertEqual(
                        box_gcode.read_metadata(path)['matrix'],
                        [[0., 40.], [60., 0.]],
                    )

    def test_first_slicer_header_controls_flush_and_tower_policy(self):
        orca = '; generated by OrcaSlicer 2.4.2\n'
        creality = '; generated by Creality_Print V7.0.1\n'
        settings = (
            '; flush_multiplier = 0.3\n'
            '; flush_volumes_matrix = 0,120,80,0\n'
            '; enable_prime_tower = 1\n; purge_in_prime_tower = 1\n'
            '; single_extruder_multi_material = 1\n; wipe_tower_type = %s\n'
        )
        scaled = [[0., 120.], [80., 0.]]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'dual-header.gcode'
            for headers, kind, matrix, tower in (
                (orca + creality, 'type1', scaled, False),
                (orca + creality, 'type2', scaled, True),
                (creality + orca, 'type1', [[0., 36.], [24., 0.]], True),
                ('', 'type2', scaled, False),
            ):
                with self.subTest(headers=headers, kind=kind):
                    path.write_text(headers + settings % kind)
                    metadata = box_gcode.read_metadata(path)
                    self.assertEqual(metadata['matrix'], matrix)
                    self.assertEqual(metadata['purge_in_prime_tower'], tower)
                    self.assertEqual(metadata['metadata_warnings'], [])

    def test_large_orca_export_with_creality_machine_start(self):
        header = (
            '; HEADER_BLOCK_START\n; generated by OrcaSlicer 2.4.2\n'
            '; HEADER_BLOCK_END\n; EXECUTABLE_BLOCK_START\n'
            ';TYPE:Custom\nM106 S0\n; HEADER_BLOCK_START\n'
            '; generated by Creality_Print V7.0.1.4212\n; HEADER_BLOCK_END\n'
            'START_PRINT EXTRUDER_TEMP=220 BED_TEMP=50\nT0\n'
            'M109 S220\nM83\n;LAYER_CHANGE\n'
        )
        # Separate the two 1 MiB samples with a body of complete moves.
        move = 'G1 X42.5 Y15.2 E0.34 F1800\n'
        body = move * (2 * 1024 * 1024 // len(move) + 1)
        footer = (
            'END_PRINT\n; EXECUTABLE_BLOCK_END\n; CONFIG_BLOCK_START\n'
            '; flush_multiplier = 0.3\n; flush_volumes_matrix = 0,117,77,0\n'
            '; enable_prime_tower = 1\n; purge_in_prime_tower = 1\n'
            '; single_extruder_multi_material = 1\n; wipe_tower_type = %s\n'
            '; CONFIG_BLOCK_END\n'
        )
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'orca.gcode'
            for kind, tower in (('type1', False), ('type2', True)):
                with self.subTest(kind=kind):
                    path.write_text(header + body + footer % kind)
                    self.assertGreater(path.stat().st_size, 2 * 1024 * 1024)
                    metadata = box_gcode.read_metadata(path)
                    self.assertEqual(metadata['matrix'],
                                     [[0., 117.], [77., 0.]])
                    self.assertEqual(metadata['purge_in_prime_tower'], tower)

    def test_ambiguous_flush_metadata_uses_fallback(self):
        header = '; generated by Creality_Print V7.0.1\n'
        fields = '; flush_volumes_matrix = 0,100,50,0\n'
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'ambiguous.gcode'
            for suffix in (
                '; flush_multiplier = bad\n',
                '; flush_multiplier = 0.3\n; flush_multiplier = 0.7\n',
                '; flush_multiplier = -1\n',
                '; flush_multiplier = nan\n',
                '; flush_multiplier = 0.3,0.7\n',
                '; flush_multiplier = 0.3\n'
                '; flush_volumes_matrix = 0,200,100,0\n',
            ):
                with self.subTest(suffix=suffix):
                    path.write_text(header + fields + suffix)
                    metadata = box_gcode.read_metadata(path)
                    self.assertIsNone(metadata['matrix'])
            path.write_text(
                header + '; flush_volumes_matrix = 0,1e300,1e300,0\n'
                '; flush_multiplier = 1e300\n'
            )
            self.assertIsNone(box_gcode.read_metadata(path)['matrix'])
            path.write_text(
                header + fields + fields +
                '; flush_multiplier = 0.3\n; flush_multiplier = .30\n'
            )
            self.assertEqual(box_gcode.read_metadata(path)['matrix'],
                             [[0., 30.], [15., 0.]])
            path.write_text(header + fields)
            self.assertEqual(box_gcode.read_metadata(path)['matrix'],
                             [[0., 100.], [50., 0.]])

    def test_conflicting_tower_flags_keep_chute_purge(self):
        settings = (
            '; generated by OrcaSlicer 2.4.2\n'
            '; flush_volumes_matrix = 0,120,80,0\n'
            '; enable_prime_tower = 1\n; purge_in_prime_tower = 1\n'
            '; single_extruder_multi_material = 1\n; wipe_tower_type = type2\n'
        )
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'tower.gcode'
            for extra, expected in (
                ('; wipe_tower_type = type2\n', True),
                ('; wipe_tower_type = type1\n', False),
                ('; purge_in_prime_tower = 0\n', False),
                ('; enable_prime_tower = 0\n', False),
                ('; single_extruder_multi_material = 0\n', False),
            ):
                with self.subTest(extra=extra):
                    path.write_text(settings + extra)
                    metadata = box_gcode.read_metadata(path)
                    self.assertEqual(metadata['matrix'],
                                     [[0., 120.], [80., 0.]])
                    self.assertEqual(metadata['purge_in_prime_tower'], expected)

    def test_authoritative_config_keeps_user_choices(self):
        injected = (
            '; flush_volumes_matrix = 0,999,999,0\n'
            '; flush_multiplier = 0.9\n'
            '; enable_prime_tower = 0\n; purge_in_prime_tower = 0\n'
            '; single_extruder_multi_material = 0\n; wipe_tower_type = type1\n'
        )
        real_config = (
            '; EXECUTABLE_BLOCK_END\n; CONFIG_BLOCK_START\n'
            '; flush_volumes_matrix = 0,0,275,0\n'
            '; flush_multiplier = %s\n'
            '; enable_prime_tower = 1\n; purge_in_prime_tower = %d\n'
            '; single_extruder_multi_material = 1\n; wipe_tower_type = type2\n'
            '; gcode_flavor = klipper\n; use_relative_e_distances = 0\n'
            '; manual_filament_change = 1\n; print_sequence = by object\n'
            '; change_filament_gcode = G92 E0\\nG1 E5\n'
            '; before_layer_change_gcode = G92 E0\n'
            '; time_lapse_gcode = G1 X5\n; layer_change_gcode = \n'
            '; CONFIG_BLOCK_END\n'
        )
        orca = ('; generated by OrcaSlicer 2.4.2\n'
                '; generated by Creality_Print V7.0.1\n')
        creality = '; generated by Creality_Print V7.0.1\n'
        move = 'G1 X42.5 Y15.2 E0.34 F1800\n'
        body = move * (2 * 1024 * 1024 // len(move) + 1)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'custom.gcode'
            for header, multiplier, tower, expected in (
                (orca, '0', True, [[0., 0.], [275., 0.]]),
                (orca, '2.5', False, [[0., 0.], [275., 0.]]),
                (creality, '0', True, [[0., 0.], [0., 0.]]),
                (creality, '2.5', False, [[0., 0.], [687.5, 0.]]),
            ):
                with self.subTest(header=header, multiplier=multiplier,
                                  tower=tower):
                    path.write_text(header + injected + body +
                                    real_config % (multiplier, tower))
                    metadata = box_gcode.read_metadata(path)
                    self.assertEqual(metadata['matrix'], expected)
                    self.assertEqual(metadata['purge_in_prime_tower'], tower)
                    self.assertEqual(metadata['metadata_warnings'], [])
            # A second complete block after execution makes authority unclear.
            path.write_text(orca + injected + real_config % ('2.5', 1) +
                            '; CONFIG_BLOCK_START\n'
                            '; flush_volumes_matrix = 0,10,20,0\n'
                            '; CONFIG_BLOCK_END\n')
            metadata = box_gcode.read_metadata(path)
            self.assertIsNone(metadata['matrix'])
            self.assertFalse(metadata['purge_in_prime_tower'])

    def test_invalid_metadata_fallback_through_print_settings(self):
        engine = self.box.change_engine
        name = 'CFS_READ_PRINT_SETTINGS'
        command = GCodeCommand(self.printer.gcode, name, name,
                               {'SOURCE': 'CFS'}, False)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'profile.gcode'
            sd = self.printer.objects['virtual_sdcard']
            sd.get_status = lambda now: {'file_path': str(path)}
            path.write_text(
                '; generated by Creality_Print V7.0.1\n'
                '; filament used [mm] = 100,200\n'
                '; flush_volumes_matrix = 0,100,50,0\n'
                '; flush_multiplier = bad\n'
            )
            with mock.patch.object(engine, '_info') as info:
                engine.parse_flush_volumes(command)
            self.assertIsNone(engine.matrix)
            with mock.patch.object(self.box, 'hotend_filament', return_value={
                    'slot': 0, 'material': 'PLA', 'color': 'RED'}), \
                    mock.patch.object(self.box, 'filament_identity',
                                      return_value=('PLA', 'BLUE')):
                length, reason = engine._chute_purge_plan(0, 1, True)
            self.assertEqual(length,
                             engine.purge_color * engine.flush_multiplier)
            self.assertEqual(reason, 'color change')
            messages = [call.args[1] for call in info.call_args_list]
            for expected in ('Invalid Creality Print flush multiplier',
                             'No usable flush_volumes_matrix'):
                self.assertTrue(any(expected in msg for msg in messages),
                                expected)
            path.write_text(
                '; generated by OrcaSlicer 2.5.4\n'
                '; generated by Creality_Print V7.0.1\n'
                '; filament used [mm] = 100,200\n'
                '; flush_volumes_matrix = 0,500,500,0\n'
                '; EXECUTABLE_BLOCK_END\n; CONFIG_BLOCK_START\n'
                '; flush_volumes_matrix = 0,0,210,0\n'
                '; flush_multiplier = 0.3\n'
                '; enable_prime_tower = 0\n'
                '; purge_in_prime_tower = 0\n'
                '; wipe_tower_type = type1\n'
                '; single_extruder_multi_material = 0\n'
                '; use_relative_e_distances = 0\n'
                '; manual_filament_change = 1\n'
                '; print_sequence = by object\n'
                '; change_filament_gcode = G92 E0\\nG1 E5\n'
                '; before_layer_change_gcode = G92 E0\n'
                '; time_lapse_gcode = G1 X5\n; layer_change_gcode = \n'
                '; CONFIG_BLOCK_END\n'
            )
            original = path.read_bytes()
            with mock.patch.object(engine, '_info') as info:
                engine.parse_flush_volumes(command)
            self.assertEqual(path.read_bytes(), original)
            self.assertEqual(engine.matrix, [[0., 0.], [210., 0.]])
            self.assertFalse(engine.purge_in_prime_tower)
            with mock.patch.object(engine, '_parsed_is_current',
                                   return_value=True):
                length, _ = engine._chute_purge_plan(0, 1, True)
            self.assertEqual(length, 0.)
            self.assertFalse(any('Slicer metadata:' in call.args[1]
                                 for call in info.call_args_list))

    def test_slicer_inventory_uses_physical_slot_order_and_skips_empty(self):
        projection = self.box._slicer_inventory({
            'boxes': [{'address': 2, 'online': True, 'slots': [4, 5, 6, 7]}],
            'slots': [
                {'index': index, 'material': 'PLA Matte', 'color': '#0012AB',
                 'present': index == 6}
                for index in range(4, 8)
            ],
        })
        self.assertEqual(projection['T2'], {
            'state': 'connect', 'material_type': ['', '', 'PLA Matte', ''],
            'color_value': ['', '', '0012AB', ''],
        })
        self.assertEqual(
            projection['same_material'],
            [['PLA Matte', '0012AB', ['T2C'], 'PLA Matte']])

    def test_external_color_change_resumes_at_incoming_temperature(self):
        from extras.box_change import ChangeRequest, PauseThermalState

        engine = self.box.change_engine
        slot = self.box.external_slot
        engine.mapping_filename = "colors.gcode"
        engine.active_tool, engine.active_slot = 0, slot
        engine.pause_thermal = PauseThermalState(target=210)
        self.printer.objects["pause_resume"].is_paused = True
        self.controller.sensor = True
        request = ChangeRequest(
            target=slot, source=slot, source_tool=0, target_tool=1,
            flush=True, print_context=True,
        )
        engine.pending = request

        def finish_change(gcmd, current, live, generation, fresh_change,
                          *, within_resume):
            current.settled_temperature = 240
            return False

        engine._execute = mock.Mock(side_effect=finish_change)
        self.assertTrue(engine.change(mock.Mock(), slot, within_resume=True))
        self.assertEqual(engine._resume_temperature(slot), 240)

    def test_planned_external_tool_change_is_dialog_not_cfs_fault(self):
        from extras.box_change import UserStep

        command = self.configure_hotend()
        engine = self.box.change_engine
        self.printer.objects["print_stats"].state = "paused"
        self.box.pause_resume.is_paused = True
        for units in range(5):
            with self.subTest(units=units):
                self.box.drivers = {
                    addr: protocol.BoxDriver(self.controller, addr)
                    for addr in range(1, units + 1)}
                self.box.box_ids = {
                    addr: bytes(range(addr, addr + 12))
                    for addr in self.box.drivers}
                slot = self.box.external_slot
                self.box.snapshot = box.BoxSnapshot(
                    data_ready=True, loaded_slot=slot, filament_detected=True)
                self.controller.sensor = True
                request = ChangeRequest(
                    slot, slot, True, True, source_tool=0, target_tool=1)
                engine.pending = request
                engine._op_start("load", None, slot, ["insert"], None, 1)
                with mock.patch.object(engine, "_capture_service_origin"), \
                        mock.patch.object(engine, "_release_external"):
                    with self.assertRaises(UserStep) as result:
                        engine._execute(command, request, self.box.snapshot,
                                        self.box.fault_generation, True)
                self.assertTrue(result.exception.expected_attendance)
                self.assertFalse(engine._stop_for_user(
                    command, request, result.exception))
                self.assertEqual(engine.recovery_status()["reason"],
                                 "Change the spool for T1")
                self.assertTrue(engine.recovery_status()["blocked"])
                status = self.box.get_status(0.)
                self.assertTrue(status["data_ready"])
                self.assertFalse(status["recovery"]["blocked"])
                self.assertIsNone(status["recovery"]["reason"])
                self.assertEqual(status["operation"]["state"], "waiting")
                self.assertEqual(status["filament_prompt"]["kind"], "change")
                self.assertFalse(status["filament_prompt"]["start"])
                engine.gcode.respond_raw.assert_any_call(
                    "// action:prompt_button Continue print|RESUME|primary")

                # The public alert is neutral; the native guard still refuses
                # resume while the user has not completed the actual change.
                self.controller.sensor = False
                with self.assertRaises(RuntimeError):
                    engine.prepare_resume(command)
                self.assertTrue(engine.recovery_status()["blocked"])

                # Any unavailable status must preserve the macro's existing
                # data_ready OR blocked route into that same native guard.
                for snapshot in (
                        replace(self.box.snapshot, data_ready=False),
                        replace(self.box.snapshot, filament_detected=None),
                        replace(self.box.snapshot,
                                filament_sensor_error="read failed")):
                    with mock.patch.object(self.box, "snapshot", snapshot):
                        self.assertTrue(
                            self.box.get_status(0.)["recovery"]["blocked"])
                with mock.patch.object(self.box, "drivers_ready", False):
                    self.assertTrue(
                        self.box.get_status(0.)["recovery"]["blocked"])
                with mock.patch.object(engine, "filament_prompt_open", None):
                    self.assertTrue(
                        self.box.get_status(0.)["recovery"]["blocked"])
                self.box.get_status(0.)
                with mock.patch.object(self.box, "_status",
                                       side_effect=RuntimeError("unavailable")):
                    fallback = self.box.get_status(0.)
                    self.assertFalse(fallback["data_ready"])
                    self.assertTrue(fallback["recovery"]["blocked"])
                    self.box.last_status = None
                    self.assertTrue(
                        self.box.get_status(0.)["recovery"]["blocked"])

                # An actual failed preparation replaces the expected
                # attendance classification even when a prompt is present.
                engine._operation_failed(
                    command, request, RuntimeError("Preparation failed"),
                    self.box.fault_generation)
                failed = self.box.get_status(0.)["recovery"]
                self.assertTrue(failed["blocked"])
                self.assertIn("Preparation failed", failed["reason"])

                # Actual incomplete retry now takes the other source branch.
                engine.external_released = True
                with mock.patch.object(engine, "_capture_service_origin"):
                    with self.assertRaises(UserStep) as incomplete:
                        engine._execute(command, request, self.box.snapshot,
                                        self.box.fault_generation, False)
                self.assertFalse(incomplete.exception.expected_attendance)
                engine._stop_for_user(command, request, incomplete.exception)
                failed = self.box.get_status(0.)["recovery"]
                self.assertTrue(failed["blocked"])
                self.assertIn("incomplete", failed["reason"])
                engine.reset_print_recovery()
                self.assertFalse(self.box.get_status(0.)["recovery"]["blocked"])
                self.assertFalse(engine.recovery_status()["blocked"])

    def _paused_external_attendance(self, kind):
        command = self.configure_hotend()
        engine = self.box.change_engine
        slot = self.box.external_slot
        self.printer.objects["print_stats"].state = "paused"
        self.box.pause_resume.is_paused = True
        engine.pending = ChangeRequest(
            slot, slot, True, True, source_tool=0, target_tool=1,
            last_step="attendance")
        engine.block_resume("External filament requires attendance")
        engine._open_prompt(kind, 1)
        engine.external_released = False
        self.controller.sensor = True
        engine.gcode.respond_raw.reset_mock()
        return engine, command

    def test_ready_external_prompt_closes_before_resume_preparation(self):
        for kind in ("insert", "change"):
            with self.subTest(kind=kind):
                engine, command = self._paused_external_attendance(kind)

                def prepare(*args, **kwargs):
                    self.assertIsNone(engine.filament_prompt_open)
                    self.assertIsNotNone(engine.running_operation())
                    engine.gcode.respond_raw.assert_called_once_with(
                        "// action:prompt_end")
                    engine._op_step("heat", temperature=220)
                    self.assertIsNone(engine.filament_prompt_open)
                    engine._op_step("load", total_mm=50)
                    self.assertIsNone(engine.filament_prompt_open)
                    return False

                with mock.patch.object(engine, "_execute",
                                       side_effect=prepare):
                    self.assertTrue(engine.resume_check(command, retry=True))
                self.assertIsNone(engine.pending)
                self.assertIsNone(engine.resume_recovery)
                engine.gcode.respond_raw.assert_called_once_with(
                    "// action:prompt_end")

    def test_unready_or_blocked_resume_keeps_original_prompt(self):
        engine, command = self._paused_external_attendance("change")
        prompt = engine.filament_prompt_open
        engine.external_released = True
        with self.assertRaises(RuntimeError):
            engine.resume_check(command, retry=True)
        self.assertIs(engine.filament_prompt_open, prompt)
        engine.external_released = False
        with mock.patch.object(self.box, "startup_blocker",
                               return_value="CFS initializing"):
            with self.assertRaisesRegex(RuntimeError, "initializing"):
                engine.resume_check(command, retry=True)
        self.assertIs(engine.filament_prompt_open, prompt)
        engine.gcode.respond_raw.assert_not_called()

    def test_failed_external_retry_only_prompts_for_actual_attendance(self):
        for missing, cancelled in ((True, False), (False, False),
                                   (True, True)):
            with self.subTest(missing=missing, cancelled=cancelled):
                self.box.pause_resume.cancel_request_pending = False
                engine, command = self._paused_external_attendance("change")
                request = engine.pending

                def fail(*args, **kwargs):
                    self.assertIsNone(engine.filament_prompt_open)
                    engine._op_step("heat", temperature=220)
                    request.last_step = "load"
                    self.controller.sensor = not missing
                    self.box.pause_resume.cancel_request_pending = cancelled
                    raise RuntimeError("Preparation failed")

                with mock.patch.object(engine, "_execute", side_effect=fail):
                    with self.assertRaisesRegex(RuntimeError,
                                                "Preparation failed"):
                        engine.resume_check(command, retry=True)
                self.assertIs(engine.pending, request)
                self.assertIsNotNone(engine.resume_recovery)
                if missing and not cancelled:
                    self.assertEqual(engine.filament_prompt_open["kind"],
                                     "insert")
                    self.assertFalse(engine.prompt_status(False)["ready"])
                else:
                    self.assertIsNone(engine.filament_prompt_open)
                self.assertEqual(engine.gcode.respond_raw.call_args_list[0],
                                 mock.call("// action:prompt_end"))

    def test_filament_removed_during_reheat_reopens_insert_before_feed(self):
        engine, command = self._paused_external_attendance("change")
        request = engine.pending

        def heat(*args, **kwargs):
            self.assertIsNone(engine.filament_prompt_open)
            self.controller.sensor = False

        def prepare(gcmd, req, live, generation, fresh_change,
                    *, within_resume):
            req.last_step = "load"
            return engine._load_external(gcmd, req.source, generation, req)

        with mock.patch.object(engine, "_execute", side_effect=prepare), \
                mock.patch.object(engine, "_purge_temperature",
                                  return_value=220), \
                mock.patch.object(engine, "_start_heat_home_and_wait",
                                  side_effect=heat), \
                mock.patch.object(engine, "_move_to_wastebin"), \
                mock.patch.object(engine, "_relative_extrude") as feed:
            with self.assertRaisesRegex(RuntimeError, "has no filament"):
                engine.resume_check(command, retry=True)
            feed.assert_not_called()
        self.assertIs(engine.pending, request)
        self.assertEqual(request.last_step, "attendance")
        self.assertEqual(engine.operation.state, "waiting")
        self.assertEqual(engine.filament_prompt_open["kind"], "insert")
        self.assertFalse(engine.prompt_status(False)["ready"])
        self.assertEqual(engine.gcode.respond_raw.call_args_list[0],
                         mock.call("// action:prompt_end"))
        self.assertIn(mock.call("// action:prompt_begin Insert filament"),
                      engine.gcode.respond_raw.call_args_list)

    def test_sensor_removed_before_owner_admission_keeps_attendance(self):
        engine, command = self._paused_external_attendance("change")
        old_state = self.box.read_live_state

        def removed(**kwargs):
            self.controller.sensor = False
            return old_state(**kwargs)

        with mock.patch.object(self.box, "read_live_state",
                               side_effect=removed), \
                mock.patch.object(engine, "_load_external") as load:
            with self.assertRaisesRegex(RuntimeError, "change is incomplete"):
                engine.resume_check(command, retry=True)
            load.assert_not_called()
        self.assertIsNotNone(engine.filament_prompt_open)
        self.assertFalse(engine.prompt_status(False)["ready"])
        self.assertNotIn(mock.call("// action:prompt_end"),
                         engine.gcode.respond_raw.call_args_list)

    def test_initial_file_state_failure_preserves_mapping_and_retry(self):
        engine = self.box.change_engine
        engine.mapping_filename = 'synthetic.gcode'
        engine.tool_map = {0: 1}
        engine.active_tool, engine.active_slot = 0, 0
        self.box.path_owner = 0
        self.box.path_conflict = None
        self.box.read_live_state = mock.Mock(
            side_effect=box.BoxError('fresh state timed out'))
        self.box.pause_print = mock.Mock()
        self.printer.objects['print_stats'].state = 'printing'
        self.printer.objects['virtual_sdcard'].is_cmd_from_sd = lambda: True
        command = mock.Mock(error=RuntimeError)
        command.get_int.return_value = 1
        self.assertFalse(engine.select_tool(command, 0))
        self.box.pause_print.assert_called_once()
        self.assertEqual(engine.tool_map, {0: 1})
        self.assertEqual(engine.pending.target, 1)
        self.assertEqual(engine.pending.target_tool, 0)
        self.assertTrue(engine.resume_recovery.automatic)
        self.assertEqual(engine.resume_recovery.target, 1)
        self.assertEqual(self.controller.stages, [])

    def test_initial_console_state_failure_does_not_create_print_recovery(self):
        self.box.read_live_state = mock.Mock(
            side_effect=box.BoxError('fresh state timed out'))
        command = mock.Mock(error=RuntimeError)
        with self.assertRaisesRegex(RuntimeError, 'Unable to read CFS state'):
            self.box.change_engine.change(command, 0)
        self.assertIsNone(self.box.change_engine.pending)
        self.assertIsNone(self.box.change_engine.resume_recovery)


    def test_failed_final_load_state_still_requires_hotend_feed_on_retry(self):
        command = self.configure_hotend()
        engine = self.box.change_engine
        engine._print_needs_prime = lambda: False
        original = self.box.read_live_state
        fail = [True]

        def state(**kwargs):
            if self.controller.tracking and fail[0]:
                fail[0] = False
                raise box.BoxError('final load state timed out')
            return original(**kwargs)

        self.box.read_live_state = state
        with self.assertRaisesRegex(RuntimeError, 'final load state timed out'):
            engine.change(command, 0, flush=True)
        self.assertTrue(self.controller.sensor)
        self.assertTrue(self.controller.tracking)
        self.assertTrue(self.box.hotend_feed_pending(0))
        self.assertEqual(engine.pending.last_step, 'load')
        self.printer.gcode.run_script_from_command.reset_mock()
        engine.change(command, 0, flush=True)
        scripts = [call.args[0] for call in
                   self.printer.gcode.run_script_from_command.call_args_list]
        self.assertIn('G1 E50.0000 F498.9', scripts)
        self.assertTrue(any(line.startswith('G1 E13.') for line in scripts))
        self.assertFalse(self.box.hotend_feed_pending(0))
        self.assertIsNone(engine.pending)

    def test_sensor_arrival_failure_retains_feed_requirement(self):
        self.controller.stage6_status = protocol.STATUS_BUFFER_NOT_FULL
        with self.assertRaises(box.BoxError):
            self.box.physical_load(0)
        self.assertTrue(self.controller.sensor)
        self.assertTrue(self.box.hotend_feed_pending(0))
        self.controller.stage6_status = 0
        self.controller.state_status = 0
        self.assertTrue(self.box.physical_load(0))
        self.assertTrue(self.box.hotend_feed_pending(0))


    def test_cold_extruder_cannot_be_skipped_before_cfs_path_pull(self):
        self.box.physical_load(0)
        self.box._extruder_can_move = lambda: False
        with self.assertRaisesRegex(box.BoxError, 'Heat the extruder'):
            self.box.physical_unload()
        self.assertEqual(self.controller.unload_requests, [])

    def test_missing_reconnect_box_retains_physical_target_identity(self):
        uid = self.box.box_ids[1]
        engine = self.box.change_engine
        engine.mapping_filename, engine.tool_map = 'synthetic.gcode', {0: 0}
        engine.active_tool, engine.active_slot = 0, 0
        self.box.path_owner = 0
        self.box.klippy_ready = True
        self.controller.sensor = self.controller.path_present = True
        self.controller.tracking = True
        self.box.pause_print = mock.Mock()
        self.printer.objects['print_stats'].state = 'printing'
        self.printer.send_event('serial_485:disconnect', 'test')
        self.box._native_startup = mock.Mock(return_value=(
            SimpleNamespace(evidence={}, errors=(), online={}, known={1: uid})))
        self.box._initialize_rfid = mock.Mock()
        self.printer.objects['serial_485 serial485'] = self.controller
        self.printer.send_event('serial_485:ready')
        self.printer.reactor.callbacks[-1](100.)
        self.assertEqual(self.box.box_ids, {1: uid})
        self.assertEqual(self.box.external_slot, 4)
        self.assertTrue(self.box.is_physical_slot(0))
        del self.box.read_live_state
        self.controller.drop_state = True
        self.printer.objects['print_stats'].state = 'paused'
        self.printer.objects['pause_resume'].is_paused = True
        command = mock.Mock(error=RuntimeError)
        with self.assertRaises(RuntimeError):
            engine.resume_check(command, retry=True)
        self.assertIsNotNone(engine.resume_recovery)
        self.assertEqual(engine.tool_map, {0: 0})
        self.assertEqual(self.controller.stages, [])
        self.box._native_reclaim = mock.Mock(return_value=((), ()))
        self.box._homing = lambda: False
        self.box._reconnect_lost_boxes(101.)
        self.assertEqual(
            self.box._native_reclaim.call_args.args[0], {1: uid})


    def test_load_sensor_failure_attempts_stop_before_returning_error(self):
        self.box.get_filament_sensor_state = lambda: (None, 'sensor offline')
        with self.assertRaisesRegex(box.BoxError, 'sensor offline'):
            self.box.physical_load(0)
        self.assertEqual(self.controller.stages, [0, 4, 6])
        self.assertTrue(self.box.hotend_feed_pending(0))

    def test_load_host_abort_attempts_stop_and_preserves_original_error(self):
        check = self.box.check_operation_abort

        def abort(generation):
            if 4 in self.controller.stages:
                raise box.BoxError('host abort')
            check(generation)

        self.box.check_operation_abort = abort
        self.box._warn = mock.Mock()
        request = self.controller.cmd_send_data_with_response

        def fail_stop(data, timeout):
            if data[3] == protocol.CMD_LOAD and data[5] == 6:
                self.controller.stages.append(6)
                raise RuntimeError('stop unreachable')
            return request(data, timeout)

        self.controller.cmd_send_data_with_response = fail_stop
        with self.assertRaisesRegex(box.BoxError, 'host abort'):
            self.box.physical_load(0)
        self.assertEqual(self.controller.stages, [0, 4, 6])
        self.box._warn.assert_called_with(
            'Unable to deliver CFS feed stop after failure')

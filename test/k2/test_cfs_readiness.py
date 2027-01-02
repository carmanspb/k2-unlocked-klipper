# CFS startup and print admission regressions.
# This file may be distributed under the terms of the GNU GPLv3 license.
from types import SimpleNamespace
import unittest
from unittest import mock

import test_cfs_lifecycle as lifecycle
from extras import box, box_protocol as protocol, virtual_sdcard


class StartupTests(unittest.TestCase):
    def setUp(self):
        lifecycle.CFSLifecycleTests.setUp(self)
        self.cmd = mock.Mock(error=RuntimeError)
        self.cmd.get.return_value = "external.gcode"
        self.cmd.get_int.return_value = 0
        self.cmd.get_float.return_value = None
        sd = self.sd = object.__new__(virtual_sdcard.VirtualSD)
        sd.printer = self.printer
        sd.gcode = self.printer.gcode
        sd.work_timer = None
        sd.cmd_from_sd = False
        sd.current_file = None
        sd.bed_inspection_retry_pending = False
        sd._reset_file = mock.Mock()
        sd.do_resume = mock.Mock()
        sd._load_file = mock.Mock()
        self.printer.objects['virtual_sdcard'] = sd

    def enumerate_units(self, count, errors=()):
        online = {i: bytes([i]) * 12 for i in range(1, count + 1)}
        self.box._native_startup = mock.Mock(
            return_value=SimpleNamespace(
                evidence={}, errors=errors, online=online, known=online))
        self.box._initialize_rfid = mock.Mock()
        self.box._serial_ready()
        self.printer.reactor.callbacks[-1](self.printer.reactor.now)

    def test_discovery_rejects_direct_and_mapped_start(self):
        with self.assertRaisesRegex(RuntimeError, 'initializing'):
            self.sd.cmd_SDCARD_PRINT_FILE(self.cmd)
        with self.assertRaisesRegex(RuntimeError, 'initializing'):
            self.box.cmd_print_start(self.cmd)
        self.sd._load_file.assert_not_called()
        self.sd._reset_file.assert_not_called()
        self.assertFalse(self.box.get_status(0.)['cfs_ready'])
        self.enumerate_units(0)
        status = self.box.get_status(0.)
        self.assertTrue(status['topology_ready'])
        self.assertEqual(status['topology_phase'], 'ready')
        self.assertTrue(status['cfs_ready'])
        self.sd.cmd_SDCARD_PRINT_FILE(self.cmd)
        self.sd.do_resume.assert_called_once()

    def sample(self, delay=0., *, preloading=(), conflict=False, fault=None,
               poll=False):
        self.printer.reactor.now += delay
        replies = {}
        for address in self.box.drivers:
            state = (protocol.BOX_STATE_PRELOAD if address in preloading
                     else protocol.BOX_STATE_IDLE)
            replies[address] = SimpleNamespace(
                status=protocol.STATUS_BUSY if address == fault else 0,
                box_state=state, downstream_mask=int(conflict),
                temp_c=25, humidity_pct=50, slot_events=None)
        with mock.patch.object(
                self.box, '_query_box_snapshot',
                side_effect=lambda address, *_: replies[address]), \
                mock.patch.object(self.box, 'get_filament_sensor_state',
                                  return_value=(False, None)):
            for driver in self.box.drivers.values():
                driver.query_buffer = mock.Mock(return_value=None)
            if poll:
                self.box._poll(self.printer.reactor.now)
            else:
                self.box.read_live_state(strict=False)
        return self.box.get_status(0.)

    def test_initial_poll_is_due_when_both_ready_in_either_order(self):
        for count in (0, 1, 4):
            for ready_first in (False, True):
                with self.subTest(count=count, ready_first=ready_first):
                    self.setUp()
                    b, reactor = self.box, self.printer.reactor
                    # A previous transport epoch's idle deadline must not
                    # turn this into a presence-only first poll.
                    b.next_idle_snapshot = reactor.now + box.IDLE_POLL
                    with mock.patch.object(b, 'read_live_state') as read:
                        if ready_first:
                            b._klippy_ready()
                        else:
                            self.enumerate_units(count)
                        self.assertEqual(reactor.timers[b.poll_timer],
                                         reactor.NEVER)
                        if ready_first:
                            self.enumerate_units(count)
                        else:
                            b._klippy_ready()
                        self.assertEqual(reactor.timers[b.poll_timer],
                                         reactor.NOW)
                        self.assertEqual(b.next_idle_snapshot, 0.)
                        read.assert_not_called()
                    self.assertEqual(reactor.now, 100.)
                    status = self.sample(poll=True)
                    self.assertTrue(status['data_ready'])
                    self.assertEqual(status['cfs_ready'], count == 0)
                    if count:
                        self.assertFalse(self.sample(5.)['cfs_ready'])
                        self.assertTrue(self.sample(5.)['cfs_ready'])

    def test_native_topology_ready_is_distinct_from_path_admission(self):
        self.enumerate_units(1)
        status = self.sample()
        self.assertTrue(status['topology_ready'])
        self.assertEqual(status['topology_phase'], 'ready')
        self.assertFalse(status['cfs_ready'])
        self.assertEqual(status['startup_phase'], 'initializing')

    def test_native_topology_expiration_keeps_path_unavailable(self):
        self.enumerate_units(
            0, errors=(box.k2_hardware_bus_cfs.TOPOLOGY_EXPIRED,))
        status = self.box.get_status(0.)
        self.assertFalse(status['topology_ready'])
        self.assertEqual(status['topology_phase'], 'expired')
        self.assertFalse(status['cfs_ready'])
        self.assertIn('expired', status['startup_error'])
        unavailable = self.box._unavailable_status()
        self.assertEqual(unavailable['topology_phase'], 'expired')
        self.assertFalse(unavailable['topology_ready'])
        self.assertFalse(unavailable['cfs_ready'])

    def test_first_poll_yields_to_exclusive_operation(self):
        self.box._klippy_ready()
        self.enumerate_units(2)
        self.box.operation_depth = 1
        with mock.patch.object(self.box, 'read_live_state') as read:
            self.assertEqual(self.box._poll(100.), 100.25)
            read.assert_not_called()
        self.assertFalse(self.box.get_status(0.)['cfs_ready'])
        self.box.operation_depth = 0
        self.assertFalse(self.sample(.25, poll=True)['cfs_ready'])
        self.assertFalse(self.sample(5.)['cfs_ready'])
        self.assertTrue(self.sample(5.)['cfs_ready'])

    def test_disconnect_during_ready_event_does_not_arm_stale_poll(self):
        self.box._klippy_ready()
        self.printer.register_event_handler('box:ready',
                                            self.box._transport_disconnect)
        self.enumerate_units(1)
        self.assertFalse(self.box.drivers_ready)
        self.assertEqual(self.printer.reactor.timers[self.box.poll_timer],
                         self.printer.reactor.NEVER)

    def test_two_units_delayed_preload_blocks_until_stable(self):
        self.enumerate_units(2)
        self.box._klippy_ready()
        self.assertEqual(self.printer.reactor.timers[self.box.poll_timer],
                         self.printer.reactor.NOW)
        status = self.sample()
        self.assertTrue(status['driver_ready'])
        self.assertTrue(status['data_ready'])
        self.assertEqual(len(status['boxes']), 2)
        self.assertFalse(status['cfs_ready'])
        self.sample(5., preloading=(2,), conflict=True)
        status = self.sample(5., conflict=True)
        self.assertEqual(status['startup_phase'], 'initializing')
        self.assertIsNone(status['startup_error'])
        with self.assertRaisesRegex(RuntimeError, 'initializing'):
            self.box.cmd_print_start(self.cmd)
        with self.assertRaisesRegex(RuntimeError, 'initializing'):
            self.sd.cmd_SDCARD_PRINT_FILE(self.cmd)
        self.sd.current_file = mock.Mock()
        del self.sd.do_resume
        with self.assertRaisesRegex(RuntimeError, 'initializing'):
            self.sd.cmd_M24(self.cmd)
        self.assertFalse(self.sample(5.)['cfs_ready'])
        self.assertFalse(self.sample(5.)['cfs_ready'])
        self.assertTrue(self.sample(5.)['cfs_ready'])

    def test_stock_idle_and_empty_mask_can_precede_automatic_preload(self):
        # Frozen stock G32/153 Pro4 trace, real 0A normal and event frames.
        # Initial IDLE (including the undocumented zero activity byte)
        # precedes populated inlet detection and autonomous movement.
        # Event 3 is RFID result, not a preload terminal.
        self.enumerate_units(1)
        initial = protocol.decode_box_state(
            bytes.fromhex("f70109000a192200000000b3"), 1)
        insertion = protocol.decode_box_state(
            bytes.fromhex("f70107300a0101000016"), 1)
        moving = protocol.decode_box_state(
            bytes.fromhex("f70109000a192201000100b0"), 1)
        rfid_result = protocol.decode_box_state(
            bytes.fromhex("f70107300a0300000051"), 1)
        later = protocol.decode_box_state(
            bytes.fromhex("f70109000a192202000200b5"), 1)
        idle = protocol.decode_box_state(
            bytes.fromhex("f70109000a192200000000b3"), 1)
        self.assertEqual(initial.box_state, protocol.BOX_STATE_IDLE)
        self.assertEqual(initial.downstream_mask, 0)
        self.assertEqual(insertion.slot_events, (1, 1, 0, 0))
        self.assertIsNone(rfid_result.box_state)
        self.assertEqual(rfid_result.slot_events, (3, 0, 0, 0))
        self.assertEqual(moving.box_state, protocol.BOX_STATE_IDLE)
        self.assertEqual(later.box_state, protocol.BOX_STATE_IDLE)

        def observed(reply, presence, delay=0.):
            self.printer.reactor.now += delay
            self.box.rfid_presence[1] = presence
            driver = self.box.drivers[1]
            driver.query_buffer = mock.Mock(return_value=None)
            with mock.patch.object(self.box, '_query_box_snapshot',
                                   return_value=reply), \
                    mock.patch.object(self.box, 'get_filament_sensor_state',
                                      return_value=(False, None)):
                self.box.read_live_state(strict=False)
            return self.box.get_status(0.)

        self.assertFalse(observed(initial, 0)['cfs_ready'])
        self.assertFalse(observed(moving, 3, 5.)['cfs_ready'])
        self.assertFalse(observed(later, 3, 5.)['cfs_ready'])
        self.assertFalse(observed(idle, 3, 5.)['cfs_ready'])
        self.assertFalse(observed(idle, 3, 5.)['cfs_ready'])
        self.assertTrue(observed(idle, 3, 5.)['cfs_ready'])

    def test_fourth_unit_fault_holds_startup_and_can_recover(self):
        self.enumerate_units(4)
        self.sample()
        self.sample(5.)
        state = self.sample(5., fault=4)
        self.assertEqual(state['startup_phase'], 'error')
        self.assertIn('unit 4', state['startup_error'])
        self.assertFalse(self.sample(5.)['cfs_ready'])
        self.assertFalse(self.sample(5.)['cfs_ready'])
        state = self.sample(5.)
        self.assertTrue(state['cfs_ready'])
        self.assertIsNone(state['startup_error'])

    def test_persistent_conflict_requires_user_attention(self):
        self.enumerate_units(2)
        self.sample(conflict=True)
        state = self.sample(box.TOPOLOGY_POLL, conflict=True)
        self.assertEqual(state['startup_phase'], 'error')
        self.assertIn('hub', state['startup_error'])
        self.assertFalse(state['cfs_ready'])

    def test_failed_discovery_is_not_an_external_only_printer(self):
        self.enumerate_units(0, errors=('Controller address failed',))
        status = self.box.get_status(0.)
        self.assertFalse(status['cfs_ready'])
        self.assertEqual(status['startup_phase'], 'error')
        self.assertIn('Controller address failed', status['startup_error'])

    def test_single_unit_reconnect_requires_new_observations(self):
        self.enumerate_units(1)
        self.sample()
        self.sample(5.)
        self.assertTrue(self.sample(5.)['cfs_ready'])
        with mock.patch.object(self.box, '_initialize_box_rfid'), \
                mock.patch.object(self.box, '_refresh_rfid_remaining'):
            self.box._box_reconnected(1)
        self.assertFalse(self.box.get_status(0.)['cfs_ready'])
        self.assertFalse(self.sample(10.)['cfs_ready'])
        self.sample(5.)
        self.assertTrue(self.sample(5.)['cfs_ready'])

    def test_preloading_rejects_filament_operations(self):
        self.enumerate_units(1)
        self.sample(preloading=(1,))
        for handler in (self.box.cmd_load, self.box.cmd_unload,
                        self.box.cmd_select_slot, self.box.cmd_cfs_select_tool):
            with self.subTest(command=handler.__name__):
                with self.assertRaisesRegex(RuntimeError, 'initializing'):
                    handler(self.cmd)
        with self.assertRaisesRegex(box.APIError, 'initializing'):
            self.box.api.require_manual_operation()

    def test_fallback_never_advertises_cached_ready(self):
        self.enumerate_units(0)
        self.assertTrue(self.box.get_status(0.)['cfs_ready'])
        with mock.patch.object(self.box, '_status', side_effect=ValueError):
            self.assertFalse(self.box.get_status(0.)['cfs_ready'])
            self.box.last_status = None
            self.assertFalse(self.box.get_status(0.)['cfs_ready'])

    def test_discovery_exposes_verified_addresses_progressively(self):
        def initialize(on_verified, retained_ids=None):
            online = {}
            for address in range(1, 5):
                status = self.box.get_status(0.)
                self.assertFalse(status['cfs_ready'])
                self.assertEqual([unit['address'] for unit in status['boxes']],
                                 list(range(1, address)))
                online[address] = bytes([address]) * 12
                on_verified(dict(online))
            return SimpleNamespace(evidence={}, errors=(), online=online,
                                   known=online)
        self.box._initialize_rfid = mock.Mock()
        with mock.patch.object(self.box, '_native_startup',
                               side_effect=initialize):
            self.box._enumerate(100.)
        self.assertEqual(self.box.address_errors, ())
        self.assertEqual(len(self.box.get_status(0.)['boxes']), 4)

    def test_stalled_polls_do_not_count_as_stable(self):
        self.enumerate_units(1)
        self.sample()
        self.assertFalse(self.sample(20.)['cfs_ready'])
        self.assertFalse(self.sample(5.)['cfs_ready'])
        self.assertTrue(self.sample(5.)['cfs_ready'])

    def test_poll_exception_invalidates_startup_evidence(self):
        self.enumerate_units(1)
        self.sample()
        self.sample(5.)
        with mock.patch.object(self.box, 'read_live_state',
                               side_effect=RuntimeError('failed read')):
            self.box._poll(self.printer.reactor.now)
        self.assertEqual(self.box.get_status(0.)['startup_phase'], 'error')
        self.assertFalse(self.sample(5.)['cfs_ready'])
        self.assertFalse(self.sample(5.)['cfs_ready'])
        self.assertTrue(self.sample(5.)['cfs_ready'])

    def test_file_tool_change_waits_for_unused_unit_reconnect_and_retries(self):
        self.enumerate_units(2)
        for delay in (0., 5., 5.):
            self.sample(delay)
        engine = self.box.change_engine
        engine.mapping_filename = 'mapped.gcode'
        engine.tool_map = {0: 0, 1: 1}
        engine.active_tool, engine.active_slot = 0, 0
        self.box.path_owner = 0
        self.box.pause_print = mock.Mock()
        stats = SimpleNamespace(state='printing', print_start_time=100.,
                                info_current_layer=2)
        self.printer.objects['print_stats'] = stats
        self.sd.cmd_from_sd = True
        with mock.patch.object(self.box, '_initialize_box_rfid'), \
                mock.patch.object(self.box, '_refresh_rfid_remaining'):
            self.box._box_reconnected(2)
        with mock.patch.object(self.box, 'read_live_state') as read:
            self.assertFalse(engine.select_tool(self.cmd, 1))
            self.box.pause_print.assert_called_once()
            self.assertEqual(engine.tool_map, {0: 0, 1: 1})
            self.assertEqual(engine.pending.target, 1)
            self.assertEqual(engine.pending.target_tool, 1)
            self.assertTrue(engine.resume_recovery.automatic)
            stats.state = 'paused'
            self.sd.cmd_from_sd = False
            with self.assertRaisesRegex(RuntimeError, 'initializing'):
                engine.resume_check(self.cmd, retry=True)
            self.assertEqual(engine.pending.target, 1)
            read.assert_not_called()
        for delay in (0., 5., 5.):
            self.sample(delay)
        execute = mock.Mock(return_value=False)
        with mock.patch.object(engine, '_execute', execute), \
                mock.patch.object(self.box, 'read_live_state',
                                  return_value=box.BoxSnapshot(loaded_slot=0)):
            self.assertTrue(engine.resume_check(self.cmd, retry=True))
            self.assertEqual(execute.call_args.args[1].target_tool, 1)
            self.assertIsNone(engine.pending)

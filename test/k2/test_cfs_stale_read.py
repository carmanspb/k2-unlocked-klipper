"""A status read that another read or operation overtakes."""
import threading
import unittest
from unittest import mock

import greenlet
import test_cfs_pipeline as pipeline
import test_serial_485 as transport_tests
from extras import box, box_protocol as protocol, serial_485
from extras.print_watch_motion import PrintWatchMotion
from reactor import SelectReactor


class OvertakenReadTests(unittest.TestCase):
    def setUp(self):
        pipeline.CFSPipelineTests.setUp(self)
        del self.box.read_live_state
        self.send = self.controller.cmd_send_data_with_response
        self.controller.cmd_send_data_with_response = self.exchange
        self.on_request = lambda command: None
        self.attempts = 0

    def exchange(self, request, timeout):
        self.on_request(request[3])
        return self.send(request, timeout)

    def start_poll(self):
        """Leave a poll waiting for its buffer reply, as on a busy bus."""
        main = greenlet.getcurrent()
        poll = greenlet.greenlet(self.box._poll)

        def wait(command):
            if (greenlet.getcurrent() is poll
                    and command == protocol.CMD_BUFFER):
                self.on_request = lambda command: None
                main.switch()

        self.on_request = wait
        self.box.next_idle_snapshot = 0.
        poll.switch(20.)
        self.assertFalse(poll.dead)

        def finish(command):
            self.on_request = lambda command: None
            poll.switch()

        self.on_request = finish
        return poll

    def during_reads(self, action):
        """Run action while each foreground read waits for the status."""
        read = self.box.get_filament_sensor_state

        def begin():
            self.attempts += 1
            pending = [1]

            def request(command):
                if command == protocol.CMD_BOX_STATE and pending:
                    pending.pop()
                    action()

            self.on_request = request
            return read()

        self.box.get_filament_sensor_state = begin

    def new_snapshot(self):
        self.box.snapshot = box.replace(self.box.snapshot)

    def test_real_transport_poll_can_overtake_a_foreground_read(self):
        # Real reactor, request and reader workers, frame codec, and
        # BoxDriver; only the serial device and firmware are simulated.
        loop = SelectReactor()
        self.printer.reactor = self.box.reactor = loop
        serial_printer = transport_tests.Printer()
        serial_printer.reactor = loop
        bus = serial_485.Serial_485_Wrapper(
            transport_tests.Config(serial_printer))
        device = transport_tests.SerialDevice()
        self.box.drivers = {1: protocol.BoxDriver(bus, 1)}
        self.box.serial = bus
        self.box.last_rfid_refresh = self.box.last_reconnect = loop.monotonic()
        foreground_started = threading.Event()
        results = {}
        waiting = True

        def finish():
            bus._handle_disconnect()
            loop.end()

        def foreground(_now):
            read_sensor = self.box.get_filament_sensor_state

            def sample():
                foreground_started.set()
                return read_sensor()

            try:
                with mock.patch.object(self.box, 'get_filament_sensor_state',
                                       sample):
                    results['snapshot'] = self.box.read_live_state(
                        include_topology=False)
            except Exception as exc:
                results['error'] = exc
            finally:
                finish()

        def reply(wire):
            nonlocal waiting
            if wire[4] == protocol.CMD_BUFFER and waiting:
                waiting = False
                loop.register_async_callback(foreground)
                if not foreground_started.wait(1.):
                    return
            result = self.send(wire[1:-1], .5)
            if result is not None:
                device.rx.put(result)

        def poll(now):
            bus._handle_connect()
            results['poll'] = self.box._poll(now)

        device.on_write = reply
        loop.register_callback(poll)
        loop.register_callback(lambda _now: finish(),
                               loop.monotonic() + 3.)
        try:
            with mock.patch('serial.Serial', return_value=device):
                loop.run()
        finally:
            loop.finalize()
        self.assertIn('snapshot', results, results)
        self.assertIn('poll', results, results)
        self.assertTrue(results['snapshot'].data_ready)
        self.assertEqual(bus.get_status(0.)['timeouts'], 0)
        self.assertEqual([wire[4] for wire in device.writes],
                         [protocol.CMD_SLOT_MASK, protocol.CMD_BOX_STATE,
                          protocol.CMD_BUFFER, protocol.CMD_BOX_STATE,
                          protocol.CMD_BOX_STATE, protocol.CMD_BUFFER])

    def test_poll_overtakes_the_read_after_a_load(self):
        command = pipeline.CFSPipelineTests.configure_hotend(self)
        engine, polls = self.box.change_engine, []
        reheat = engine._reheat_after_load

        def loaded(*args):
            polls.append(self.start_poll())
            return reheat(*args)

        engine._reheat_after_load = loaded
        engine.change(command, 0, flush=True)
        poll, = polls
        self.assertTrue(poll.dead)
        self.assertIsNone(engine.pending)
        self.assertEqual(self.controller.stages.count(4), 1)
        self.assertEqual(self.box.snapshot.loaded_slot, 0)
        self.assertTrue(self.box.snapshot.tracking)
        self.assertEqual(self.box.operation_depth, 0)

    def test_retry_reads_everything_again(self):
        changes = [self.new_snapshot]

        def overtake():
            if changes:
                changes.pop()()
                # Arrives after the first read sampled the sensor.
                self.controller.sensor = self.controller.path_present = True

        self.during_reads(overtake)
        live = self.box.read_live_state()
        self.assertEqual((live.loaded_slot, live.filament_detected), (0, True))
        self.assertIs(live, self.box.snapshot)
        self.assertEqual(self.attempts, 2)

    def test_retries_are_bounded(self):
        self.during_reads(self.new_snapshot)
        with self.assertRaises(box.StaleBoxRead):
            self.box.read_live_state()
        self.assertEqual(self.attempts, 3)

    def test_distinct_physical_operation_is_not_retried(self):
        main = greenlet.getcurrent()

        def physical_operation():
            with self.box._operation():
                main.switch()

        operation = greenlet.greenlet(physical_operation)
        self.during_reads(lambda: operation.switch())
        try:
            with self.assertRaises(box.StaleBoxRead) as error:
                self.box.read_live_state()
            self.assertNotIsInstance(error.exception, box.NewerBoxState)
            self.assertEqual(self.attempts, 1)
            self.assertEqual(self.box.operation_depth, 1)
        finally:
            operation.switch()
        self.assertEqual(self.box.operation_depth, 0)

    def test_poll_can_sample_during_retry(self):
        polls = []
        samples = []
        self.printer.register_event_handler(
            "box:poll_sample", lambda _box, snap: samples.append(snap))
        sensor = self.box.get_filament_sensor_state

        def overtake():
            if self.attempts == 1:
                self.new_snapshot()
            elif self.attempts == 2:
                self.on_request = lambda _command: None
                with mock.patch.object(self.box, 'get_filament_sensor_state',
                                       sensor):
                    polls.append(self.box._poll(20.))

        self.during_reads(overtake)
        live = self.box.read_live_state()
        self.assertEqual(len(polls), 1)
        self.assertEqual(len(samples), 1)
        self.assertEqual(self.attempts, 3)
        self.assertIs(live, self.box.snapshot)

    def test_diagnostic_retry_does_not_interrupt_motion_telemetry(self):
        motion = PrintWatchMotion(self.printer)
        motion.active = True
        baseline = {"extruder": 20., "encoder": 20.}
        self.box.clog_baseline = baseline

        self.during_reads(lambda: self.new_snapshot()
                          if self.attempts == 1 else None)
        self.box.read_live_state(strict=False)
        self.assertEqual(self.attempts, 2)
        self.assertIs(self.box.clog_baseline, baseline)
        self.assertEqual(motion.generation, 0)
        self.assertEqual(self.box.operation_depth, 0)

    def test_poll_itself_reads_once(self):
        self.during_reads(self.new_snapshot)
        self.box.next_idle_snapshot = 0.
        self.assertEqual(self.box._poll(20.), 20.25)
        self.assertEqual(self.attempts, 1)

    def test_fault_or_new_connection_is_never_retried(self):
        def fault():
            self.box.fault_generation += 1

        def connection():
            self.box._connection_generation += 1

        def not_ready():
            self.box.drivers_ready = False

        def reconnected_unit():
            self.box._box_reconnected(1)

        for change in (fault, connection, not_ready, reconnected_unit):
            for overtaken in (False, True):
                with self.subTest(change=change.__name__, newer=overtaken):
                    self.setUp()

                    def action():
                        self.on_request = lambda command: None
                        change()
                        if overtaken:
                            self.new_snapshot()

                    self.during_reads(action)
                    with self.assertRaises(box.StaleBoxRead):
                        self.box.read_live_state()
                    self.assertEqual(self.attempts, 1)

    def test_original_context_must_remain_current_on_second_attempt(self):
        for field in ('_connection_generation', 'fault_generation',
                      'operation_depth', 'drivers_ready'):
            with self.subTest(field=field):
                self.setUp()

                def change():
                    if self.attempts == 1:
                        self.new_snapshot()
                    else:
                        value = getattr(self.box, field)
                        new = False if field == 'drivers_ready' else value + 1
                        setattr(self.box, field, new)

                self.during_reads(change)
                with self.assertRaises(box.StaleBoxRead):
                    self.box.read_live_state()
                self.assertEqual(self.attempts, 2)

    def test_retry_that_observes_a_fault_publishes_but_does_not_succeed(self):
        self.controller.sensor = self.controller.path_present = True
        self.controller.tracking = True
        self.box._set_tracking_owner(1, 0)
        fault = protocol.STATUS_ODOMETER_STALLED
        original = self.send

        def status(request, timeout):
            if self.attempts == 2 and request[3] == protocol.CMD_BOX_STATE:
                return serial_485.build_485_frame(
                    1, protocol.CMD_BOX_STATE,
                    bytes((32, 55, 0, protocol.BOX_STATE_ERROR, 1, 1)),
                    header_byte=fault)
            return original(request, timeout)

        self.send = status
        generation = self.box.fault_generation
        self.during_reads(lambda: self.new_snapshot()
                          if self.attempts == 1 else None)
        with self.assertRaises(box.StaleBoxRead):
            self.box.read_live_state()
        self.assertEqual(self.attempts, 2)
        self.assertEqual(self.box.fault_generation, generation + 1)
        self.assertEqual(self.box.snapshot.status_code, fault)
        self.assertFalse(self.box.snapshot.tracking)

    def test_retry_remains_available_to_serialized_cancel_cleanup(self):
        self.box.pause_resume.cancel_request_pending = True
        self.during_reads(lambda: self.new_snapshot()
                          if self.attempts == 1 else None)
        self.assertTrue(self.box.read_live_state().data_ready)
        self.assertEqual(self.attempts, 2)

    def test_reconnect_during_read_and_new_read_during_initialization(self):
        main = greenlet.getcurrent()
        reconnect = greenlet.greenlet(self.box._box_reconnected)
        old = self.box._connection_generation
        old_fault = self.box.fault_generation
        sensor = self.box.get_filament_sensor_state
        self.box._initialize_box_rfid = mock.Mock(
            side_effect=lambda *args: main.switch())
        self.box._refresh_rfid_remaining = mock.Mock()

        def readdress():
            self.on_request = lambda _command: None
            reconnect.switch(1)

        self.during_reads(readdress)
        with self.assertRaises(box.StaleBoxRead):
            self.box.read_live_state()
        self.assertFalse(reconnect.dead)
        self.assertEqual(self.attempts, 1)
        try:
            self.assertFalse(self.box.drivers_ready)
            self.assertFalse(self.box.snapshot.data_ready)
            self.assertEqual(self.box._connection_generation, old + 1)
            self.assertEqual(self.box.fault_generation, old_fault + 1)
            for strict in (True, False):
                with self.assertRaises(box.StaleBoxRead):
                    self.box.read_live_state(strict=strict)
            with self.assertRaisesRegex(box.BoxError, 'not ready'):
                self.box.check_operation_abort(old_fault)
            # No second initialization may enter the existing readiness gate.
            self.box._box_reconnected(1)
            self.assertEqual(self.box._connection_generation, old + 1)
            self.assertGreater(self.box._poll(20.), 20.)
        finally:
            reconnect.switch()
        self.assertTrue(reconnect.dead)
        self.assertTrue(self.box.drivers_ready)
        self.assertFalse(self.box.snapshot.data_ready)
        self.box._initialize_box_rfid.assert_called_once()
        with self.assertRaisesRegex(box.BoxError, 'reconnected'):
            self.box.check_operation_abort(old_fault)
        self.on_request = lambda _command: None
        self.box.get_filament_sensor_state = sensor
        self.box.next_idle_snapshot = 0.
        self.box._poll(21.)
        self.assertTrue(self.box.snapshot.data_ready)

    def test_reconnect_during_fault_observation_invalidates_read(self):
        old = self.box._connection_generation
        self.box._initialize_box_rfid = mock.Mock()
        self.box._refresh_rfid_remaining = mock.Mock()
        self.box._observe_fault = lambda *_args: self.box._box_reconnected(1)
        with self.assertRaises(box.StaleBoxRead) as error:
            self.box.read_live_state()
        self.assertNotIsInstance(error.exception, box.NewerBoxState)
        self.assertEqual(self.box._connection_generation, old + 1)
        self.assertFalse(self.box.snapshot.data_ready)

    def test_disconnect_or_shutdown_during_reconnect_never_restores_ready(self):
        for shutdown in (False, True):
            with self.subTest(shutdown=shutdown):
                self.setUp()

                def interrupt(*args):
                    self.assertFalse(self.box.drivers_ready)
                    if shutdown:
                        self.printer.invoke_shutdown("test")
                    else:
                        self.box._invalidate_transport()

                self.box._initialize_box_rfid = mock.Mock(
                    side_effect=interrupt)
                self.box._refresh_rfid_remaining = mock.Mock()
                self.box._box_reconnected(1)
                self.assertFalse(self.box.drivers_ready)
                self.assertFalse(self.box.snapshot.data_ready)
                self.box._refresh_rfid_remaining.assert_not_called()

    def test_rfid_init_error_leaves_status_recovery_available(self):
        self.box._initialize_box_rfid = mock.Mock(
            side_effect=OSError('RFID unavailable'))
        self.box._refresh_rfid_remaining = mock.Mock()
        self.box._box_reconnected(1)
        self.assertTrue(self.box.drivers_ready)
        self.assertFalse(self.box.snapshot.data_ready)
        self.assertTrue(self.box.read_live_state().data_ready)

    def test_reclaim_never_starts_during_an_existing_operation(self):
        self.box.box_misses[1] = box.OFFLINE_POLLS
        self.box.operation_depth = 1
        self.box.address_manager.reclaim = mock.Mock()
        self.box._reconnect_lost_boxes(20.)
        self.box.address_manager.reclaim.assert_not_called()

    def test_reclaim_result_cannot_initialize_after_transport_disconnect(self):
        self.box.box_misses[1] = box.OFFLINE_POLLS
        self.box._homing = lambda: False

        def reclaim(*args, **kwargs):
            self.box._invalidate_transport()
            return 1, ()

        self.box.address_manager.reclaim = mock.Mock(side_effect=reclaim)
        self.box._initialize_box_rfid = mock.Mock()
        self.box._reconnect_lost_boxes(20.)
        self.box._initialize_box_rfid.assert_not_called()
        self.assertFalse(self.box.drivers_ready)
        self.assertIsNone(self.box.serial)

    def test_reclaim_completed_during_operation_invalidates_it(self):
        old_fault = self.box.fault_generation
        old_conn = self.box._connection_generation
        self.box.box_misses[1] = box.OFFLINE_POLLS
        self.box._homing = lambda: False
        self.box._initialize_box_rfid = mock.Mock()
        def reclaim(*args, **kwargs):
            self.box.operation_depth = 1
            return 1, ()

        self.box.address_manager.reclaim = mock.Mock(side_effect=reclaim)
        self.box._reconnect_lost_boxes(20.)
        self.assertEqual(self.box._connection_generation, old_conn + 1)
        self.assertEqual(self.box.fault_generation, old_fault + 1)
        self.box._initialize_box_rfid.assert_called_once()
        with self.assertRaisesRegex(box.BoxError, 'reconnected'):
            self.box.check_operation_abort(old_fault)

    def test_fault_seen_by_an_overtaken_read_is_not_retried(self):
        def observe(address, reply):
            self.box.fault_generation += 1

        def overtake(command):
            if command == protocol.CMD_BUFFER:
                self.new_snapshot()

        self.box._observe_fault = observe
        read = self.box.get_filament_sensor_state

        def begin():
            self.attempts += 1
            self.on_request = overtake
            return read()

        self.box.get_filament_sensor_state = begin
        with self.assertRaises(box.StaleBoxRead):
            self.box.read_live_state()
        self.assertEqual(self.attempts, 1)


if __name__ == '__main__':
    unittest.main()

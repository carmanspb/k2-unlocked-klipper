"""A status read that another read or operation overtakes."""
import unittest
from unittest import mock

import greenlet
import test_cfs_pipeline as pipeline
from extras import box, box_protocol as protocol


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
        for change in (self.new_snapshot, self.enter_operation):
            with self.subTest(change=change.__name__):
                self.attempts = 0
                self.during_reads(change)
                with self.assertRaises(box.StaleBoxRead):
                    self.box.read_live_state()
                self.assertEqual(self.attempts, 3)
                self.setUp()

    def enter_operation(self):
        self.box.operation_depth += 1

    def test_operation_change_is_retried(self):
        changes = [1]
        self.during_reads(lambda: changes and self.enter_operation()
                          or changes.clear())
        self.assertEqual(self.box.read_live_state().loaded_slot, -1)
        self.assertEqual(self.attempts, 2)

    def test_poll_stays_out_of_the_retry(self):
        polls = []

        def overtake():
            if self.attempts == 1:
                self.new_snapshot()
            else:
                polls.append(self.box._poll(20.))

        self.during_reads(overtake)
        self.box.read_live_state()
        self.assertEqual(polls, [20.25])
        self.assertEqual(self.attempts, 2)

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

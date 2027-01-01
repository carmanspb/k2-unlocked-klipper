# Real reactor tests for delayed runout competing with job cancellation.
# This file may be distributed under the terms of the GNU GPLv3 license.
from types import SimpleNamespace
import unittest

import test_print_cancellation
from extras.filament_switch_sensor import RunoutHelper
from extras.box import Box


class RunoutCancellationTests(unittest.TestCase):
    def run_case(self, cancel_after, restart=False):
        fixture = test_print_cancellation.CancelIntegrationTest()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        loop, sd = fixture.loop, fixture.sd
        stats, pause, gcode = fixture.stats, fixture.pause, fixture.gcode
        with open(fixture.path, 'w') as output:
            output.write('G1 X1\nG1 X2\n')
        section = 'filament_switch_sensor filament_sensor'
        fixture.parser.read_dict({section: {
            'runout_gcode': 'BOX_RUNOUT_CHECK', 'pause_delay': '.12'}})
        fixture.printer.objects['idle_timeout'] = SimpleNamespace(
            get_status=lambda now: {'state': 'Printing'})
        sensor = RunoutHelper(fixture.config(section))
        sensor.filament_present = True
        sensor.min_event_systime = 0.
        gcode.register_command('BOX_RUNOUT_CHECK',
                               lambda cmd: fixture.events.append('runout'))
        gcode.register_command('M400', lambda cmd: None)

        first_move = True

        def move(command):
            nonlocal first_move
            if not first_move:
                return
            first_move = False
            now = loop.monotonic()
            loop.register_callback(
                lambda then: sensor.note_filament_present(then, False),
                now + .005)
            loop.register_callback(fixture.request, now + cancel_after)
            if restart:
                loop.register_callback(
                    lambda then: gcode.run_script(
                        'SDCARD_PRINT_FILE FILENAME=print.gcode'),
                    now + .08)
            loop.pause(now + .02)

        gcode.register_command('G1', move)
        loop.register_callback(lambda now: gcode.run_script(
            'SDCARD_PRINT_FILE FILENAME=print.gcode'))
        loop.register_callback(lambda now: loop.end(),
                               loop.monotonic() + .4)
        try:
            loop.run()
            self.assertEqual(stats.state,
                             'complete' if restart else 'cancelled',
                             fixture.events)
            self.assertFalse(pause.is_paused, fixture.events)
            expected = int(cancel_after > sensor.pause_delay)
            self.assertEqual(fixture.events.count('runout'), expected)
            self.assertEqual(fixture.events.count('save'), expected)
            self.assertIn('heaters_off', fixture.events)
            self.assertIsNone(sd.current_file)
            self.assertLess(sensor.min_event_systime, loop.NEVER)
        finally:
            fixture.printer.send_event('klippy:disconnect')
            loop.finalize()

    def run_cfs_case(self, distance, feature):
        fixture = test_print_cancellation.CancelIntegrationTest()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        loop, sd = fixture.loop, fixture.sd
        printer, stats, pause, gcode = (
            fixture.printer, fixture.stats, fixture.pause, fixture.gcode)
        with open(fixture.path, 'w') as output:
            output.write(';TYPE:%s\nG1 X1\nG1 X2\n' % feature)
        section = 'filament_switch_sensor filament_sensor'
        fixture.parser.read_dict({section: {
            'runout_gcode': 'BOX_RUNOUT_CHECK', 'pause_delay': '.12'}})
        printer.objects['idle_timeout'] = SimpleNamespace(
            get_status=lambda now: {'state': 'Printing'})
        sensor = RunoutHelper(fixture.config(section))
        sensor.filament_present = True
        sensor.min_event_systime = 0.
        printer.objects[section] = SimpleNamespace(runout_helper=sensor)
        owner = Box.__new__(Box)
        owner.printer, owner.reactor, owner.gcode = printer, loop, gcode
        owner.pause_resume = pause
        owner.drivers = {1: None}
        owner.store = SimpleNamespace(setting=lambda name: 0)
        owner.runout_defer_distance = distance
        owner.runout_defer_active = owner._sensor_runout_taken = False
        owner._sensor_runout_cfs = False
        owner._deferred_runout_handler = owner._deferred_runout_origin = None
        owner.runout_feature = owner._runout_observer_helper = None
        owner.runout_defer_timer = loop.register_timer(
            owner._poll_deferred_runout)
        owner._executed_extrusion = lambda now=None: 0.
        owner._printhead_cleared = lambda: None
        engine = owner.change_engine = SimpleNamespace(
            pending=None, _is_print_active=lambda: stats.state == 'printing',
            _is_print_paused=lambda: pause.is_paused)

        def runout(command):
            fixture.events.append('runout')
            engine.pending = SimpleNamespace(runout_recovery=True)
            loop.pause(loop.monotonic() + .03)
            engine.pending = None
            return True
        engine.runout = runout
        printer.register_event_handler('filament:runout',
                                       owner._handle_filament_runout)
        owner._install_runout_source_observer(loop.monotonic())
        gcode.register_command('BOX_RUNOUT_CHECK', owner.cmd_runout)
        gcode.register_command('M400', lambda cmd: None)
        first_move = True

        def move(command):
            nonlocal first_move
            if not first_move:
                return
            first_move = False
            now = loop.monotonic()
            loop.register_callback(
                lambda then: sensor.note_filament_present(then, False),
                now + .005)
            loop.pause(now + .02)

        gcode.register_command('G1', move)
        loop.register_callback(lambda now: gcode.run_script(
            'SDCARD_PRINT_FILE FILENAME=print.gcode'))
        loop.register_callback(lambda now: loop.end(),
                               loop.monotonic() + .5)
        try:
            loop.run()
            self.assertEqual(stats.state, 'complete', fixture.events)
            self.assertEqual(fixture.events.count('runout'), 1)
            self.assertNotIn('paused', fixture.events)
            self.assertNotIn('save', fixture.events)
            self.assertFalse(pause.is_paused)
            self.assertLess(sensor.min_event_systime, loop.NEVER)
        finally:
            printer.send_event('klippy:disconnect')
            loop.finalize()

    def test_cfs_immediate_runout_continues_without_stock_pause(self):
        self.run_cfs_case(0., 'Outer wall')

    def test_zero_distance_sparse_runout_never_duplicates_or_pauses(self):
        self.run_cfs_case(0., 'Sparse infill')

    def test_cfs_sparse_infill_runout_continues_without_stock_pause(self):
        self.run_cfs_case(50., 'Sparse infill')

    def test_runout_delay_does_not_pause_cancelled_job(self):
        self.run_case(.04)

    def test_runout_delay_does_not_pause_same_filename_next_job(self):
        self.run_case(.04, restart=True)

    def test_normal_runout_pause_and_refill_precede_later_cancel(self):
        self.run_case(.25)

# Real reactor tests for delayed runout competing with job cancellation.
# This file may be distributed under the terms of the GNU GPLv3 license.
from types import SimpleNamespace
import unittest

import test_print_cancellation
from extras.filament_switch_sensor import RunoutHelper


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

    def test_runout_delay_does_not_pause_cancelled_job(self):
        self.run_case(.04)

    def test_runout_delay_does_not_pause_same_filename_next_job(self):
        self.run_case(.04, restart=True)

    def test_normal_runout_pause_and_refill_precede_later_cancel(self):
        self.run_case(.25)

# This file may be distributed under the terms of the GNU GPLv3 license.
"""Exercise the precise-Z entries with synthetic, never production, pads."""
import os
from pathlib import Path
import unittest
from unittest import mock

import test_prtouch
from extras import extended_zone_transform
from configfile import ConfigFileReader, ConfigWrapper
from gcode import GCodeCommand, CommandError


class PadTests(unittest.TestCase):
    def setUp(self):
        self.build(175)

    def fixture(self, center, scanner):
        fixture = test_prtouch.PRTouchTests()
        model = 'k2-plus.cfg' if center == 175 else 'k2-pro.cfg'
        # Run against an installed Config layout when provided. The fork's
        # examples carry the same nozzle geometry but older service limits.
        installed = os.environ.get('K2_CONFIG_DIR')
        root = Path(installed) if installed else (
            Path(__file__).resolve().parents[2] / 'config/k2')
        path = root / model
        if installed and not path.exists():
            path = root / ('K2Plus.cfg' if center == 175 else 'K2Pro.cfg')
        path = str(path)
        reader = ConfigFileReader()
        data = reader.read_config_file(path)
        scanner_path = root / ('cartographer-' + Path(path).name)
        if scanner and scanner_path.exists():
            data += '\n[include %s]\n' % scanner_path.name
        profile = reader.build_fileconfig_with_includes(data, path)
        if not installed:
            profile.set('prtouch', 'auto_scrub', 'True')
        if scanner and not scanner_path.exists():
            profile.set('bed_mesh', 'mesh_max',
                        '335,334' if center == 175 else '285,274')

        def configure(printer, unused, tracking, section):
            config = ConfigWrapper(printer, profile, tracking, section)
            zone = extended_zone_transform.ExtendedZoneTransform(
                config.getsection('extended_zone_transform'))
            printer.load_object = lambda cfg, name: zone
            return config

        with mock.patch.object(test_prtouch, 'ConfigWrapper', configure):
            fixture.build(primary=True)
        return fixture

    def build(self, center, scanner=False):
        fixture = self.fixture(center, scanner)
        self.probe = p = fixture.wrapper
        self.printer = printer = fixture.printer
        self.events = []
        self.drops = [0.1, 0.]
        self.taps = 0
        self.position = [center - 4., center, 5., 0.]
        self.origin = list(self.position)
        self.tool = t = printer.objects['toolhead']
        t.get_position.side_effect = lambda: list(self.position)
        t.manual_move.side_effect = self.move
        t.get_status.return_value = {'homed_axes': 'xyz'}
        t.Coord = tuple
        t.kin = t.get_kinematics()
        t.kin.get_status.return_value = t.get_status.return_value
        self.assertTrue(p.auto_scrub)
        self.assertEqual(tuple(p.home_xy), (center, center))
        p._managed_home = mock.Mock(side_effect=lambda *a, **kw:
                                    self.events.append('final'))
        printer.gcode.create_gcode_command.side_effect = self.command
        printer.gcode.run_script_from_command.side_effect = self.run_script
        printer.objects['k2_homing_sequence'] = mock.Mock(
            clearance=5., probe_max_temperature=150.)
        printer.objects['k2_print_warmup'] = mock.Mock(
            max_chamber_target=60., warmup=mock.Mock(
                side_effect=lambda *args: args[-1](lambda: None)))
        fixture.heater.lookup_heater.return_value.get_temp.return_value = (
            140., 140.)
        zone = p._extended_zone
        zone.toolhead = t
        size = center * 2
        t.kin.limits = [(-4., size + 2), (-6., zone.standard_y_max),
                        (-3., size)]
        t.kin.axes_max = (size + 2, zone.standard_y_max, size)
        self.pad_y = 354.5 if center == 175 else 306.
        self.contacts = []
        p.probing_move = mock.Mock(side_effect=self.contact)

    def move(self, point, speed):
        for axis, value in enumerate(point):
            if value is not None:
                self.position[axis] = value
        x, y, z = self.position[:3]
        zone = self.probe._extended_zone
        self.assertGreaterEqual(z, -3)
        self.assertLessEqual(y, zone.extended_y_max)
        if y > self.probe.home_xy[0] * 2:
            self.assertTrue(zone.safe_x_min <= x <= zone.safe_x_max)
        if speed == self.probe.scrub_speed:
            self.events.append(('stroke', x, y))

    def contact(self, target, speed, gcmd):
        self.assertEqual(target[2], -3.)
        self.assertEqual(gcmd.get_command(), 'PRTOUCH_SCRUB_PROBE')
        self.events.append('tap')
        self.taps += 1
        x, y = self.position[:2]
        # A tilted bare plate can put the flat side below the recess.
        z = .002 * (x - 150.) + .001 * (y - 300.)
        self.contacts.append((x, y))
        if y == self.pad_y:
            z -= self.drops[int(x < self.probe.home_xy[0])]
        self.position[2] = z
        return [x, y, z]

    def command(self, name, line, params):
        return GCodeCommand(self.printer.gcode, name, line, params, False)

    def run_script(self, line):
        self.events.append(line)
        if line == 'HOME_Z_PRECISE CLEAN=0':
            self.invoke('HOME_Z_PRECISE', CLEAN='0')

    def invoke(self, name='PREPARE_PRINT_Z', **params):
        if name == 'PREPARE_PRINT_Z':
            params['BED_TEMP'] = '60'
        cmd = self.command(name, name, params)
        getattr(self.probe, 'cmd_' + name)(cmd)

    def strokes(self):
        return [e for e in self.events if isinstance(e, tuple)]

    def test_print_both_orientations_and_models(self):
        for center in (150, 175):
            for side in (0, 1):
                self.build(center)
                self.drops = [0., .1] if side else [.1, 0.]
                self.invoke()
                self.assertEqual(self.taps, 42)
                lines = ([(187.5, 198., 208.5), (142., 152., 162.)]
                         if center == 175 else
                         [(162.5, 170., 177.5), (126.5, 130., 133.5)])
                self.assertEqual({x for x, y in self.contacts
                                  if y == self.pad_y}, set(sum(lines, ())))
                left, middle, right = lines[side]
                self.assertEqual(self.strokes(), [
                    ('stroke', x, self.pad_y) for x in
                    (middle, right, middle, left)])
                first = self.events.index('tap')
                self.assertEqual(self.events[first-1],
                                 'NOZZLE_CLEAN RETURN=0 SCRUB=0')
                self.assertEqual(self.events[first+42:first+46], self.strokes())
                self.assertEqual(self.events[-3:], [
                    'HOME_Z_PRECISE CLEAN=0', 'final', 'M104 S140'])

    def test_commissioning_and_standalone_scan(self):
        self.build(175, scanner=True)
        self.invoke('HOME_Z_PRECISE', CURRENT_XY='1', CLEAN='1',
                    SCAN_REFERENCE='1')
        self.assertEqual(self.position, self.origin)
        self.assertEqual(len(self.strokes()), 4)
        self.assertEqual(self.events[-2], 'final')
        self.events.clear()
        self.printer.objects['z_tilt'] = mock.Mock()
        self.invoke('PREPARE_Z', SCAN_REFERENCE='1')
        self.assertLess(self.events.index('Z_TILT_ADJUST_BASE SAMPLES=3'),
                        self.events.index('tap'))
        self.assertEqual(len(self.strokes()), 4)

    def test_standalone_tilt_checks_pad_before_final_reference(self):
        for drops in ([.1, 0.], [0., .1], [0., 0.]):
            self.build(175)
            self.drops = drops
            self.printer.objects['z_tilt'] = mock.Mock()
            self.invoke('PREPARE_Z', TILT='1', SAMPLES='4')
            tilt = self.events.index('Z_TILT_ADJUST_BASE SAMPLES=4')
            first = self.events.index('tap')
            final = self.events.index('HOME_Z_PRECISE CLEAN=0')
            self.assertLess(tilt, first)
            self.assertLess(first, final)
            self.assertEqual(self.taps, 42 if any(drops) else 36)
            self.assertEqual(len(self.strokes()), 4 if any(drops) else 0)
            self.assertEqual(self.events.count('final'), 1)

    def test_print_tilt_checks_pad_only_once(self):
        for scan_reference in ('0', '1'):
            self.build(175)
            self.printer.objects['z_tilt'] = mock.Mock()
            self.invoke(TILT='1', SCAN_REFERENCE=scan_reference)
            self.assertLess(
                self.events.index('Z_TILT_ADJUST_BASE SAMPLES=3'),
                self.events.index('tap'))
            self.assertEqual(self.taps, 42)
            self.assertEqual(len(self.strokes()), 4)
            self.assertEqual(self.events.count('final'), 1)
            self.assertFalse(any(
                isinstance(event, str) and event.startswith('Z_TILT_ADJUST ')
                for event in self.events))

    def test_tilt_failure_does_not_probe_pad_or_set_reference(self):
        self.printer.objects['z_tilt'] = mock.Mock()

        def fail_tilt(line):
            if line.startswith('Z_TILT_ADJUST_BASE '):
                raise CommandError('tilt failed')
            self.run_script(line)

        self.printer.gcode.run_script_from_command.side_effect = fail_tilt
        with self.assertRaisesRegex(CommandError, 'tilt failed'):
            self.invoke('PREPARE_Z', TILT='1')
        self.assertFalse(self.taps)
        self.assertNotIn('final', self.events)
        self.assertEqual(self.events[-1], 'M104 S140')

    def test_explicit_no_tilt_skips_pad_unless_scan_requested(self):
        self.printer.objects['z_tilt'] = mock.Mock()
        self.invoke('PREPARE_Z', TILT='0')
        self.assertFalse(self.taps)
        self.events.clear()
        self.invoke('PREPARE_Z', TILT='0', SCAN_REFERENCE='1')
        self.assertFalse(any(
            isinstance(event, str) and event.startswith('Z_TILT_ADJUST_BASE ')
            for event in self.events))
        self.assertEqual(self.taps, 42)
        self.assertEqual(self.events.count('final'), 1)

    def test_disabled_auto_scrub_skips_standalone_tilt(self):
        self.printer.objects['z_tilt'] = mock.Mock()
        self.probe.auto_scrub = False
        self.invoke('PREPARE_Z', TILT='1')
        self.assertIn('Z_TILT_ADJUST_BASE SAMPLES=3', self.events)
        self.assertIn('final', self.events)
        self.assertFalse(self.taps)

    def test_other_entries_and_missing_route(self):
        self.invoke('PREPARE_Z')
        self.invoke('HOME_Z_PRECISE', CURRENT_XY='1')
        self.invoke('HOME_Z_PRECISE', CURRENT_XY='1', CLEAN='0',
                    SCAN_REFERENCE='1')
        self.probe.auto_scrub = False
        self.invoke()
        self.probe.auto_scrub = True
        self.probe._extended_zone = None
        self.invoke()
        self.assertEqual(self.events.count('final'), 5)
        self.assertFalse(self.taps)

    def test_conflicting_reach_skips_both_before_any_tap(self):
        for center in (150, 175):
            self.build(center)
            self.probe._extended_zone.safe_x_min = center
            self.invoke()
            self.assertFalse(self.taps)
            self.assertIn('final', self.events)

    def test_inaccessible_y_and_z_do_not_leave_chute_path(self):
        self.probe._extended_zone.extended_y_max = 354.
        self.invoke()
        self.probe._extended_zone.extended_y_max = 380.
        self.tool.kin.limits[2] = (-2., 350.)
        self.invoke()
        self.assertEqual(self.events.count('NOZZLE_CLEAN RETURN=0'), 2)
        self.assertEqual(self.events.count('final'), 2)
        self.assertFalse(self.contacts)
        self.assertFalse(self.strokes())

    def test_scan_reference_rows_and_bare_plate(self):
        for center, near, y in ((175, 334, 354.5), (150, 274, 306)):
            self.build(center, scanner=True)
            self.drops = [0., 0.]
            self.invoke('PREPARE_Z', SCAN_REFERENCE='1')
            self.assertEqual({v for x, v in self.contacts},
                             {near, 2 * near - y, y})
            self.assertEqual(self.taps, 36)
            self.assertFalse(self.strokes())
            self.assertIn('final', self.events)

    def test_no_reuse_after_flip_or_inconclusive_readings(self):
        self.invoke()
        self.assertEqual(len(self.strokes()), 4)
        for drops in ([0., 0.], [.1, .1], [-.1, 0.], [.1, -.1],
                      [.1, .03], [.6, 0.], [float('nan'), 0.]):
            self.events.clear()
            self.drops = drops
            self.invoke()
            self.assertIn('tap', self.events)
            self.assertFalse(self.strokes())
            self.assertIn('final', self.events)
        self.drops = [0., .1]
        self.invoke()
        self.assertEqual(self.strokes()[-1][1], 142.)

    def test_noise_and_stale_results(self):
        for bad in ((2,), (15, 16), (1, 2), (37, 38)):
            self.events.clear()
            self.taps = 0

            def read(*args):
                result = self.contact(*args)
                if self.taps in bad:
                    result[2] += .05
                return result

            self.probe.probing_move.side_effect = read
            self.invoke()
            self.assertFalse(self.strokes())
            self.assertIn('final', self.events)

    def test_confirmation_must_still_clear_the_noise_bound(self):
        self.drops = [.045, 0.]

        def drift(*args):
            if self.taps == 36:
                self.drops = [.037, 0.]
            return self.contact(*args)

        self.probe.probing_move.side_effect = drift
        self.invoke()
        self.assertEqual(self.taps, 42)
        self.assertFalse(self.strokes())
        self.assertIn('final', self.events)

    def test_thermal_and_motion_errors_abort_before_final_contact(self):
        heater = self.printer.objects['heaters'].lookup_heater.return_value
        heater.get_temp.side_effect = [(140., 140.)] * 3 + [(151., 140.)]
        with self.assertRaisesRegex(CommandError, 'Cool'):
            self.invoke()
        heater.get_temp.side_effect = None
        self.tool.manual_move.side_effect = RuntimeError('motion fault')
        with self.assertRaisesRegex(RuntimeError, 'motion fault'):
            self.invoke()
        self.assertNotIn('final', self.events)
        self.assertFalse(self.strokes())

    def test_faults_propagate_and_restore_temperature(self):
        self.probe.probing_move.side_effect = RuntimeError('no trigger')
        with self.assertRaisesRegex(RuntimeError, 'no trigger'):
            self.invoke()
        self.assertEqual(self.events[-1], 'M104 S140')
        self.assertNotIn('final', self.events)
        self.assertFalse(self.strokes())
        self.printer.objects['pause_resume'].is_paused = True
        with self.assertRaisesRegex(CommandError, 'paused'):
            self.invoke()
        self.probe.probing_move.assert_called_once()
        self.printer.objects['pause_resume'].is_paused = False
        self.probe.probing_move.side_effect = self.contact
        self.drops = [0., 0.]
        self.invoke()
        self.assertEqual(self.taps, 36)
        self.assertFalse(self.strokes())
        self.assertIn('final', self.events)

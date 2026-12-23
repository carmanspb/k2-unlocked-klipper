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

    def fixture(self, center, side):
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
        profile = reader.build_fileconfig_with_includes(data, path)
        if not installed:
            profile.set('prtouch', 'auto_scrub', 'True')
        if side is not None:
            profile.set('prtouch', 'scrub_pad_side', side)

        def configure(printer, unused, tracking, section):
            config = ConfigWrapper(printer, profile, tracking, section)
            zone = extended_zone_transform.ExtendedZoneTransform(
                config.getsection('extended_zone_transform'))
            printer.load_object = lambda cfg, name: zone
            return config

        with mock.patch.object(test_prtouch, 'ConfigWrapper', configure):
            fixture.build(primary=True)
        return fixture

    def build(self, center, side=None):
        fixture = self.fixture(center, side)
        self.probe = p = fixture.wrapper
        self.printer = printer = fixture.printer
        self.events = []
        self.moves = []
        self.motion = []
        self.position = [center - 4., center, 5., 0.]
        self.origin = list(self.position)
        self.tool = t = printer.objects['toolhead']
        t.get_position.side_effect = lambda: list(self.position)
        t.manual_move.side_effect = self.move
        t.wait_moves.side_effect = lambda: self.motion.append(
            ('wait', tuple(self.position[:3])))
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
        self.moves.append((x, y, z))
        self.motion.append(('move', (x, y, z)))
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
        x, y = self.position[:2]
        z = .002 * (x - 150.) + .001 * (y - 300.)
        self.contacts.append((x, y))
        self.position[2] = z
        self.contact_move_index = len(self.moves)
        self.contact_z = z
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

    def test_uses_only_the_configured_pad_and_mirrors_the_wipe(self):
        for center, pad_x, half_width in ((175, 198., 15.), (150, 170., 7.)):
            for side in (None, 'left'):
                with self.subTest(center=center, side=side):
                    self.build(center, side)
                    self.assertEqual(self.probe.scrub_pad_side, side or 'right')
                    self.invoke()
                    x = pad_x if side is None else 2 * center - pad_x
                    left, right = x - half_width, x + half_width
                    self.assertEqual(self.contacts, [(x, self.pad_y)])
                    self.assertEqual(self.strokes(), [
                        ('stroke', at, self.pad_y)
                        for at in (left,) + (right, left) * 3])
                    wipe_z = self.contact_z - self.probe.scrub_depth
                    self.assertEqual(self.moves[self.contact_move_index],
                                     (x, self.pad_y, wipe_z))
                    self.assertEqual(self.motion[-4:], [
                        ('move', (left, self.pad_y, 5.)),
                        ('wait', (left, self.pad_y, 5.)),
                        ('move', tuple(self.origin[:3])),
                        ('wait', tuple(self.origin[:3]))])
                    self.assertEqual(self.events[-3:], [
                        'HOME_Z_PRECISE CLEAN=0', 'final', 'M104 S140'])
                    self.printer.gcode.respond_info.assert_any_call(
                        'Wiping the nozzle on the rear %s pad.'
                        % (side or 'right'))
                    self.printer.gcode.respond_info.assert_any_call(
                        'Rear pad wipe complete.')

    def test_standalone_tilt_and_scan_wipe_once_before_reference(self):
        for command, params in (
                ('PREPARE_Z', {'TILT': '1', 'SAMPLES': '4'}),
                ('PREPARE_Z', {'TILT': '0', 'SCAN_REFERENCE': '1'}),
                ('PREPARE_PRINT_Z', {'TILT': '1', 'SCAN_REFERENCE': '1'}),
                ('HOME_Z_PRECISE', {'CURRENT_XY': '1', 'CLEAN': '1',
                                    'SCAN_REFERENCE': '1'})):
            with self.subTest(command=command, params=params):
                self.build(175)
                self.printer.objects['z_tilt'] = mock.Mock()
                self.invoke(command, **params)
                self.assertEqual(len(self.contacts), 1)
                self.assertEqual(len(self.strokes()), 7)
                self.assertEqual(self.events.count('final'), 1)
                if params.get('TILT') == '1':
                    tilt = 'Z_TILT_ADJUST_BASE SAMPLES=' + params.get(
                        'SAMPLES', '3')
                    self.assertLess(self.events.index(tilt),
                                    self.events.index('tap'))
                self.assertLess(self.events.index(self.strokes()[-1]),
                                self.events.index('final'))

    def test_disabled_auto_scrub_and_plain_preparation_skip_the_pad(self):
        self.invoke('PREPARE_Z', TILT='0')
        self.assertFalse(self.contacts)
        self.probe.auto_scrub = False
        self.invoke('PREPARE_PRINT_Z')
        self.assertFalse(self.contacts)
        self.assertFalse(self.strokes())

    def test_manual_scrub_uses_only_selected_pad_with_auto_scrub_off(self):
        self.build(175, 'left')
        self.probe.auto_scrub = False
        self.invoke('PRTOUCH_SCRUB')
        self.assertEqual(self.contacts, [(152., self.pad_y)])
        self.assertEqual(len(self.strokes()), 7)
        self.assertEqual(self.position, self.origin)
        self.assertNotIn('final', self.events)

    def test_manual_scrub_works_without_k2_homing_sequence(self):
        del self.printer.objects['k2_homing_sequence']
        self.invoke('PRTOUCH_SCRUB')
        self.assertEqual(len(self.contacts), 1)
        self.assertEqual(len(self.strokes()), 7)

    def test_manual_scrub_keeps_starting_height_until_reaching_pad(self):
        self.position[2] = 100.
        start = tuple(self.position[:3])
        self.invoke('PRTOUCH_SCRUB')
        first_descent = next(i for i, move in enumerate(self.moves)
                             if move[2] < start[2])
        self.assertEqual(self.moves[first_descent][:2], self.contacts[0])
        self.assertEqual(self.moves[-2], (183., self.pad_y, start[2]))
        self.assertEqual(self.moves[-1], start)

    def test_failed_exit_lift_prevents_travel_across_the_bed(self):
        def move(point, speed):
            if self.strokes() and point[2] >= self.origin[2]:
                raise CommandError('exit lift failed')
            self.move(point, speed)

        self.tool.manual_move.side_effect = move
        with self.assertRaisesRegex(CommandError, 'exit lift failed'):
            self.invoke()
        self.assertEqual(len(self.strokes()), 7)
        self.assertEqual(self.position[:2], [183., self.pad_y])
        self.assertNotIn('final', self.events)

    def test_invalid_routes_never_probe_the_pad(self):
        for bound in ('corridor', 'extension', 'z'):
            with self.subTest(bound=bound):
                self.build(175, 'left')
                zone = self.probe._extended_zone
                if bound == 'corridor':
                    zone.safe_x_min = 161.
                elif bound == 'extension':
                    zone.extended_y_max = 352.
                else:
                    self.tool.kin.limits[2] = (0., 350.)
                self.invoke()
                self.assertFalse(self.contacts)
                self.assertFalse(self.strokes())
                self.assertIn('final', self.events)

    def test_shortens_strokes_to_fit_safe_corridor(self):
        self.probe._extended_zone.safe_x_min = 148.
        self.invoke()
        self.assertEqual(self.contacts, [(198., self.pad_y)])
        self.assertEqual({stroke[1] for stroke in self.strokes()}, {194., 202.})

    def test_height_and_motion_faults_prevent_wipe_and_final_contact(self):
        for fault in ('height', 'limits', 'probe', 'temperature', 'motion'):
            with self.subTest(fault=fault):
                self.build(175)
                if fault in ('height', 'limits'):
                    def contact(*args):
                        result = self.contact(*args)
                        if fault == 'height':
                            result[2] = -2.99
                        else:
                            self.tool.kin.limits[0] = (0., 200.)
                        return result
                    self.probe.probing_move.side_effect = contact
                elif fault == 'probe':
                    self.probe.probing_move.side_effect = RuntimeError(
                        'no trigger')
                elif fault == 'temperature':
                    heater = self.printer.objects['heaters']
                    heater.lookup_heater.return_value.get_temp.side_effect = (
                        [(140., 140.)] * 3 + [(151., 140.)])
                else:
                    self.tool.manual_move.side_effect = RuntimeError(
                        'motion fault')
                with self.assertRaises((CommandError, RuntimeError)):
                    self.invoke()
                self.assertFalse(self.strokes())
                self.assertNotIn('final', self.events)

    def test_tilt_failure_prevents_pad_motion(self):
        self.printer.objects['z_tilt'] = mock.Mock()

        def fail_tilt(line):
            if line.startswith('Z_TILT_ADJUST_BASE '):
                raise CommandError('tilt failed')
            self.run_script(line)

        self.printer.gcode.run_script_from_command.side_effect = fail_tilt
        with self.assertRaisesRegex(CommandError, 'tilt failed'):
            self.invoke('PREPARE_Z', TILT='1')
        self.assertFalse(self.contacts)
        self.assertNotIn('final', self.events)
        self.assertEqual(self.events[-1], 'M104 S140')

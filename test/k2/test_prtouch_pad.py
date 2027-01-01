# This file may be distributed under the terms of the GNU GPLv3 license.
"""Exercise the precise-Z entries with synthetic, never production, pads."""
import os
from pathlib import Path
import unittest
from unittest import mock

import test_prtouch
from extras import extended_zone_transform
from extras.display_status import DisplayStatus
from test_thermal_supervision import config_for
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
            clearance=5., travel_clearance=30., center_height=30.,
            xy_service_speed=120.,
            z_service_speed=5., probe_max_temperature=150.)
        printer.objects['k2_print_warmup'] = mock.Mock(
            max_chamber_target=60., warmup=mock.Mock(
                side_effect=lambda *args, **kwargs: args[-1](lambda: None)))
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

    def test_automatic_pad_activity_clears_after_success_or_failure(self):
        for fail in (False, True):
            with self.subTest(fail=fail):
                self.build(175)
                display = DisplayStatus(config_for(self.printer,
                                                    'display_status'))
                self.printer.objects['display_status'] = display
                self.printer.objects['box'].get_activity.return_value = None

                def contact(*args):
                    self.assertEqual((display.get_status(0.)['activity']
                                      or {}).get('phase'),
                                     'cleaning_nozzle')
                    if fail:
                        raise CommandError('pad contact failed')
                    return self.contact(*args)

                self.probe.probing_move.side_effect = contact
                if fail:
                    with self.assertRaisesRegex(CommandError,
                                                'pad contact failed'):
                        self.invoke()
                    self.assertNotIn('final', self.events)
                else:
                    self.invoke()
                    self.assertIn('final', self.events)
                self.assertIsNone(display.get_status(0.)['activity'])

    def route_cleaning(self):
        box = self.printer.objects['box']
        box.service_zone = self.probe._extended_zone
        box.travel_velocity = 1800.

        def run(line):
            if line.startswith('M190 '):
                reactor = self.probe.reactor
                reactor.pause(reactor.monotonic() + 1.)
            if line == 'BOX_GO_TO_WASTEBIN':
                zone = self.probe._extended_zone
                zone.manual_move(
                    [(zone.safe_x_min + zone.safe_x_max) / 2.,
                     zone.extended_y_max - 1., None], 30.)
            self.run_script(line)

        self.printer.gcode.run_script_from_command.side_effect = run

    def test_print_start_goes_from_wastebin_to_pad_before_center(self):
        for center in (175, 150):
            for side in ('right', 'left'):
                for tilt in ('absent', 'reused'):
                    with self.subTest(center=center, side=side, tilt=tilt):
                        self.build(center, side)
                        self.route_cleaning()
                        if tilt == 'reused':
                            self.printer.objects['z_tilt'] = mock.Mock(
                                z_status=mock.Mock(applied=True))
                        self.invoke()
                        before_pad = self.moves[:self.contact_move_index]
                        self.assertNotIn((center, center, 5.), before_pad)
                        self.assertEqual(self.position[:2], [center, center])
                        self.assertEqual(len(self.contacts), 1)
                        self.assertEqual(self.events.count('final'), 1)

    def test_fresh_print_tilt_uses_scratched_nozzle_without_center_detour(self):
        for params in ({}, {'TILT': '1'}):
            with self.subTest(params=params):
                self.build(175)
                self.route_cleaning()
                self.printer.objects['z_tilt'] = mock.Mock(
                    z_status=mock.Mock(applied=bool(params)))
                run = self.printer.gcode.run_script_from_command.side_effect

                def tilt(line):
                    if line.startswith('Z_TILT_ADJUST_BASE '):
                        self.assertEqual(self.position[:2], [175., 175.])
                        self.move([100., 200., 5.], 30.)
                    run(line)

                self.printer.gcode.run_script_from_command.side_effect = tilt
                self.invoke(**params)
                self.assertLess(
                    self.events.index(self.strokes()[-1]),
                    self.events.index('Z_TILT_ADJUST_BASE SAMPLES=3'))
                self.assertNotIn((175., 175., 5.),
                                 self.moves[:self.contact_move_index])
                self.assertEqual(self.events.count('final'), 1)

    def test_print_start_routes_to_center_when_pad_is_unavailable(self):
        for reason in ('disabled', 'secondary', 'invalid', 'no_sequence'):
            with self.subTest(reason=reason):
                self.build(175)
                self.route_cleaning()
                if reason == 'disabled':
                    self.probe.auto_scrub = False
                elif reason == 'secondary':
                    self.probe.register_as_probe = False
                elif reason == 'invalid':
                    self.probe.scrub_y_max = 500.
                else:
                    del self.printer.objects['k2_homing_sequence']
                self.invoke()
                self.assertFalse(self.contacts)
                self.assertEqual(self.position[:2], [175., 175.])
                self.assertEqual(self.events.count('final'), 1)

    def test_motor_off_during_soak_prevents_tilt_reuse(self):
        self.route_cleaning()
        status = mock.Mock(applied=True)
        self.printer.objects['z_tilt'] = mock.Mock(z_status=status)

        def warmup(*args, **kwargs):
            def finish():
                status.applied = False
            args[-1](finish)

        self.printer.objects['k2_print_warmup'].warmup.side_effect = warmup
        self.invoke()
        self.assertIn('Z_TILT_ADJUST_BASE SAMPLES=3', self.events)

    def test_standalone_bed_wait_and_clean_finish_before_pad_and_tilt(self):
        self.route_cleaning()
        self.printer.objects['z_tilt'] = mock.Mock()
        self.invoke('PREPARE_Z', BED_TEMP='60', TILT='1')
        for before, after in (
                ('M190 S60', 'NOZZLE_CLEAN RETURN=0 SCRUB=0'),
                ('NOZZLE_CLEAN RETURN=0 SCRUB=0', 'tap'),
                (self.strokes()[-1], 'Z_TILT_ADJUST_BASE SAMPLES=3'),
                ('Z_TILT_ADJUST_BASE SAMPLES=3', 'final')):
            self.assertLess(self.events.index(before), self.events.index(after))
        self.assertNotIn((175., 175., 5.),
                         self.moves[:self.contact_move_index])

    def test_failed_pad_contact_prevents_tilt_and_precise_home(self):
        for name in ('PREPARE_Z', 'PREPARE_PRINT_Z'):
            with self.subTest(name=name):
                self.build(175)
                self.route_cleaning()
                self.printer.objects['z_tilt'] = mock.Mock()
                self.probe.probing_move.side_effect = CommandError('pad failed')
                with self.assertRaisesRegex(CommandError, 'pad failed'):
                    self.invoke(name, TILT='1')
                self.assertNotIn('Z_TILT_ADJUST_BASE SAMPLES=3', self.events)
                self.assertNotIn('final', self.events)
                self.assertEqual(self.events[-1], 'M104 S140')

    def test_failed_print_exit_route_prevents_final_contact(self):
        self.route_cleaning()
        zone = self.probe._extended_zone
        route = zone.manual_move

        def move(point, speed):
            if self.strokes() and point[:2] == [175., 175.]:
                raise CommandError('center route failed')
            route(point, speed)

        zone.manual_move = move
        with self.assertRaisesRegex(CommandError, 'center route failed'):
            self.invoke()
        self.assertEqual(len(self.strokes()), 7)
        self.assertEqual(self.position[:2], list(self.strokes()[-1][1:]))
        self.assertNotIn('final', self.events)
        self.assertEqual(self.events[-1], 'M104 S140')

    def test_standalone_reference_keeps_its_return_position(self):
        for name, params, target in (
                ('PREPARE_Z', {'TILT': '0', 'SCAN_REFERENCE': '1'},
                 [175., 175.]),
                ('HOME_Z_PRECISE', {'CURRENT_XY': '1', 'SCAN_REFERENCE': '1'},
                 [171., 175.])):
            with self.subTest(name=name):
                self.build(175)
                self.route_cleaning()
                self.invoke(name, **params)
                self.assertEqual(self.position[:2], target)
                self.assertEqual(len(self.contacts), 1)
                self.assertNotIn(tuple(target + [5.]),
                                 self.moves[:self.contact_move_index])

    def test_cancel_after_pad_prevents_center_travel(self):
        self.route_cleaning()
        cancelled = False

        def report(message):
            nonlocal cancelled
            if message == 'Rear pad wipe complete.':
                cancelled = True

        def check():
            if cancelled:
                raise CommandError('cancelled after wipe')

        self.printer.gcode.respond_info.side_effect = report
        self.probe._check_operation = check
        with self.assertRaisesRegex(CommandError, 'cancelled after wipe'):
            self.invoke()
        self.assertEqual(self.position[:2], list(self.strokes()[-1][1:]))
        self.assertNotIn('final', self.events)
        self.assertEqual(self.events[-1], 'M104 S140')

    def test_chamber_return_stages_at_clearance_before_pad_contact(self):
        for center in (150, 175):
            with self.subTest(center=center):
                self.build(center, 'right')
                self.route_cleaning()
                self.position[2] = float(center)
                align = self.printer.objects['z_align'] = mock.Mock(
                    fast_drop_speed=15.)

                def rise(height, blow_off):
                    self.assertFalse(blow_off)
                    self.assertEqual(self.position[1], self.pad_y)
                    self.assertEqual(self.contacts, [])
                    self.move([None, None, height], 10.)

                align.perform_known_z_rise.side_effect = rise
                self.invoke()
                align.perform_known_z_rise.assert_called_once_with(
                    30., blow_off=False)
                self.assertEqual(len(self.contacts), 1)

    def test_trusted_pad_return_keeps_fast_rise_above_center_height(self):
        self.build(175, 'right')
        self.route_cleaning()
        self.position[2] = 175.
        self.printer.objects['k2_homing_sequence'].travel_clearance = 5.
        align = self.printer.objects['z_align'] = mock.Mock()
        align.perform_known_z_rise.side_effect = (
            lambda height, blow_off: self.move([None, None, height], 10.))
        self.invoke()
        align.perform_known_z_rise.assert_called_once_with(
            30., blow_off=False)
        self.assertEqual(self.position[2], 5.)

    def test_failed_chamber_return_prevents_pad_and_final_contact(self):
        self.build(175, 'right')
        self.route_cleaning()
        self.position[2] = 175.
        align = self.printer.objects['z_align'] = mock.Mock()
        align.perform_known_z_rise.side_effect = CommandError("interrupted")
        with self.assertRaisesRegex(CommandError, "interrupted"):
            self.invoke()
        self.assertEqual(self.contacts, [])
        self.assertNotIn('final', self.events)

    def test_auto_wipe_does_not_return_to_chamber_park(self):
        self.build(150, 'right')
        self.route_cleaning()
        self.position[2] = 150.
        self.invoke()
        self.assertEqual(self.position[:3], [150., 150., 30.])
        self.assertLessEqual(max(m[2] for m in
                                 self.moves[self.contact_move_index:]), 30.)

    def test_uses_only_the_configured_pad_and_mirrors_the_wipe(self):
        for center, pad_x, half_width in ((175, 198., 15.), (150, 170., 7.)):
            for side in (None, 'left'):
                with self.subTest(center=center, side=side):
                    self.build(center, side)
                    self.route_cleaning()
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
                        ('move', (left, self.pad_y, 30.)),
                        ('wait', (left, self.pad_y, 30.)),
                        ('move', (center, center, 30.)),
                        ('wait', (center, center, 30.))])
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
                    self.assertLess(self.events.index(self.strokes()[-1]),
                                    self.events.index(tilt))
                self.assertLess(self.events.index(self.strokes()[-1]),
                                self.events.index('final'))

    def test_precise_entries_scrub_without_tilt_or_scan_request(self):
        for name, params in (
                ('PREPARE_Z', {'TILT': '0'}),
                ('HOME_Z_PRECISE', {}),
                ('HOME_Z_PRECISE', {'CURRENT_XY': '1'})):
            with self.subTest(name=name, params=params):
                self.build(175)
                self.route_cleaning()
                self.invoke(name, **params)
                self.assertEqual(len(self.contacts), 1)
                self.assertEqual(len(self.strokes()), 7)
                self.assertLess(self.events.index(self.strokes()[-1]),
                                self.events.index('final'))

    def test_disabled_auto_scrub_and_prepared_nozzle_skip_the_pad(self):
        for name in ('PREPARE_Z', 'PREPARE_PRINT_Z', 'HOME_Z_PRECISE'):
            with self.subTest(name=name):
                self.build(175)
                self.probe.auto_scrub = False
                self.invoke(name)
                self.assertFalse(self.contacts)
                self.assertFalse(self.strokes())
        self.build(175)
        self.invoke('HOME_Z_PRECISE', CLEAN='0')
        self.assertFalse(self.contacts)
        self.assertNotIn('BOX_GO_TO_WASTEBIN', self.events)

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

    def test_startup_pad_allows_larger_provisional_contact_deviation(self):
        for center in (175, 150):
            for contact_z, clearance, accepted in (
                    (-1.545, 5., True), (-2.3825, 5., True),
                    (-2.94, 5., True), (-3., 5., False),
                    (3., 5., True), (3.001, 6., False),
                    (2.9, 4.8, False)):
                with self.subTest(center=center, contact_z=contact_z,
                                  clearance=clearance):
                    self.build(center)
                    self.route_cleaning()
                    sequence = self.printer.objects['k2_homing_sequence']
                    sequence.clearance = clearance

                    def contact(*args):
                        result = self.contact(*args)
                        self.position[2] = result[2] = contact_z
                        return result

                    self.probe.probing_move.side_effect = contact
                    if accepted:
                        self.invoke()
                        self.assertEqual(len(self.strokes()), 7)
                        self.assertAlmostEqual(
                            self.moves[self.contact_move_index][2],
                            contact_z - self.probe.scrub_depth)
                        self.assertIn('final', self.events)
                    else:
                        with self.assertRaisesRegex(
                                CommandError, 'pad contact is out of range'):
                            self.invoke()
                        self.assertFalse(self.strokes())
                        self.assertNotIn('final', self.events)
                    self.assertEqual(self.probe.home_contact_max_deviation,
                                     1.5)

    def test_other_pad_wipes_keep_the_precise_contact_deviation(self):
        for center in (175, 150):
            for command in ('PRTOUCH_SCRUB', 'PREPARE_Z', 'HOME_Z_PRECISE'):
                with self.subTest(center=center, command=command):
                    self.build(center)
                    self.route_cleaning()

                    def contact(*args):
                        result = self.contact(*args)
                        self.position[2] = result[2] = -1.545
                        return result

                    self.probe.probing_move.side_effect = contact
                    with self.assertRaisesRegex(
                            CommandError, 'pad contact is out of range'):
                        self.invoke(command)
                    self.assertFalse(self.strokes())
                    self.assertNotIn('final', self.events)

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

    def test_tilt_failure_after_cleaning_prevents_final_reference(self):
        self.printer.objects['z_tilt'] = mock.Mock()

        def fail_tilt(line):
            if line.startswith('Z_TILT_ADJUST_BASE '):
                raise CommandError('tilt failed')
            self.run_script(line)

        self.printer.gcode.run_script_from_command.side_effect = fail_tilt
        with self.assertRaisesRegex(CommandError, 'tilt failed'):
            self.invoke('PREPARE_Z', TILT='1')
        self.assertEqual(len(self.contacts), 1)
        self.assertEqual(len(self.strokes()), 7)
        self.assertNotIn('final', self.events)
        self.assertEqual(self.events[-1], 'M104 S140')

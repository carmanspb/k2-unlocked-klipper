# Nozzle cleaning shake: path, order, limits, failure and off by default.
# Copyright (C) 2026  K2 Unlocked contributors
# This file may be distributed under the terms of the GNU GPLv3 license.
import configparser
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
import toolhead as klippy_toolhead
from configfile import ConfigWrapper
from extras import box, extended_zone_transform
from test_managed_homing import EventPrinter

# Geometry from the K2 Plus and K2 Pro printer profiles.
MODELS = {
    'K2 Plus': (
        {'standard_y_max': 355, 'extended_y_max': 400,
         'safe_x_min': 132, 'safe_x_max': 230},
        {'clean_pad_left_x': 160, 'clean_pad_right_x': 170,
         'clean_brush_y': 374, 'clean_chute_left_x': 135,
         'wastebin_pos_x': 133, 'wastebin_pos_y': 378,
         'wastebin_approach_y': 350}),
    'K2 Pro': (
        {'standard_y_max': 302, 'extended_y_max': 331,
         'safe_x_min': 123, 'safe_x_max': 210},
        {'clean_pad_left_x': 157, 'clean_pad_right_x': 167,
         'clean_pad_front_y': 320, 'clean_brush_y': 327,
         'clean_chute_left_x': 138, 'clean_chute_right_x': 149,
         'wastebin_pos_x': 124, 'wastebin_pos_y': 329,
         'wastebin_approach_y': 300}),
}
LIMITS = {'max_velocity': 800., 'max_accel': 20000.,
          'minimum_cruise_ratio': .5, 'square_corner_velocity': 10.}


class Rig:
    """The real Box and zone transform on a toolhead that records moves."""
    def __init__(self, model, directory, max_accel=None, max_velocity=800,
                 **options):
        zone, geometry = MODELS[model]
        if max_accel is None:
            max_accel = 30000 if model == 'K2 Plus' else 20000
        self.config_limits = {
            'max_accel': max_accel, 'max_velocity': max_velocity}
        self.printer = printer = EventPrinter()
        printer.objects['configfile'] = SimpleNamespace(
            get_status=lambda now: {
                'settings': {'printer': self.config_limits}})
        printer.gcode.error = RuntimeError
        printer.gcode.ready_gcode_handlers = {}
        printer.gcode.gcode_handlers = {}
        printer.gcode.run_script_from_command.side_effect = self.run
        printer.get_start_args = lambda: {
            'config_file': str(Path(directory) / 'printer.cfg')}
        self.limits = dict(LIMITS)
        self.position = [150., 150., 20., 0.]
        self.moves = []
        self.fail_after = None
        mins, maxes = ((-4., -6.2, -3.), (352.5, 400., 352.5)) \
            if model == 'K2 Plus' else ((-4., -6.5, -3.), (302., 302., 302.5))
        self.kin = kin = SimpleNamespace(
            rails=[SimpleNamespace(position_min=mins[axis],
                                   position_max=maxes[axis])
                   for axis in (0, 1)],
            axes_min=mins, axes_max=maxes,
            limits=list(zip(mins, maxes)),
            get_status=lambda time: {'homed_axes': 'xyz'})
        toolhead = printer.objects['toolhead'] = mock.Mock(kin=kin)
        toolhead.Coord = tuple
        toolhead.get_position.side_effect = lambda: list(self.position)
        toolhead.get_status.side_effect = lambda now: dict(
            self.limits, homed_axes='xyz', axis_maximum=list(maxes))
        downstream = mock.Mock()
        downstream.get_position.side_effect = lambda: list(self.position)
        downstream.move.side_effect = self.move
        gcode_move = printer.objects['gcode_move'] = mock.Mock()
        gcode_move.set_move_transform.return_value = downstream
        gcode_move.get_status.side_effect = lambda now: {
            'position': self.position[:], 'gcode_position': self.position[:],
            'speed_factor': 1., 'absolute_coordinates': True}
        for name in ('k2_homing_sequence', 'skew_correction'):
            printer.objects[name] = None
        settings = dict(geometry, clean_velocity=12000, travel_velocity=18000)
        settings.update(options)
        parser = configparser.RawConfigParser()
        parser.read_dict({
            'extended_zone_transform': zone, 'box': settings,
            'printer': {'kinematics': 'corexy', 'max_accel': max_accel,
                        'max_velocity': max_velocity},
            'extruder': {'nozzle_diameter': '.4',
                         'filament_diameter': '1.75'}})
        self.zone = extended_zone_transform.ExtendedZoneTransform(
            ConfigWrapper(printer, parser, {}, 'extended_zone_transform'))
        self.zone._handle_ready()
        printer.objects['extended_zone_transform'] = self.zone
        self.box = box.Box(ConfigWrapper(printer, parser, {}, 'box'))

    def run(self, script):
        for line in script.splitlines():
            command, *words = line.split()
            if command == 'SET_VELOCITY_LIMIT':
                values = dict(word.split('=') for word in words)
                self.limits = {
                    'max_velocity': float(values['VELOCITY']),
                    'max_accel': float(values['ACCEL']),
                    'minimum_cruise_ratio': float(
                        values['MINIMUM_CRUISE_RATIO']),
                    'square_corner_velocity': float(
                        values['SQUARE_CORNER_VELOCITY'])}
            elif command == 'G0':
                target, speed = self.position[:], None
                for word in words:
                    if word[0] == 'F':
                        speed = float(word[1:]) / 60.
                    else:
                        target['XY'.index(word[0])] = float(word[1:])
                self.zone.last_position = self.position[:]
                self.zone.move(target, speed)

    def move(self, target, speed):
        if self.fail_after is not None and len(self.moves) >= self.fail_after:
            raise RuntimeError('motion failed')
        for axis, (lower, upper) in enumerate(self.kin.limits):
            if not lower <= target[axis] <= upper:
                raise RuntimeError('move outside configured kinematic limits')
        self.moves.append(
            (self.position[:], list(target), speed, dict(self.limits)))
        self.position[:] = target

    def clean(self, **options):
        """Clean from the parked purge position and return the X, Y path."""
        self.position[:2] = [self.box.wastebin_x, self.box.wastebin_y]
        del self.moves[:]
        self.box.nozzle_clean(**options)
        return [tuple(round(v, 6) for v in end[:2])
                for _start, end, _speed, _limits in self.moves]


def planned_moves(moves):
    """Plan recorded moves with Klipper's own look-ahead."""
    queue = klippy_toolhead.LookAheadQueue()
    planned = []
    for start, end, speed, limits in moves:
        scv2 = limits['square_corner_velocity'] ** 2
        accel = limits['max_accel']
        head = SimpleNamespace(
            max_velocity=limits['max_velocity'], max_accel=accel,
            junction_deviation=scv2 * (math.sqrt(2.) - 1.) / accel,
            mcr_pseudo_accel=accel * (1. - limits['minimum_cruise_ratio']),
            extra_axes=[])
        move = klippy_toolhead.Move(head, start, end, speed)
        if move.move_d:
            queue.add_move(move)
            planned.append(move)
    queue.flush()
    return planned


def duration(moves):
    return sum(m.accel_t + m.cruise_t + m.decel_t
               for m in planned_moves(moves))


class NozzleShakeTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory(prefix='k2-shake-')
        self.addCleanup(directory.cleanup)
        self.directory = directory.name

    def rig(self, model='K2 Plus', **options):
        return Rig(model, self.directory, **options)

    def shake(self, rig, width=7.):
        row = rig.box.wastebin_y
        return [(rig.box.wastebin_x, row)] + [
            (rig.box.wastebin_x + width, row),
            (rig.box.wastebin_x, row)] * 5

    @staticmethod
    def shake_moves(rig):
        return [move for move in rig.moves
                if move[3]['max_accel'] != box.CLEAN_LIMIT_ACCEL]

    def test_off_by_default(self):
        for model in MODELS:
            with self.subTest(model=model):
                rig = self.rig(model)
                self.assertFalse(rig.box.clean_shake)
                with mock.patch.object(rig.box, '_shake_over_chute') as shake:
                    path = rig.clean()
                    shake.assert_not_called()
                self.assertEqual(path, rig.clean(shake=False))

    def test_enabled_setting_does_not_change_standalone_scrub_paths(self):
        for model in MODELS:
            for scrub_pad in (False, True):
                for exit_chute in (False, True):
                    with self.subTest(model=model, scrub=scrub_pad,
                                      exit=exit_chute):
                        rig = self.rig(model, clean_shake=True)
                        path = rig.clean(scrub_pad=scrub_pad,
                                         exit_chute=exit_chute)
                        self.assertEqual(path, rig.clean(
                            scrub_pad=scrub_pad, exit_chute=exit_chute,
                            shake=False))
                        self.assertEqual(len(self.shake_moves(rig)), 0)

    def test_one_shake_follows_the_first_pass_and_all_wipes_remain(self):
        for model in MODELS:
            for scrub_pad in (True, False):
                with self.subTest(model=model, scrub_pad=scrub_pad):
                    rig = self.rig(model, clean_shake=True)
                    stock = rig.clean(scrub_pad=scrub_pad, shake=False)
                    path = rig.clean(scrub_pad=scrub_pad, shake=True)
                    self.assertEqual(
                        path, stock[:2] + self.shake(rig) + stock[2:])
                    self.assertEqual(path[-6:], [
                        (rig.box.clean_chute_right_x, rig.box.wastebin_y),
                        (rig.box.wastebin_x, rig.box.wastebin_y)] * 3)

    def test_shake_stays_inside_the_existing_scraper_stroke(self):
        for model in MODELS:
            with self.subTest(model=model):
                rig = self.rig(model)
                stock = rig.clean()
                row = [x for x, y in stock if y == rig.box.wastebin_y]
                rig.clean(shake=True)
                moves = self.shake_moves(rig)
                self.assertEqual(len(moves), 10)
                right = min(rig.box.wastebin_x + 7., max(row))
                for start, end, _speed, _limits in moves:
                    for x, y in (start[:2], end[:2]):
                        self.assertAlmostEqual(y, rig.box.wastebin_y)
                        self.assertGreaterEqual(x, min(row))
                        self.assertLessEqual(x, right)

    def test_raised_limits_apply_only_to_the_shake(self):
        for model in MODELS:
            with self.subTest(model=model):
                rig = self.rig(model, clean_shake=True)
                path = rig.clean(shake=True)
                shake = {'max_velocity': 400.,
                         'max_accel': rig.config_limits['max_accel'],
                         'minimum_cruise_ratio': 0.,
                         'square_corner_velocity': 5.}
                for index, (_start, _end, speed, limits) in enumerate(
                        rig.moves):
                    if 3 <= index < 13:
                        self.assertEqual((speed, limits), (400., shake))
                    else:
                        self.assertEqual(speed, 200.)
                        self.assertEqual(limits['max_accel'],
                                         box.CLEAN_LIMIT_ACCEL)
                self.assertGreater(len(path), 13)
                self.assertEqual(rig.limits, LIMITS)

    def test_uses_configured_acceleration_and_caps_velocity(self):
        for printer_accel, velocity, expected_velocity in (
                (30000, 800, 400.), (12000, 300, 300.),
                (5000, 800, 400.), (45000, 900, 400.)):
            with self.subTest(printer=printer_accel, velocity=velocity):
                rig = self.rig(max_accel=printer_accel, max_velocity=velocity)
                rig.clean(shake=True)
                for _start, _end, speed, limits in rig.moves[3:13]:
                    self.assertEqual(limits['max_accel'], printer_accel)
                    self.assertEqual((speed, limits['max_velocity']),
                                     (expected_velocity, expected_velocity))
                self.assertEqual(rig.limits, LIMITS)

    def test_added_time_is_short(self):
        for model in MODELS:
            for accel in (5000, 20000):
                with self.subTest(model=model, accel=accel):
                    rig = self.rig(model, max_accel=accel)
                    rig.clean(shake=False)
                    before = duration(rig.moves)
                    rig.clean(shake=True)
                    self.assertLess(duration(rig.moves) - before, 1.)

    def test_failure_in_any_shake_move_restores_limits(self):
        rig = self.rig(clean_shake=True)
        rig.clean(shake=True)
        for index in range(3, 13):
            with self.subTest(move=index):
                rig.fail_after = index
                with self.assertRaisesRegex(RuntimeError, 'motion failed'):
                    rig.clean(shake=True)
                self.assertEqual(len(rig.moves), index)
                self.assertEqual(rig.limits, LIMITS)
                for name in ('_box_shake_limits', '_box_clean_limits'):
                    rig.printer.gcode.run_script_from_command.assert_any_call(
                        'RESTORE_GCODE_STATE NAME=%s MOVE=0' % name)
                self.assertIsNone(rig.printer.shutdown)
                rig.fail_after = None

    def test_cancel_after_a_purge_chunk_stops_the_next_clean(self):
        from extras.box_change import BoxChangeEngine

        rig = self.rig(clean_shake=True)
        engine = BoxChangeEngine.__new__(BoxChangeEngine)
        engine.printer, engine.gcode = rig.printer, rig.printer.gcode
        engine.box = mock.Mock()
        canceled = []
        engine.box.flush_clean_snap.side_effect = (
            lambda **_kw: (rig.clean(), canceled.append(True)))
        engine.box.check_operation_abort.side_effect = (
            lambda _generation: self.fail_if(canceled))
        engine._op_moving = engine.op_progress = mock.Mock()
        with mock.patch('extras.box_change.service_extrude'):
            with self.assertRaisesRegex(RuntimeError, 'canceled'):
                engine._purge_moves(250., 300., None, 1)
        engine.box.flush_clean_snap.assert_called_once()
        self.assertEqual(rig.limits, LIMITS)

    @staticmethod
    def fail_if(canceled):
        if canceled:
            raise RuntimeError('canceled')

    def test_purge_cooling_reduces_fan_before_real_wipe_and_restores(self):
        for model in MODELS:
            for final_chunk, fan_after in ((False, 0.), (True, 1.),
                                           (True, None)):
                with self.subTest(model=model, final=final_chunk,
                                  restore=fan_after):
                    rig = self.rig(model)
                    rig.position[:2] = [rig.box.wastebin_x,
                                        rig.box.wastebin_y]
                    events = []
                    speed = .37
                    def set_speed(value):
                        nonlocal speed
                        speed = value
                        events.append(('fan', value))
                    rig.printer.objects['fan'] = SimpleNamespace(
                        get_status=lambda _now: {'speed': speed},
                        fan=SimpleNamespace(set_speed_from_command=set_speed))
                    def run(script):
                        if script.startswith(('G4 ', 'G1 E-')):
                            events.append(('gcode', script, speed))
                        rig.run(script)
                    rig.printer.gcode.run_script_from_command.side_effect = run
                    downstream = rig.zone.next_transform
                    def move(target, velocity):
                        events.append(('motion', speed))
                        rig.move(target, velocity)
                    downstream.move.side_effect = move
                    rig.box.flush_clean_snap(final_chunk=final_chunk,
                                             fan_after=fan_after)
                    self.assertEqual(events[:4], [
                        ('fan', 1.), ('gcode', 'G4 P5000', 1.),
                        ('gcode', 'G1 E-1.2 F3000', 1.),
                        ('fan', 30. / 255.),
                    ])
                    self.assertTrue(rig.moves)
                    self.assertTrue(all(e == ('motion', 30. / 255.)
                                        for e in events[4:-1]))
                    self.assertEqual(events[-1], ('fan', .37 if
                                                  fan_after is None else
                                                  fan_after))

    def test_custom_cooling_and_failure_restore(self):
        rig = self.rig(snap_fan_speed=.05, snap_fan_dwell_ms=123,
                       intermediate_release_dwell_ms=456)
        fan = mock.Mock()
        fan.get_status.return_value = {'speed': .42}
        rig.printer.objects['fan'] = fan
        rig.box.nozzle_clean = mock.Mock(
            side_effect=RuntimeError('wipe failed'))
        with self.assertRaisesRegex(RuntimeError, 'wipe failed'):
            rig.box.flush_clean_snap(final_chunk=False)
        self.assertEqual(fan.fan.set_speed_from_command.call_args_list,
                         [mock.call(.05), mock.call(.05), mock.call(.42)])
        rig.printer.gcode.run_script_from_command.assert_any_call('G4 P456')
        rig.printer.gcode.run_script_from_command.assert_called_with(
            'RESTORE_GCODE_STATE NAME=_box_snap_clean MOVE=0')

    def test_only_the_final_purge_chunk_shakes(self):
        rig = self.rig(clean_shake=True, snap_fan_dwell_ms=0)
        rig.box.part_fan_override = mock.MagicMock()
        with mock.patch.object(rig.box, '_shake_over_chute') as shake:
            rig.box.flush_clean_snap(final_chunk=False)
            shake.assert_not_called()
            rig.box.flush_clean_snap(final_chunk=True)
            shake.assert_called_once()

    def test_multiple_purge_batches_shake_only_once_at_final_chunk(self):
        from extras.box_change import BoxChangeEngine

        for enabled in (False, True):
            for model in MODELS:
                with self.subTest(enabled=enabled, model=model):
                    rig = self.rig(model, clean_shake=enabled,
                                   snap_fan_dwell_ms=0)
                    rig.box.part_fan_override = mock.MagicMock()
                    rig.position[:2] = [rig.box.wastebin_x,
                                        rig.box.wastebin_y]
                    engine = BoxChangeEngine.__new__(BoxChangeEngine)
                    engine.printer = rig.printer
                    engine.gcode = rig.printer.gcode
                    engine.box = rig.box
                    engine._check_abort = mock.Mock()
                    engine._op_moving = engine.op_progress = mock.Mock()
                    with mock.patch('extras.box_change.service_extrude'), \
                            mock.patch.object(rig.box, '_shake_over_chute',
                                              wraps=rig.box._shake_over_chute
                                              ) as shake:
                        engine._purge_moves(250., 300., None, 1,
                                            final_batch=False)
                        shake.assert_not_called()
                        engine._purge_moves(250., 300., None, 1)
                        self.assertEqual(shake.call_count, int(enabled))
                    self.assertEqual(rig.limits, LIMITS)

    def test_purge_shakes_then_scrapes_then_exits_across_the_scraper(self):
        for model in MODELS:
            with self.subTest(model=model):
                rig = self.rig(model, clean_shake=True, snap_fan_dwell_ms=0)
                rig.box.part_fan_override = mock.MagicMock()
                wiped = rig.clean(shake=True)
                rig.position[:2] = [rig.box.wastebin_x, rig.box.wastebin_y]
                del rig.moves[:]
                rig.box.flush_clean_snap(final_chunk=True)
                path = [tuple(round(v, 6) for v in end[:2])
                        for _start, end, _speed, _limits in rig.moves]
                self.assertEqual(path, wiped + [
                    (rig.box.wastebin_approach_x, rig.box.wastebin_y),
                    (rig.box.wastebin_approach_x,
                     rig.box.wastebin_approach_y)])
                self.assertEqual(rig.limits, LIMITS)

    def test_command_override(self):
        rig = self.rig()
        rig.box._prepare_nozzle_clean = mock.Mock(return_value=[0., 0., 5.])
        rig.box.nozzle_clean = mock.Mock()
        for words, expected in (
                ({}, {}), ({'SHAKE': 1}, {'shake': True}),
                ({'SHAKE': 0}, {'shake': False})):
            command = mock.Mock()
            command.get_int.side_effect = (
                lambda key, default=None, **_kw: words.get(key, default))
            rig.box.cmd_nozzle_clean(command)
            rig.box.nozzle_clean.assert_called_with(scrub_pad=True, **expected)

    def test_explicit_shake_requires_homed_xyz(self):
        rig = self.rig(clean_shake=True)
        toolhead = rig.printer.objects['toolhead']
        toolhead.get_status.side_effect = None
        toolhead.get_status.return_value = {'homed_axes': 'xy'}
        command = mock.Mock(error=RuntimeError)
        command.get_int.side_effect = (
            lambda key, default=None, **kw: 1 if key == 'SHAKE' else default)
        with mock.patch.object(rig.box, '_prepare_nozzle_clean') as prep:
            with self.assertRaisesRegex(RuntimeError, 'Home XYZ'):
                rig.box.cmd_nozzle_clean(command)
            prep.assert_not_called()

    def test_shake_width_is_clamped_to_a_narrow_scraper_stroke(self):
        for model in MODELS:
            base = self.rig(model)
            left = base.box.wastebin_x
            for width in (0.5, 4., 7., 12.):
                with self.subTest(model=model, width=width):
                    rig = self.rig(model, clean_chute_left_x=left,
                                   clean_chute_right_x=left + width)
                    rig.clean(shake=True, scrub_pad=False)
                    moves = self.shake_moves(rig)
                    self.assertEqual(len(moves), 10)
                    right = left + min(7., width)
                    self.assertEqual([end[0] for _, end, _, _ in moves],
                                     [right, left] * 5)

    def test_legacy_shake_is_clamped_to_the_pad_edge(self):
        rig = self.rig(clean_pad_left_x=137., clean_chute_right_x=150.)
        rig.box.clean_brush_y = None
        rig.clean(shake=True, scrub_pad=False)
        moves = self.shake_moves(rig)
        self.assertEqual([end[0] for _, end, _, _ in moves], [137., 133.] * 5)

    def test_shake_refuses_a_degenerate_legacy_stroke(self):
        rig = self.rig(clean_pad_left_x=133., clean_chute_right_x=150.)
        rig.box.clean_brush_y = None
        with self.assertRaisesRegex(box.BoxError, "No room to shake"):
            rig.clean(shake=True, scrub_pad=False)
        self.assertFalse(self.shake_moves(rig))
        self.assertEqual(rig.limits, LIMITS)

    def test_serpentine_profile_shakes_after_its_first_stroke(self):
        rig = self.rig(clean_shake=True)
        rig.box.clean_brush_y = None
        stock = rig.clean(scrub_pad=False, shake=False)
        path = rig.clean(scrub_pad=False, shake=True)
        start = stock.index((133., 378.), 1) + 1
        self.assertEqual(
            path, stock[:start] + self.shake(rig) + stock[start:])


if __name__ == '__main__':
    unittest.main()

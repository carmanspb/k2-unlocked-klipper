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
    def __init__(self, model, directory, max_accel=30000, max_velocity=800,
                 **options):
        zone, geometry = MODELS[model]
        self.printer = printer = EventPrinter()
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
        kin = SimpleNamespace(
            rails=[SimpleNamespace(position_min=0., position_max=350.),
                   SimpleNamespace(position_min=0., position_max=355.)],
            axes_min=(0., 0., 0.), axes_max=(350., 355., 350.),
            limits=[(0., 350.), (0., 355.), (0., 350.)],
            get_status=lambda time: {'homed_axes': 'xyz'})
        toolhead = printer.objects['toolhead'] = mock.Mock(kin=kin)
        toolhead.Coord = tuple
        toolhead.get_position.side_effect = lambda: list(self.position)
        toolhead.get_status.side_effect = lambda now: dict(
            self.limits, homed_axes='xyz', axis_maximum=[350.] * 3)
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
        settings = dict(geometry, clean_velocity=9000, travel_velocity=18000)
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

    def shake(self, rig):
        row = rig.box.wastebin_y
        return [(rig.box.wastebin_x, row)] + [
            (rig.box.clean_shake_right_x, row),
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

    def test_one_shake_follows_the_first_pass_and_all_wipes_remain(self):
        for model in MODELS:
            for scrub_pad in (True, False):
                with self.subTest(model=model, scrub_pad=scrub_pad):
                    rig = self.rig(model, clean_shake=True)
                    stock = rig.clean(scrub_pad=scrub_pad, shake=False)
                    path = rig.clean(scrub_pad=scrub_pad)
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
                path = rig.clean()
                shake = {'max_velocity': 400., 'max_accel': 20000.,
                         'minimum_cruise_ratio': 0.,
                         'square_corner_velocity': 5.}
                for index, (_start, _end, speed, limits) in enumerate(
                        rig.moves):
                    if 3 <= index < 13:
                        self.assertEqual((speed, limits), (400., shake))
                    else:
                        self.assertEqual(speed, 150.)
                        self.assertEqual(limits['max_accel'],
                                         box.CLEAN_LIMIT_ACCEL)
                self.assertGreater(len(path), 13)
                self.assertEqual(rig.limits, LIMITS)

    def test_strength_is_capped_by_the_printer(self):
        for printer_accel, asked, expected in (
                (30000, None, 20000.), (12000, None, 12000.),
                (12000, 50000, 12000.), (30000, 8000, 8000.)):
            with self.subTest(printer=printer_accel, asked=asked):
                options = {} if asked is None else {'clean_shake_accel': asked}
                rig = self.rig(max_accel=printer_accel, max_velocity=300,
                               clean_shake=True, **options)
                rig.clean()
                for _start, _end, speed, limits in rig.moves[3:13]:
                    self.assertEqual(limits['max_accel'], expected)
                    self.assertEqual((speed, limits['max_velocity']),
                                     (300., 300.))

    def test_added_time_is_short(self):
        for model in MODELS:
            for accel in (5000, 20000):
                with self.subTest(model=model, accel=accel):
                    rig = self.rig(model, clean_shake_accel=accel)
                    rig.clean(shake=False)
                    before = duration(rig.moves)
                    rig.clean(shake=True)
                    self.assertLess(duration(rig.moves) - before, 1.)

    def test_failure_in_any_shake_move_restores_limits(self):
        rig = self.rig(clean_shake=True)
        rig.clean()
        for index in range(3, 13):
            with self.subTest(move=index):
                rig.fail_after = index
                with self.assertRaisesRegex(RuntimeError, 'motion failed'):
                    rig.clean()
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

    def test_only_the_final_purge_chunk_shakes(self):
        rig = self.rig(clean_shake=True, snap_fan_dwell_ms=0)
        rig.box.part_fan_override = mock.MagicMock()
        with mock.patch.object(rig.box, '_shake_over_chute') as shake:
            rig.box.flush_clean_snap(final_chunk=False)
            shake.assert_not_called()
            rig.box.flush_clean_snap(final_chunk=True)
            shake.assert_called_once()

    def test_purge_shakes_then_scrapes_then_exits_across_the_scraper(self):
        for model in MODELS:
            with self.subTest(model=model):
                rig = self.rig(model, clean_shake=True, snap_fan_dwell_ms=0)
                rig.box.part_fan_override = mock.MagicMock()
                wiped = rig.clean()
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

    def test_shake_edge_must_stay_on_the_chute_stroke(self):
        for model in MODELS:
            rig = self.rig(model)
            for edge in (rig.box.wastebin_x, rig.box.wastebin_x - 1.,
                         rig.box.clean_chute_right_x + .1):
                with self.subTest(model=model, edge=edge):
                    with self.assertRaises(Exception):
                        self.rig(model, clean_shake_right_x=edge)
        self.assertEqual(
            self.rig(clean_chute_left_x=133, clean_chute_right_x=137)
            .box.clean_shake_right_x, 137.)

    def test_serpentine_profile_shakes_after_its_first_stroke(self):
        rig = self.rig(clean_shake=True)
        rig.box.clean_brush_y = None
        stock = rig.clean(scrub_pad=False, shake=False)
        path = rig.clean(scrub_pad=False)
        start = stock.index((133., 378.), 1) + 1
        self.assertEqual(
            path, stock[:start] + self.shake(rig) + stock[start:])


if __name__ == '__main__':
    unittest.main()

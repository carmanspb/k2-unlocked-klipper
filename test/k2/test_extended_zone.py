# K2 service-zone routing regression tests.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import configparser
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
from configfile import ConfigWrapper
from extras import extended_zone_transform as zone
from test_managed_homing import EventPrinter


class ExtendedZoneTests(unittest.TestCase):
    def setUp(self):
        self.printer = printer = EventPrinter()
        printer.gcode.error = RuntimeError
        printer.gcode.ready_gcode_handlers = {}
        printer.gcode.gcode_handlers = {}
        self.position = [0., 340., 5., 0.]
        self.moves = []
        self.kin = SimpleNamespace(
            rails=[SimpleNamespace(position_min=0., position_max=350.),
                   SimpleNamespace(position_min=0., position_max=352.)],
            axes_min=(0., 0., 0.), axes_max=(350., 352., 350.),
            limits=[(0., 350.), (0., 352.), (0., 350.)],
            get_status=lambda time: {'homed_axes': 'xyz'})
        self.toolhead = printer.objects['toolhead']
        self.toolhead.kin = self.kin
        self.toolhead.Coord = tuple
        self.toolhead.get_position.side_effect = lambda: list(self.position)
        self.toolhead.manual_move.side_effect = self.move
        downstream = mock.Mock()
        downstream.get_position.side_effect = lambda: list(self.position)
        downstream.move.side_effect = self.move
        printer.objects['gcode_move'] = mock.Mock()
        move = printer.objects['gcode_move']
        move.set_move_transform.return_value = downstream
        parser = configparser.RawConfigParser()
        parser.read_dict({'extended_zone_transform': {},
                          'printer': {'kinematics': 'corexy'}})
        self.transform = zone.ExtendedZoneTransform(ConfigWrapper(
            printer, parser, {}, 'extended_zone_transform'))
        self.transform._handle_ready()

    def move(self, position, speed):
        self.moves.append((list(position), speed))
        self.position[:] = position

    def test_entry_routes_through_safe_x_before_crossing_boundary(self):
        self.transform.manual_move([175., 360., None], 20.)
        self.assertEqual(self.moves, [([175., 340., 5., 0.], 20.),
                                     ([175., 360., 5., 0.], 20.)])
        self.assertEqual(self.kin.axes_max, (350., 380., 350.))

    def test_unsafe_target_and_extruding_crossing_are_rejected(self):
        with self.assertRaisesRegex(RuntimeError, 'outside safe'):
            self.transform.manual_move([0., 360.], 20.)
        with self.assertRaisesRegex(RuntimeError, 'positive extrusion'):
            self.transform.move([175., 360., 5., 1.], 20.)
        self.assertEqual(self.moves, [])

    def test_unhomed_axes_cannot_enter_service_zone(self):
        self.kin.get_status = lambda time: {'homed_axes': 'z'}
        with self.assertRaisesRegex(RuntimeError, 'without homing'):
            self.transform.manual_move([175., 360.], 20.)
        self.assertEqual(self.moves, [])

    def test_temporary_cutter_x_extension_restores_limits(self):
        with self.transform.widened_x_min(-5.):
            self.assertEqual(self.kin.axes_min, (-5., 0., 0.))
            self.assertEqual(self.kin.limits[0], (-5., 350.))
        self.assertEqual(self.kin.axes_min, (0., 0., 0.))
        self.assertEqual(self.kin.limits[0], (0., 350.))

    def test_failed_arc_substitution_does_not_run_original_motion(self):
        original = mock.Mock()
        self.transform._should_sanitize_no_xy_helical_arc = lambda cmd: True
        self.transform._run_sanitized_arc_lift = mock.Mock(
            side_effect=RuntimeError('movement failed'))
        handler = self.transform._make_arc_handler('G2', True, original)
        with self.assertRaisesRegex(RuntimeError, 'movement failed'):
            handler(mock.Mock())
        original.assert_not_called()

    def test_service_move_restores_relative_mode(self):
        self.toolhead.get_status.return_value = {'homed_axes': 'xyz'}
        self.transform._active_skew = lambda: None
        move = self.printer.objects['gcode_move']
        move.get_status.return_value = {
            'absolute_coordinates': False,
            'position': [0., 340., 5., 0.],
            'gcode_position': [0., 340., 5., 0.],
        }
        self.transform.service_move(x=175., y=345., velocity=3000.)
        self.assertEqual(
            [call.args[0] for call in
             self.printer.gcode.run_script_from_command.call_args_list],
            ['G90', 'G0 X175 Y345 F3000', 'G91'])

    def test_service_move_restores_relative_mode_after_error(self):
        self.toolhead.get_status.return_value = {'homed_axes': 'xyz'}
        self.transform._active_skew = lambda: None
        move = self.printer.objects['gcode_move']
        move.get_status.return_value = {
            'absolute_coordinates': False,
            'position': [0., 340., 5., 0.],
            'gcode_position': [0., 340., 5., 0.],
        }
        self.printer.gcode.run_script_from_command.side_effect = [
            None, RuntimeError('move failed'), None]
        with self.assertRaisesRegex(RuntimeError, 'move failed'):
            self.transform.service_move(x=175., y=345., velocity=3000.)
        self.assertEqual(
            [call.args[0] for call in
             self.printer.gcode.run_script_from_command.call_args_list],
            ['G90', 'G0 X175 Y345 F3000', 'G91'])

# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import unittest
from types import SimpleNamespace
from unittest import mock

from test_managed_homing import EventPrinter
from test_thermal_supervision import config_for
from extras.bed_mesh import BedMesh, ZMesh
from extras.extended_zone_transform import ExtendedZoneTransform
from extras.gcode_move import GCodeMove
from extras.pause_resume import PauseResume
from extras.print_watch import load_config
from gcode import GCodeCommand
from toolhead import ToolHead


class PauseServiceClearanceTest(unittest.TestCase):
    def setup_pause(self, model):
        printer = self.printer = EventPrinter()
        printer.objects['print_stats'] = mock.Mock(state='paused')
        printer.objects['webhooks'] = mock.Mock()
        printer.gcode.Coord = tuple
        self.pause = printer.objects['pause_resume'] = PauseResume(
            config_for(printer, 'pause_resume'))
        watch = self.watch = load_config(config_for(printer, 'print_watch'))
        box = printer.objects['box'] = mock.Mock(
            drivers_ready=True, operation_depth=0, external_slot=0)
        engine = box.change_engine
        engine.pending = engine.resume_recovery = None
        engine.running_operation.return_value = None
        head = self.head = printer.objects['toolhead']
        head.printer = printer
        head.commanded_pos = [model[0], model[1], 0., 0.]
        head.get_position.side_effect = lambda: list(head.commanded_pos)
        head.move.side_effect = lambda p, s: head.commanded_pos.__setitem__(
            slice(None), p)
        head.manual_move.side_effect = lambda p, s: ToolHead.manual_move(
            head, p, s)
        head.get_status.side_effect = lambda now: {
            'homed_axes': 'xyz', 'position': head.get_position(),
            'axis_minimum': (0., 0., -3.),
            'axis_maximum': (model[4], model[3], model[4])}
        head.check_busy.return_value = (10., 11., True)
        self.move = printer.objects['gcode_move'] = GCodeMove(
            config_for(printer, 'gcode_move'))
        self.move.is_printer_ready = True
        self.install_mesh(model)
        printer.gcode.run_script_from_command.side_effect = self.save_state
        self.pause.cmd_PAUSE(mock.Mock())
        self.origin_z = head.commanded_pos[2]
        self.park_z = self.origin_z + 10.02
        head.commanded_pos[2] = self.park_z
        self.move.reset_last_position()
        self.assertEqual(watch._paused_service(0.), 'motion')

    def install_mesh(self, model):
        # A synthetic nonplanar gradient: wastebin clamps outside the mesh,
        # while jogging inward changes the inverse adjustment at fixed Z.
        x, y = model[:2]
        params = dict(min_x=x - 20., max_x=x + 80., min_y=y - 250.,
                      max_y=y - 110., x_count=3, y_count=3,
                      mesh_x_pps=0, mesh_y_pps=0, algo='direct')
        mesh = ZMesh(params, 'test')
        mesh.build_mesh([[-.02, .04, .10], [-.02, .04, .08],
                         [-.13, -.12, -.10]])
        bed = BedMesh.__new__(BedMesh)
        bed.z_mesh = mesh
        bed.toolhead = self.head
        bed.fade_start, bed.fade_end, bed.fade_dist = 5., 50., 45.
        bed.fade_target, bed.tool_offset = mesh.get_z_average(), 0.
        bed.last_position = [0.] * 4
        self.head.commanded_pos[2] = 4.25 + mesh.calc_z(x, y)
        zone = self.zone = ExtendedZoneTransform.__new__(ExtendedZoneTransform)
        zone.printer = self.printer
        zone.gcode = self.printer.gcode
        zone.reactor = self.printer.reactor
        zone.toolhead, zone.next_transform = self.head, bed
        zone.last_position = bed.get_position()
        zone.standard_y_max, zone.extended_y_max = model[2:4]
        zone.safe_x_min, zone.safe_x_max = x - 10., x + 90.
        zone._apply_y_envelope = mock.Mock()
        self.head.kin.get_status.return_value = {'homed_axes': 'xyz'}
        self.printer.objects['extended_zone_transform'] = zone
        self.move.position_with_transform = zone.get_position
        self.move.reset_last_position()

    def save_state(self, command):
        self.assertEqual(command, 'SAVE_GCODE_STATE NAME=PAUSE_STATE')
        self.move.cmd_SAVE_GCODE_STATE(GCodeCommand(
            self.printer.gcode, 'SAVE_GCODE_STATE', command,
            {'NAME': 'PAUSE_STATE'}, False))

    def jog(self, axis, position):
        command = GCodeCommand(self.printer.gcode, 'SERVICE_MOVE', '',
                               {'AXIS': axis, 'POSITION': str(position),
                                'SPEED': '50'}, False)
        self.watch.cmd_PRINT_WATCH_SERVICE_MOVE(command)
        self.assertEqual(self.head.commanded_pos[2], self.park_z)
        self.assertEqual(self.watch._paused_service(0.), 'motion')

    def test_parked_xy_jogs_preserve_physical_clearance(self):
        for model in ((133., 378., 355., 400., 352.5),
                      (124., 329., 302., 331., 302.5)):
            with self.subTest(model=model):
                self.setup_pause(model)
                self.jog('Y', model[1] - 100.)
                self.jog('Y', model[1] - 200.)
                self.jog('X', model[0] + 50.)
                saved = self.move.saved_states['PAUSE_STATE']
                # The replaced guard would now fail despite no Z movement.
                self.assertLess(self.move.last_position[2]
                                - saved['last_position'][2], 9.99)
                self.jog('X', model[0])
                self.jog('Y', model[1] - 210.)
                self.head.commanded_pos[2] = self.origin_z + 9.98
                self.move.reset_last_position()
                self.assertEqual(self.watch._paused_service(0.),
                                 'unavailable')

    def test_reference_revoked_by_lifecycle_and_saved_state_changes(self):
        model = (133., 378., 355., 400., 352.5)
        for event in ('homing:home_rails_begin', 'toolhead:set_position',
                      'stepper_enable:motor_off',
                      'pause_resume:cancel_requested', 'klippy:shutdown'):
            with self.subTest(event=event):
                self.setup_pause(model)
                self.printer.send_event(event)
                self.assertFalse(self.pause.has_service_clearance(
                    self.head.get_status(0.), 9.99))
        self.setup_pause(model)
        self.move.saved_states['PAUSE_STATE'] = dict(
            self.move.saved_states['PAUSE_STATE'])
        self.assertEqual(self.watch._paused_service(0.), 'unavailable')
        self.setup_pause(model)
        self.pause._service_motor_changed(1., False)
        self.assertEqual(self.watch._paused_service(0.), 'unavailable')
        for action in ("cmd_CLEAR_PAUSE", "cmd_CANCEL_PRINT"):
            self.setup_pause(model)
            getattr(self.pause, action)(mock.Mock())
            self.assertFalse(self.pause.has_service_clearance(
                self.head.get_status(0.), 9.99))


if __name__ == '__main__':
    unittest.main()

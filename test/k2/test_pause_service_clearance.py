# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import importlib.util
import os
import unittest
from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from test_managed_homing import EventPrinter
from test_thermal_supervision import config_for
from extras.bed_mesh import BedMesh, MoveSplitter, ZMesh
from extras.box import Box
from extras.extended_zone_transform import ExtendedZoneTransform
from extras.gcode_move import GCodeMove
from extras.pause_resume import PauseResume
from extras.print_watch import load_config
from extras.z_thermal_adjust import ZThermalAdjuster
from gcode import GCodeCommand
from toolhead import ToolHead


class PauseServiceClearanceTest(unittest.TestCase):
    def setup_pause(self, model, simulated_park=True):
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
        if not simulated_park:
            return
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
        bed.log_fade_complete = False
        bed.gcode = self.printer.gcode
        bed.splitter = MoveSplitter(config_for(self.printer, "bed_mesh"),
                                    bed.gcode)
        bed.splitter.initialize(mesh, bed.fade_target)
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
        self.move.move_with_transform = zone.move
        self.move.reset_last_position()

    def save_state(self, command):
        self.assertEqual(command, 'SAVE_GCODE_STATE NAME=PAUSE_STATE')
        self.move.cmd_SAVE_GCODE_STATE(GCodeCommand(
            self.printer.gcode, 'SAVE_GCODE_STATE', command,
            {'NAME': 'PAUSE_STATE'}, False))

    def jog(self, axis, position, capability="motion"):
        command = GCodeCommand(self.printer.gcode, 'SERVICE_MOVE', '',
                               {'AXIS': axis, 'POSITION': str(position),
                                'SPEED': '50'}, False)
        self.watch.cmd_PRINT_WATCH_SERVICE_MOVE(command)
        self.assertEqual(self.head.commanded_pos[2], self.park_z)
        self.assertEqual(self.watch._paused_service(0.), capability)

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

    def setup_transformed_pause_start(self, model):
        self.setup_pause(model, simulated_park=False)
        # Execute relative lift, diagonal strand break, remaining
        # lift and wastebin travel through the actual transforms.
        # Start above the higher portion of the mesh.
        self.pause.cmd_CLEAR_PAUSE(mock.Mock())
        self.head.commanded_pos[1] = model[1] - 210.
        self.move.reset_last_position()
        thermal = self.thermal = ZThermalAdjuster.__new__(ZThermalAdjuster)
        thermal.next_transform = self.zone.next_transform
        thermal.temp_coeff = -.001
        thermal.off_above_z = 100.
        thermal.max_z_adjust_mm = .1
        thermal.z_step_dist = .001
        thermal.ref_temperature = 140.
        thermal.smoothed_temp = 220.
        thermal.z_adjust_mm = thermal.last_z_adjust_mm = .08
        thermal.adjust_enable = True
        self.zone.next_transform = thermal
        self.move.reset_last_position()
        self.pause.cmd_PAUSE(mock.Mock())
        self.origin_z = self.head.commanded_pos[2]
    def test_actual_transformed_pause_moves_complete_physical_clearance(self):
        for model in ((133., 378., 355., 400., 352.5),
                      (124., 329., 302., 331., 302.5)):
            with self.subTest(model=model):
                self.setup_transformed_pause_start(model)
                def move(**params):
                    self.move.cmd_G1(GCodeCommand(self.printer.gcode, 'G1',
                                                '', params, False))
                self.move.cmd_G91(None)
                move(Z='0.4', F='600')
                move(X='5', Y='5', F='9000')
                move(Z='9.6', F='600')
                self.move.cmd_G90(None)
                # Nozzle cool-down changes thermal correction during park.
                self.thermal.smoothed_temp = 180.
                move(X=str(model[0]), Y=str(model[1]), F='9000')
                self.assertLess(self.head.commanded_pos[2] - self.origin_z,
                                9.99)
                self.assertEqual(self.watch._paused_service(0.), 'unavailable')
                self.pause.cmd_ENSURE_PAUSE_SERVICE_CLEARANCE(GCodeCommand(
                    self.printer.gcode, 'ENSURE_PAUSE_SERVICE_CLEARANCE', '',
                    {'SPEED': '10'}, False))
                self.park_z = self.origin_z + 10.
                self.assertAlmostEqual(self.head.commanded_pos[2], self.park_z)
                self.assertEqual(self.watch._paused_service(0.), 'motion')
                self.watch.failed_prompt_active = True
                self.assertEqual(self.watch._paused_service(0.), 'motion')
                self.jog('Y', model[1] - 100.)

    @unittest.skipUnless(os.environ.get("K2_CONFIG_CHECKOUT"),
                         "set K2_CONFIG_CHECKOUT for shipped macro integration")
    def test_shipped_pause_and_park_macros_with_transforms(self):
        # Use the real Config source, not re-created G-code. Only hardware
        # scheduling and unrelated heaters/fans are simulated by the fixture.
        path = Path(os.environ["K2_CONFIG_CHECKOUT"]) / (
            "tools/tests/test_macro_rendering.py")
        spec = importlib.util.spec_from_file_location("config_macros", path)
        macros = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(macros)
        for name, model in (("plus", (133., 378., 355., 400., 352.5)),
                            ("pro", (124., 329., 302., 331., 302.5))):
            with self.subTest(model=name):
                self.setup_transformed_pause_start(model)
                self.pause.cmd_CLEAR_PAUSE(mock.Mock())
                device = macros.printer(name)
                commands = device["gcode"]["commands"]
                commands["ENSURE_PAUSE_SERVICE_CLEARANCE"] = {}
                box = self.printer.objects["box"]
                box.printer, box.gcode = self.printer, self.printer.gcode
                box._zone.return_value = self.zone
                box._clean_motion.return_value = nullcontext()
                box.wastebin_x, box.wastebin_y = model[:2]
                box.wastebin_approach_x = model[0] + 5.
                box.wastebin_approach_y = model[2] - 5.
                box.travel_velocity = 9000.
                box.clean_velocity = 1200.
                # Actual park method executes its staged service moves.
                def status():
                    head = self.head.get_status(0.)
                    device["toolhead"].update({
                        "position": dict(zip("xyz", head["position"])),
                        "axis_maximum": dict(zip("xyz", head["axis_maximum"])),
                    })
                    device["pause_resume"]["is_paused"] = self.pause.is_paused
                    device["gcode_move"] = {"gcode_position": dict(
                        zip("xyz", self.move.get_status(0.)["gcode_position"]))}
                    return device
                def run(script):
                    for line in script.splitlines():
                        command, *words = line.split()
                        args = dict(
                            word.split("=", 1) if "=" in word
                            else (word[0], word[1:]) for word in words)
                        gcmd = GCodeCommand(self.printer.gcode, command, line,
                                            args, False)
                        if command in ("PAUSE", "_SEPARATE_FROM_PRINT",
                                       "_DETACH_FROM_PRINT", "PARK"):
                            saved = "__macro_" + command
                            run("SAVE_GCODE_STATE NAME=" + saved)
                            for entry in macros.render("macros.cfg", command,
                                                       status(), args):
                                run(entry)
                            run("RESTORE_GCODE_STATE NAME=" + saved + " MOVE=0")
                        elif command == "PAUSE_BASE":
                            self.pause.cmd_PAUSE(gcmd)
                        elif command == "BOX_GO_TO_WASTEBIN":
                            self.thermal.smoothed_temp = 180.
                            Box.move_to_wastebin(box)
                        elif command == "ENSURE_PAUSE_SERVICE_CLEARANCE":
                            self.assertLess(self.head.commanded_pos[2]
                                            - self.origin_z, 9.99)
                            self.pause.cmd_ENSURE_PAUSE_SERVICE_CLEARANCE(gcmd)
                        elif command in ("G0", "G1"):
                            self.move.cmd_G1(gcmd)
                        elif command in ("G90", "G91", "SAVE_GCODE_STATE",
                                         "RESTORE_GCODE_STATE"):
                            getattr(self.move, "cmd_" + command)(gcmd)
                self.printer.gcode.run_script_from_command.side_effect = run
                run("PAUSE")
                self.park_z = self.origin_z + 10.
                self.assertAlmostEqual(self.head.commanded_pos[2], self.park_z)
                self.assertEqual(self.watch._paused_service(0.), "motion")

    def test_clearance_correction_respects_travel_and_reference(self):
        self.setup_pause((133., 378., 355., 400., 352.5),
                         simulated_park=False)
        self.pause.cmd_CLEAR_PAUSE(mock.Mock())
        self.head.commanded_pos[2] = 347.
        self.move.reset_last_position()
        self.pause.cmd_PAUSE(mock.Mock())
        self.head.commanded_pos[2] = 352.5
        self.head.manual_move.reset_mock()
        command = GCodeCommand(self.printer.gcode,
                              'ENSURE_PAUSE_SERVICE_CLEARANCE', '',
                              {'SPEED': '10'}, False)
        self.pause.cmd_ENSURE_PAUSE_SERVICE_CLEARANCE(command)
        self.head.manual_move.assert_not_called()
        self.assertEqual(self.watch._paused_service(0.), 'unavailable')
        self.printer.send_event('homing:home_rails_begin')
        self.pause.cmd_ENSURE_PAUSE_SERVICE_CLEARANCE(command)
        self.head.manual_move.assert_not_called()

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

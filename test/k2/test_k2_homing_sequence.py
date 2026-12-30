# Regression tests for homing without applying the active bed mesh.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.

import configparser
import unittest
from types import SimpleNamespace
from unittest import mock

from test_managed_homing import EventPrinter
from test_thermal_supervision import config_for
import gcode
import stepper
from extras.k2_homing_sequence import load_config
from extras.print_watch import PrintWatch


class K2HomingTest(unittest.TestCase):
    def setUp(self):
        self.printer = printer = EventPrinter()
        printer.objects["pause_resume"].is_paused = False
        self.homed = ""
        self.moves = []
        self.toolhead = printer.objects["toolhead"] = mock.Mock()
        self.toolhead.get_status.side_effect = (
            lambda now: {"homed_axes": self.homed})
        self.toolhead.get_position.return_value = [350., -6., 2., 0.]
        self.toolhead.get_max_velocity.return_value = (300., 3000.)
        rails = [mock.Mock(), mock.Mock()]
        for rail, positive in zip(rails, [True, False]):
            rail.get_homing_info.return_value = SimpleNamespace(
                positive_dir=positive, position_endstop=-6.2)
        self.toolhead.get_kinematics.return_value.rails = rails
        steppers = [mock.Mock(), mock.Mock()]
        for stepper, name in zip(steppers, ("stepper_x", "stepper_y")):
            stepper.get_name.return_value = name
            stepper.get_last_dir_level.return_value = 0
            inverted = name == "stepper_x"
            stepper.get_dir_inverted.return_value = (inverted, inverted)
        self.toolhead.get_kinematics.return_value.get_steppers.return_value = (
            steppers)
        self.zone = printer.objects["extended_zone_transform"] = mock.Mock()
        def record_move(target, speed):
            self.moves.append(tuple(target))
            if target[2] is not None:
                self.toolhead.get_position.return_value[2] = target[2]
        self.zone.manual_move.side_effect = record_move
        self.probe = printer.objects["prtouch"] = mock.Mock()
        self.probe.home_xy = (175., 175.)
        self.probe.register_as_probe = True
        self.heater = mock.Mock()
        self.heater.get_temp.return_value = (25., 0.)
        printer.objects['heaters'] = mock.Mock()
        printer.objects['heaters'].lookup_heater.return_value = self.heater
        self.z_align = printer.objects["z_align"] = mock.Mock()
        self.toolhead.get_kinematics().max_z_velocity = 30.
        self.z_align.blow_bed = True
        self.z_align.blow_bed_start_z = 60.
        self.z_align.bottom_prepared.return_value = False
        self.z_align.perform_known_z_rise.side_effect = (
            lambda height, center_head, before_move=None: (
                before_move() if before_move else None, center_head()))
        self.z_align.perform_blocking_rise.side_effect = (
            lambda travel_at: travel_at[1]())
        gcode = printer.objects["gcode"] = mock.Mock()
        gcode.create_gcode_command.side_effect = (
            lambda cmd, line, params: params)
        self.native = mock.Mock()
        self.native.has_active_homing_session.return_value = False
        self.native.cmd_G28.side_effect = self.native_home
        printer.load_object = lambda config, name: self.native
        printer.get_reactor = mock.Mock()
        config = config_for(printer, "k2_homing_sequence")
        config.fileconfig.read_dict({"printer": {"kinematics": "corexy"}})
        self.sequence = load_config(config)
        gcode.run_script_from_command.side_effect = self.run_script

    def record_rise(self, travel_at):
        self.moves.append("Z_ALIGN_RISE")
        travel_at[1]()

    def run_script(self, script):
        self.moves.append(script)
        temperature, target = self.heater.get_temp.return_value
        if script == 'M104 S0':
            self.heater.get_temp.return_value = (temperature, 0.)
        elif script.startswith('TEMPERATURE_WAIT '):
            self.heater.get_temp.return_value = (min(temperature, 140.), target)

    def native_home(self, params):
        axis = next(iter(params))
        self.moves.append(axis)
        self.homed += axis.lower()

    def home(self, axes="", print_start=False):
        command = mock.Mock()
        command.get.side_effect = (
            lambda key, default: "" if key in axes else default)
        command.error.side_effect = lambda message: RuntimeError(message)
        if print_start:
            self.sequence.cmd_HOME_FOR_PRINT(command)
        else:
            self.sequence.cmd_G28(command)

    def test_only_print_cancellation_marks_prepared_abort_recoverable(self):
        self.printer.objects["motor_control"] = mock.Mock()
        self.native._session_active = True
        for error, expected in ((gcode.PrintCancelled("cancel"), True),
                                (RuntimeError("cancel"), False)):
            self.z_align.wait_prepare_complete.side_effect = error
            with self.assertRaises(type(error)):
                self.home(print_start=True)
            call = self.native.request_homing_abort.call_args
            self.assertEqual(call.kwargs.get("cancelled_print", False),
                             expected)

    def test_contact_homing_rejects_invalid_temperature_before_motion(self):
        for temperature, target in ((float('nan'), 0.),
                                    (25., float('inf'))):
            with self.subTest(temperature=temperature, target=target):
                self.heater.get_temp.return_value = (temperature, target)
                with self.assertRaisesRegex(RuntimeError, 'Invalid nozzle'):
                    self.home('Z')
                self.assertEqual(self.moves, [])
                self.z_align.start_prepare.assert_not_called()
                self.native.cmd_G28.assert_not_called()

    def test_manual_home_cools_during_bottom_preparation_and_xy(self):
        self.heater.get_temp.return_value = (220., 220.)
        stages = []
        self.z_align.start_prepare.side_effect = lambda: stages.append(
            ('bottom', self.heater.get_temp.return_value))
        def rise(travel_at):
            stages.append(('rise', self.heater.get_temp.return_value))
            travel_at[1]()

        self.z_align.perform_blocking_rise.side_effect = rise
        original_home = self.native_home

        def native_home(params):
            stages.append((next(iter(params)),
                           self.heater.get_temp.return_value))
            original_home(params)

        self.native.cmd_G28.side_effect = native_home
        self.home('Z')
        self.assertEqual(stages, [
            ('bottom', (220., 0.)), ('Y', (220., 0.)), ('X', (220., 0.)),
            ('rise', (220., 0.)), ('Z', (140., 0.))])
        wait = next(move for move in self.moves if isinstance(move, str)
                    and move.startswith('TEMPERATURE_WAIT '))
        self.assertEqual(self.moves[self.moves.index(wait) + 1], 'Z')

    def test_manual_home_cancels_hot_target_during_preparation(self):
        self.heater.get_temp.return_value = (25., 220.)
        self.home('Z')
        self.assertEqual(self.moves[0], 'M104 S0')
        self.assertIn('Z', self.moves)
        self.assertEqual(self.heater.get_temp.return_value[1], 0.)

    def test_manual_home_stops_if_cooldown_is_cancelled(self):
        self.heater.get_temp.return_value = (220., 0.)

        def run(script):
            self.moves.append(script)
            if script.startswith('TEMPERATURE_WAIT '):
                raise RuntimeError('Temperature wait cancelled')

        self.printer.objects['gcode'].run_script_from_command.side_effect = run
        with self.assertRaisesRegex(RuntimeError, 'wait cancelled'):
            self.home('Z')
        self.z_align.perform_blocking_rise.assert_called_once()
        self.assertIn('X', self.moves)
        self.assertNotIn('Z', self.moves)

    def test_contact_gate_rechecks_temperature_after_preparation(self):
        self.heater.get_temp.return_value = (220., 0.)
        self.printer.objects['gcode'].run_script_from_command.side_effect = (
            lambda script: self.moves.append(script))
        with self.assertRaisesRegex(RuntimeError, 'before Z contact'):
            self.home('Z')
        self.z_align.perform_blocking_rise.assert_called_once()
        self.assertIn('X', self.moves)
        self.assertNotIn('Z', self.moves)

    def test_contact_homing_accepts_probe_temperature_limit(self):
        self.heater.get_temp.return_value = (150., 150.)
        self.home('Z')
        self.assertIn('Z', self.moves)

    def test_hot_xy_homing_does_not_require_contact_temperature(self):
        self.heater.get_temp.return_value = (220., 220.)
        self.home('XY')
        self.heater.get_temp.assert_not_called()
        self.assertNotIn('Z', self.moves)

    def test_print_home_cools_during_bottom_preparation_and_xy(self):
        self.heater.get_temp.return_value = (220., 0.)
        self.z_align.start_prepare.side_effect = (
            lambda: self.moves.append("BOTTOM_PREPARE"))
        self.z_align.perform_blocking_rise.side_effect = self.record_rise
        self.home(print_start=True)
        self.z_align.perform_blocking_rise.assert_called_once_with(
            travel_at=(30., mock.ANY))
        self.assertEqual(self.moves.count((175., 175., None)), 1)
        wait = ("TEMPERATURE_WAIT SENSOR=extruder MAXIMUM=150 "
                "ACTIVITY=cooling_nozzle_to_probe")
        self.assertEqual(self.moves[:3], ["M104 S0", "BOTTOM_PREPARE", "Y"])
        self.assertLess(self.moves.index("X"), self.moves.index(wait))
        self.assertLess(self.moves.index("Z_ALIGN_RISE"),
                        self.moves.index(wait))
        self.assertEqual(self.moves[self.moves.index(wait) + 1], "Z")

    def test_print_home_without_bottom_switches_cools_before_contact(self):
        del self.printer.objects["z_align"]
        self.home(print_start=True)
        first_contact = self.moves.index("Z")
        self.assertTrue(self.moves[first_contact - 1].startswith(
            "TEMPERATURE_WAIT SENSOR=extruder MAXIMUM=150 "))
        self.assertLess(self.moves.index("X"), first_contact - 1)

    def test_print_home_reuses_known_z_without_extra_motion_or_inspection(self):
        self.homed = "xyz"
        hooks = self.printer.objects["webhooks"] = mock.Mock()
        watch = self.printer.objects["print_watch"] = PrintWatch(
            config_for(self.printer, "print_watch", {}))
        for center, height in ((175., 2.), (150., 150.), (175., 340.)):
            with self.subTest(center=center, height=height):
                self.probe.home_xy = (center, center)
                self.toolhead.get_position.return_value[2] = height
                self.moves.clear()
                self.home(print_start=True)
                self.assertEqual(self.moves, [
                    "M104 S0", "TEMPERATURE_WAIT SENSOR=extruder "
                    "MAXIMUM=150 ACTIVITY=cooling_nozzle_to_probe"])
                self.assertEqual(self.toolhead.get_position()[2], height)
        self.z_align.invalidate_homing_state.assert_not_called()
        self.z_align.start_prepare.assert_not_called()
        self.z_align.perform_blocking_rise.assert_not_called()
        self.z_align.perform_known_z_rise.assert_not_called()
        hooks.call_remote_method.assert_not_called()
        self.assertFalse(watch.active)

    def test_print_home_only_homes_missing_xy_when_z_known(self):
        self.homed = "z"
        hooks = self.printer.objects["webhooks"] = mock.Mock()
        self.printer.objects["print_watch"] = PrintWatch(
            config_for(self.printer, "print_watch", {}))
        self.home(print_start=True)
        self.assertIn("X", self.moves)
        self.assertIn("Y", self.moves)
        self.assertNotIn("Z", self.moves)
        self.z_align.invalidate_homing_state.assert_not_called()
        self.z_align.start_prepare.assert_not_called()
        self.z_align.perform_blocking_rise.assert_not_called()
        self.z_align.perform_known_z_rise.assert_not_called()
        hooks.call_remote_method.assert_not_called()

    def test_print_home_inspects_after_xy_only_preparation(self):
        hooks = self.printer.objects["webhooks"] = mock.Mock()
        watch = self.printer.objects["print_watch"] = PrintWatch(
            config_for(self.printer, "print_watch", {}))
        self.home("XY")
        self.assertEqual(set(self.homed), set("xy"))
        hooks.call_remote_method.assert_not_called()
        self.moves.clear()
        self.home(print_start=True)
        self.z_align.invalidate_homing_state.assert_not_called()
        self.z_align.start_prepare.assert_called_once_with()
        self.z_align.perform_blocking_rise.assert_called_once_with(
            travel_at=(30., mock.ANY))
        self.assertEqual(hooks.call_remote_method.call_args_list, [
            mock.call("print_watch.bed_rise_start"),
            mock.call("print_watch.bed_rise_end")])
        self.assertFalse(watch.active)
        self.assertNotIn("X", self.moves)
        self.assertNotIn("Y", self.moves)
        self.assertIn("Z", self.moves)

    def test_print_home_without_alignment_reuses_known_axes(self):
        self.homed = "xyz"
        del self.printer.objects["z_align"]
        self.home(print_start=True)
        self.assertEqual(self.moves, [
            "M104 S0", "TEMPERATURE_WAIT SENSOR=extruder MAXIMUM=150 "
            "ACTIVITY=cooling_nozzle_to_probe"])

    def test_print_home_cooldown_failure_prevents_contact(self):
        def run(script):
            self.moves.append(script)
            if script.startswith("TEMPERATURE_WAIT "):
                raise RuntimeError("Temperature wait canceled")
        self.printer.objects["gcode"].run_script_from_command.side_effect = run
        for homed in ("", "xy", "xyz"):
            with self.subTest(homed=homed):
                self.homed = homed
                self.moves.clear()
                with self.assertRaisesRegex(RuntimeError, "wait canceled"):
                    self.home(print_start=True)
                self.assertNotIn("Z", self.moves)

    def test_print_home_rejects_paused_print_before_changing_temperature(self):
        self.printer.objects["pause_resume"].is_paused = True
        with self.assertRaisesRegex(RuntimeError, "Cannot home Z"):
            self.home(print_start=True)
        self.assertEqual(self.moves, [])

    def test_rejects_competing_homing_configuration(self):
        self.printer.config_error = RuntimeError
        for section in ("homing_override", "safe_z_home"):
            cfg = config_for(self.printer, "k2_homing_sequence")
            cfg.fileconfig.add_section(section)
            with self.assertRaisesRegex(configparser.Error, "replaces"):
                load_config(cfg)

    def test_idle_xy_waits_for_clearance_and_leaves_z_unhomed(self):
        self.z_align.prepare_xy_clearance.side_effect = (
            lambda gap, reuse: self.moves.append(("CLEARANCE", gap)))
        self.home("XY")
        self.assertEqual(self.moves[:2], [("CLEARANCE", 30.), "Y"])
        self.z_align.start_prepare.assert_not_called()
        self.assertNotIn("z", self.homed)
        self.z_align.perform_blocking_rise.assert_not_called()

    def test_unknown_z_drop_uses_model_center_height(self):
        self.sequence.rise_center_z = 35.
        self.sequence.service_clearance = 12.
        self.home("XY")
        self.z_align.prepare_xy_clearance.assert_called_once_with(
            35., reuse=True)

    def test_idle_bottom_failure_prevents_head_motion(self):
        self.z_align.prepare_xy_clearance.side_effect = RuntimeError("fault")
        with self.assertRaisesRegex(RuntimeError, "fault"):
            self.home("X")
        self.assertEqual(self.moves, [])

    def test_service_with_known_xy_only_prepares_bed(self):
        self.homed = "xy"
        self.sequence.ensure_service_clearance()
        self.z_align.prepare_xy_clearance.assert_called_once_with(
            30., reuse=True)
        self.z_align.start_prepare.assert_not_called()
        self.assertEqual(self.moves, [])

    def test_attendance_requires_verified_clearance_even_if_prepared(self):
        self.homed = "xy"
        self.z_align.bottom_prepared.return_value = True
        self.z_align.verified_service_clearance.return_value = False
        self.sequence.ensure_service_clearance(require_verified=True)
        self.z_align.prepare_xy_clearance.assert_called_once_with(
            30., reuse=True)
        self.z_align.verified_service_clearance.return_value = True
        self.sequence.ensure_service_clearance(require_verified=True)
        self.z_align.prepare_xy_clearance.assert_called_once()

    def test_repeated_service_reuses_bottom_until_z_home(self):
        self.homed = "xy"
        self.z_align.bottom_prepared.return_value = True
        self.sequence.ensure_service_clearance()
        self.sequence.ensure_service_clearance()
        self.z_align.start_prepare.assert_not_called()
        self.home("Z")
        self.z_align.perform_blocking_rise.assert_called_once()

    def test_tilt_enables_absolute_clearance_only_while_applied(self):
        self.homed = "xyz"
        status = SimpleNamespace(applied=True)
        self.printer.objects["z_tilt"] = SimpleNamespace(z_status=status)
        self.sequence.ensure_service_clearance()
        self.sequence.ensure_service_clearance()
        self.assertEqual(self.moves, [(None, None, 5.)])
        self.home("XY")
        self.assertNotIn((None, None, 30.), self.moves)
        status.applied = False
        self.sequence.ensure_service_clearance()
        self.assertEqual(self.moves[-1], (None, None, 10.))

    def test_single_z_requires_contact_and_loses_trust_on_release(self):
        self.home()
        self.moves.clear()
        self.sequence.ensure_service_clearance()
        self.assertEqual(self.moves, [])
        self.sequence._z_enable_changed(1., False)
        self.sequence.ensure_service_clearance()
        self.assertEqual(self.moves, [(None, None, 10.)])

    def test_dual_z_contact_alone_does_not_allow_low_travel(self):
        self.sequence.single_z = False
        self.home()
        self.sequence.ensure_service_clearance()
        self.assertEqual(self.moves[-1], (None, None, 10.))

    def test_service_preserves_existing_gap(self):
        self.homed = "xyz"
        self.sequence.ensure_service_clearance()
        self.toolhead.get_position.return_value[2] = 10.
        self.sequence.ensure_service_clearance()
        self.assertEqual(self.moves, [(None, None, 10.)])
        self.z_align.start_prepare.assert_not_called()

    def test_print_and_pause_skip_standby_clearance(self):
        for state in ("printing", "paused"):
            self.printer.objects["print_stats"] = SimpleNamespace(state=state)
            self.sequence.ensure_service_clearance()
            self.home("XY")
        self.z_align.start_prepare.assert_not_called()

    def test_xy_moves_preserve_unhomed_z_and_use_machine_space(self):
        with self.assertLogs(level="INFO") as captured:
            self.home("XY")
        self.assertEqual(self.moves, [
            "Y", (None, 4., None), "X", (340., None, None),
            (175., 175., None)])
        starts = [line for line in captured.output if "home start" in line]
        self.assertEqual(len(starts), 2)
        self.assertIn("Y home start", starts[0])
        self.assertIn("X home start", starts[1])
        self.assertIn("requested_dir_levels={'stepper_x': True, "
                      "'stepper_y': True}", starts[0])
        self.assertIn("requested_dir_levels={'stepper_x': False, "
                      "'stepper_y': True}", starts[1])
        gcode = self.printer.objects["gcode"]
        gcode.run_script_from_command.assert_not_called()
        self.probe.cmd_HOME_Z_PRECISE.assert_not_called()

    def test_bare_g28_homes_y_then_x_then_z(self):
        self.z_align.perform_blocking_rise.side_effect = self.record_rise
        self.home()
        self.assertEqual(self.moves, [
            "Y", (None, 4., None), "X", (340., None, None),
            "NOZZLE_CLEAN RETURN=0", "Z_ALIGN_RISE",
            (175., 175., None),
            "Z", (None, None, 5.)])
        self.z_align.start_prepare.assert_called_once_with()
        self.z_align.wait_prepare_complete.assert_called_once_with()
        self.z_align.perform_blocking_rise.assert_called_once_with(
            travel_at=(30., mock.ANY))
        self.probe.cmd_HOME_Z_PRECISE.assert_not_called()
        self.probe._auto_scrub.assert_not_called()
        self.probe.cmd_PRTOUCH_SCRUB.assert_not_called()
        self.probe.stage_contact_approach.assert_not_called()

    def test_prepare_before_xy_and_end_scan_before_center(self):
        inspection = self.printer.objects["print_watch"] = mock.Mock()
        inspection.blocked = False
        inspection.start_bed_rise.return_value = True
        self.z_align.start_prepare.side_effect = (
            lambda: self.moves.append("BOTTOM_PREPARE"))
        self.z_align.wait_prepare_complete.side_effect = (
            lambda: self.moves.append("BOTTOM_READY"))
        inspection.start_bed_rise.side_effect = (
            lambda: self.moves.append("WATCH_START") or True)
        inspection.begin_monitored_rise.side_effect = (
            lambda active: self.moves.append("WATCH_READY"))
        self.z_align.perform_blocking_rise.side_effect = self.record_rise
        inspection.finish_monitored_rise.side_effect = (
            lambda active: self.moves.append("WATCH_FINISH"))
        inspection.end_bed_rise.side_effect = (
            lambda active: self.moves.append("WATCH_END"))
        self.home()
        self.assertEqual(self.moves, [
            "BOTTOM_PREPARE", "BOTTOM_READY", "Y", (None, 4., None), "X",
            (340., None, None), "NOZZLE_CLEAN RETURN=0",
            "WATCH_START", "WATCH_READY", "Z_ALIGN_RISE",
            "WATCH_FINISH", "WATCH_END", (175., 175., None),
            "Z", (None, None, 5.)])

    def test_print_start_ignores_debris_during_center_move(self):
        self.homed = "xy"
        hooks = self.printer.objects["webhooks"] = mock.Mock()
        watch = self.printer.objects["print_watch"] = PrintWatch(
            config_for(self.printer, "print_watch", {}))
        report = mock.Mock()

        def move(target, speed):
            if tuple(target) == (175., 175., None):
                self.assertFalse(watch.rising)
                self.assertEqual(hooks.call_remote_method.call_args_list, [
                    mock.call("print_watch.bed_rise_start"),
                    mock.call("print_watch.bed_rise_end")])
                watch._handle_debris(report)

        self.zone.manual_move.side_effect = move
        self.home(print_start=True)
        report.send.assert_called_once_with({"accepted": False})
        self.assertIn("Z", self.moves)

    def test_debris_at_center_height_blocks_z_only_travel(self):
        self.homed = "xy"
        inspection = self.printer.objects["print_watch"] = mock.Mock()
        inspection.blocked = False
        inspection.require_clear.side_effect = [None, RuntimeError("debris")]
        with self.assertRaisesRegex(RuntimeError, "debris"):
            self.home("Z")
        self.assertEqual(self.moves, ["NOZZLE_CLEAN RETURN=0"])
        inspection.end_bed_rise.assert_called_once()

    def test_inspection_failure_prevents_rise_and_contact(self):
        inspection = self.printer.objects["print_watch"] = mock.Mock()
        inspection.blocked = False
        inspection.start_bed_rise.return_value = True
        inspection.begin_monitored_rise.side_effect = RuntimeError(
            "Bed inspection failed")
        with self.assertRaisesRegex(RuntimeError, "Bed inspection failed"):
            self.home()
        inspection.end_bed_rise.assert_called_once_with(True)
        self.z_align.perform_blocking_rise.assert_not_called()
        self.assertNotIn("Z", self.moves)

    def test_bare_g28_homes_missing_axes_and_uses_nozzle_probe(self):
        self.homed = "xy"
        self.home()
        self.assertEqual(self.moves, [
            "NOZZLE_CLEAN RETURN=0", (175., 175., None),
            "Z", (None, None, 5.)])
        self.probe.cmd_HOME_Z_PRECISE.assert_not_called()
        self.moves.clear()
        self.home()
        self.assertEqual(self.moves, [])

    def test_repeat_without_blow_off_only_requests_center_clearance(self):
        self.homed = "xyz"
        self.sequence.rise_center_z = 34.
        self.z_align.blow_bed = False
        self.toolhead.get_kinematics().max_z_velocity = 10.
        self.home("Z")
        self.assertEqual(self.zone.manual_move.call_args_list[0],
                         mock.call([None, None, 34.], 10.))

    def test_explicit_xy_lifts_known_low_z(self):
        self.homed = "xyz"
        self.home("X")
        self.assertEqual(self.zone.manual_move.call_args_list[0],
                         mock.call([None, None, 30.], 30.))
        self.assertEqual(
            self.moves, [(None, None, 30.), "Y", (None, 4., None),
                         "X", (340., None, None), (175., 175., None)])

    def test_shared_backoff_and_inherited_travel_speeds(self):
        config = config_for(self.printer, "k2_homing_sequence", {
            "xy_backoff": "8", "xy_backoff_speed": "60"})
        config.fileconfig.read_dict({
            "printer": {"kinematics": "corexy"},
            "stepper_x": {"homing_speed": "115"},
            "stepper_y": {"homing_speed": "120"},
            "stepper_z": {"homing_speed": "4", "homing_retract_dist": "0"}})
        sequence = load_config(config)
        self.assertEqual(sequence.xy_service_speed, 115.)
        self.assertEqual(sequence.z_service_speed, 4.)
        self.assertEqual(sequence.xy_backoff, 8.)
        for axis, distance in zip("xyz", (8., 8., 0.)):
            section = config.getsection("stepper_" + axis)
            self.assertEqual(
                stepper._homing_retract_distance(section), distance)
        config.fileconfig.set("stepper_x", "homing_retract_dist", "6")
        self.assertEqual(stepper._homing_retract_distance(
            config.getsection("stepper_x")), 6.)

    def test_xy_backoff_and_center_use_separate_speeds(self):
        config = config_for(self.printer, "k2_homing_sequence", {
            "xy_service_speed": "120", "xy_backoff_speed": "60"})
        config.fileconfig.read_dict({"printer": {"kinematics": "corexy"}})
        self.sequence = load_config(config)
        self.homed = "xyz"
        self.toolhead.get_position.return_value[2] = 60.
        self.home("XY")
        self.assertEqual(self.zone.manual_move.call_args_list, [
            mock.call([None, 4., None], 60.),
            mock.call([340., None, None], 60.),
            mock.call([175., 175., None], 120.)])

    def test_explicit_x_homes_y_first_even_when_y_was_homed(self):
        self.homed = "y"
        self.home("X")
        self.assertEqual(self.moves, [
            "Y", (None, 4., None), "X", (340., None, None),
            (175., 175., None)])

    def test_pause_blocks_explicit_and_implicit_z_before_motion(self):
        self.printer.objects["pause_resume"].is_paused = True
        for homed, axes in (("xyz", "Z"), ("xyz", "XYZ"), ("xy", ""), ("", "")):
            with self.subTest(homed=homed, axes=axes):
                self.homed = homed
                with self.assertRaisesRegex(RuntimeError, "paused"):
                    self.home(axes)
                self.assertEqual(self.moves, [])
                self.z_align.start_prepare.assert_not_called()

    def test_pause_allows_noop_home_and_xy_only(self):
        self.printer.objects["pause_resume"].is_paused = True
        self.homed = "xyz"
        self.home()
        self.assertEqual(self.moves, [])
        self.home("XY")
        self.assertIn("X", self.moves)
        self.assertNotIn("Z", self.moves)
        calls = self.zone.manual_move.call_args_list
        self.assertEqual(calls[0], mock.call([None, None, 30.], 30.))
        self.assertEqual(calls[-1], mock.call([175., 175., None], 60.))

    def test_z_only_uses_profile_height_and_preserves_larger_gap(self):
        self.sequence.rise_center_z = 35.
        self.z_align.blow_bed_start_z = 72.
        self.homed = "xy"
        self.home("Z")
        self.z_align.perform_blocking_rise.assert_called_once_with(
            travel_at=(35., mock.ANY))
        self.assertEqual(self.moves.count((175., 175., None)), 1)
        self.moves.clear()
        self.home("Z")
        self.assertEqual(self.moves[0], (None, None, 72.))
        self.z_align.perform_known_z_rise.assert_called_once_with(
            35., center_head=mock.ANY)
        self.z_align.perform_known_z_rise.reset_mock()
        self.toolhead.get_position.return_value[2] = 90.
        self.moves.clear()
        self.home("Z")
        self.assertEqual(self.moves[0], "NOZZLE_CLEAN RETURN=0")
        self.z_align.perform_known_z_rise.assert_called_once_with(
            35., center_head=mock.ANY)

    def test_wipe_precedes_contact_home_with_known_z(self):
        self.homed = "xyz"
        self.home("Z")
        self.assertEqual(self.moves, [
            (None, None, 60.), "NOZZLE_CLEAN RETURN=0",
            (175., 175., None), "Z", (None, None, 5.)])
        self.z_align.start_prepare.assert_not_called()
        self.probe.stage_contact_approach.assert_called_once_with(
            self.toolhead)

    def test_repeat_z_uses_model_drop_speed_only_before_cleaning(self):
        self.homed = "xyz"
        for speed in (30., 10.):
            with self.subTest(speed=speed):
                self.z_align.fast_drop_speed = 15.
                self.toolhead.get_kinematics().max_z_velocity = speed
                self.toolhead.get_position.return_value[2] = 5.
                self.zone.manual_move.reset_mock()
                self.moves.clear()
                self.home("Z")
                calls = self.zone.manual_move.call_args_list
                self.assertEqual(calls[0], mock.call([None, None, 60.], speed))
                self.assertEqual(self.moves[1], "NOZZLE_CLEAN RETURN=0")
                self.assertEqual(calls[-1], mock.call([None, None, 5.], 5.))
                self.z_align.start_prepare.assert_not_called()

    def test_repeat_z_home_inspects_only_existing_rise_above_cutoff(self):
        self.homed = "xyz"
        hooks = self.printer.objects["webhooks"] = mock.Mock()
        watch = self.printer.objects["print_watch"] = PrintWatch(
            config_for(self.printer, "print_watch", {}))
        for height in (2., 30., 60., 150., 340.):
            with self.subTest(height=height):
                self.toolhead.get_position.return_value[2] = height
                self.moves.clear()
                hooks.call_remote_method.reset_mock()
                self.home("Z")
                if height > self.sequence.center_height:
                    self.z_align.perform_known_z_rise.assert_called_once_with(
                        30., before_move=watch.require_clear,
                        center_head=mock.ANY)
                    self.assertEqual(hooks.call_remote_method.call_args_list, [
                        mock.call("print_watch.bed_rise_start"),
                        mock.call("print_watch.bed_rise_end")])
                else:
                    self.z_align.perform_known_z_rise.assert_called_once_with(
                        30., center_head=mock.ANY)
                    hooks.call_remote_method.assert_not_called()
                self.z_align.perform_known_z_rise.reset_mock()
                self.assertFalse(watch.active)
                self.assertIn("Z", self.moves)
        self.z_align.start_prepare.assert_not_called()
        self.z_align.invalidate_homing_state.assert_not_called()

    def test_known_z_skips_inspection_if_cleaning_ends_at_cutoff(self):
        self.homed = "xyz"
        self.toolhead.get_position.return_value[2] = 150.
        hooks = self.printer.objects["webhooks"] = mock.Mock()
        watch = self.printer.objects["print_watch"] = PrintWatch(
            config_for(self.printer, "print_watch", {}))

        def run(script):
            self.run_script(script)
            if script == "NOZZLE_CLEAN RETURN=0":
                self.toolhead.get_position.return_value[2] = (
                    self.sequence.center_height)

        self.printer.objects["gcode"].run_script_from_command.side_effect = run
        self.home("Z")
        hooks.call_remote_method.assert_not_called()
        self.z_align.perform_known_z_rise.assert_not_called()
        self.assertFalse(watch.active)
        self.assertIn("Z", self.moves)

    def test_known_z_debris_blocks_center_and_contact(self):
        self.homed = "xyz"
        self.toolhead.get_position.return_value[2] = 150.
        self.printer.objects["webhooks"] = mock.Mock()
        self.printer.objects["homing"] = self.native
        watch = self.printer.objects["print_watch"] = PrintWatch(
            config_for(self.printer, "print_watch", {}))
        report = mock.Mock()

        def rise(height, center_head, before_move):
            self.assertTrue(watch.rising)
            before_move()
            watch._handle_debris(report)
            center_head()

        self.z_align.perform_known_z_rise.side_effect = rise
        with self.assertRaisesRegex(gcode.SilentCommandError, "Bed debris"):
            self.home("Z")
        report.send.assert_called_once_with(
            {"accepted": True, "stop_requested": True})
        self.assertFalse(watch.active)
        self.assertTrue(watch.blocked)
        self.assertNotIn((175., 175., None), self.moves)
        self.assertNotIn("Z", self.moves)

    def test_repeat_z_mechanical_failure_prevents_center_and_contact(self):
        self.homed = "xyz"
        self.toolhead.get_position.return_value[2] = 150.
        self.z_align.perform_known_z_rise.side_effect = RuntimeError("endstop")
        with self.assertRaisesRegex(RuntimeError, "endstop"):
            self.home("Z")
        self.assertEqual(self.moves, ["NOZZLE_CLEAN RETURN=0"])
        self.probe.stage_contact_approach.assert_not_called()

    def test_known_z_noop_and_xy_home_do_not_start_scan(self):
        self.homed = "xyz"
        self.toolhead.get_position.return_value[2] = 150.
        inspection = self.printer.objects["print_watch"] = mock.Mock()
        inspection.blocked = False
        self.home()
        self.home("XY")
        inspection.start_bed_rise.assert_not_called()
        self.z_align.perform_known_z_rise.assert_not_called()

    def test_known_z_uses_configured_cutoff(self):
        self.homed = "xyz"
        self.sequence.rise_center_z = 35.
        self.toolhead.get_position.return_value[2] = 65.
        self.home("Z")
        self.z_align.perform_known_z_rise.assert_called_once_with(
            35., center_head=mock.ANY)

    def prepare_retry(self):
        self.homed = "xy"
        self.printer.objects["webhooks"] = mock.Mock()
        watch = self.printer.objects["print_watch"] = PrintWatch(
            config_for(self.printer, "print_watch", {}))
        watch.blocked = True
        self.toolhead.get_position.return_value = [175., 370., 30., 0.]
        self.native.debris_park = (175., 370., 30., 0.)
        self.z_align.perform_blocking_rise.side_effect = self.record_rise

        def run(script):
            if script == "G28":
                self.home()
            else:
                self.run_script(script)
        self.printer.objects["gcode"].run_script_from_command.side_effect = run
        return watch

    def test_manual_retry_reuses_wipe_and_reinspects_from_bottom(self):
        watch = self.prepare_retry()
        watch.cmd_RETRY_BED_INSPECTION(mock.Mock())
        self.assertEqual(self.moves, ["SET_PIN PIN=chamber_led VALUE=1",
                                    "Z_ALIGN_RISE", (175., 175., None),
                                    "Z", (None, None, 5.)])
        self.z_align.assert_has_calls([
            mock.call.start_prepare(), mock.call.wait_prepare_complete(),
            mock.call.perform_blocking_rise(travel_at=mock.ANY)])
        self.z_align.start_prepare.assert_called_once_with()
        self.assertIsNone(self.native.debris_park)
        self.assertFalse(watch.is_retrying())
        self.assertFalse(watch.active)

    def test_print_retry_reuses_park_for_one_inspected_rise(self):
        watch = self.prepare_retry()
        sd = self.printer.objects["virtual_sdcard"] = mock.Mock(
            bed_inspection_retry_pending=True, retrying_bed_inspection=False)
        sd.is_dispatching_print_start.return_value = True
        watch.cmd_RETRY_BED_INSPECTION(mock.Mock())
        sd.retrying_bed_inspection = True
        self.home(print_start=True)
        self.assertNotIn("NOZZLE_CLEAN RETURN=0", self.moves)
        self.assertNotIn("X", self.moves)
        self.assertNotIn("Y", self.moves)
        self.assertEqual(self.moves.count("Z_ALIGN_RISE"), 1)
        self.assertIn("Z", self.moves)

    def test_retry_moved_head_rehomes_and_wipes(self):
        watch = self.prepare_retry()
        self.toolhead.get_position.return_value[0] += 5.
        watch.cmd_RETRY_BED_INSPECTION(mock.Mock())
        self.assertIn("Y", self.moves)
        self.assertIn("X", self.moves)
        self.assertIn("NOZZLE_CLEAN RETURN=0", self.moves)

    def test_retry_after_xy_release_does_full_home(self):
        watch = self.prepare_retry()
        enables = self.printer.objects["stepper_enable"] = mock.Mock()
        self.sequence._track_xy()
        self.native.discard_debris_park.side_effect = (
            lambda: setattr(self.native, "debris_park", None))
        enable = enables.lookup_enable.return_value
        callback, = enable.register_state_callback.call_args.args
        callback(5., False)
        callback(6., True)
        watch.cmd_RETRY_BED_INSPECTION(mock.Mock())
        self.assertIn("Y", self.moves)
        self.assertIn("X", self.moves)
        self.assertIn("NOZZLE_CLEAN RETURN=0", self.moves)

    def test_retry_hot_nozzle_wipes_again(self):
        watch = self.prepare_retry()
        self.heater.get_temp.return_value = (210., 0.)
        watch.cmd_RETRY_BED_INSPECTION(mock.Mock())
        self.assertNotIn("X", self.moves)
        self.assertIn("NOZZLE_CLEAN RETURN=0", self.moves)
        self.assertIn("Z", self.moves)

    def test_retry_extrusion_repeats_wipe_only(self):
        watch = self.prepare_retry()
        self.toolhead.get_position.return_value[3] += 1.
        watch.cmd_RETRY_BED_INSPECTION(mock.Mock())
        self.assertNotIn("X", self.moves)
        self.assertIn("NOZZLE_CLEAN RETURN=0", self.moves)

    def test_unhomed_print_debris_blocks_center_and_requests_retry(self):
        self.homed = "xy"
        self.printer.objects["webhooks"] = mock.Mock()
        self.printer.objects["homing"] = self.native
        self.printer.objects["virtual_sdcard"] = mock.Mock(
            retrying_bed_inspection=False)
        watch = self.printer.objects["print_watch"] = PrintWatch(
            config_for(self.printer, "print_watch", {}))
        report = mock.Mock()

        def rise(travel_at):
            self.assertTrue(watch.rising)
            watch._handle_debris(report)
            travel_at[1]()

        self.z_align.perform_blocking_rise.side_effect = rise
        with self.assertRaises(gcode.BedInspectionRetry):
            self.home(print_start=True)
        report.send.assert_called_once_with(
            {"accepted": True, "stop_requested": True})
        self.assertFalse(watch.active)
        self.assertTrue(watch.blocked)
        self.assertNotIn((175., 175., None), self.moves)
        self.assertNotIn("Z", self.moves)

    def test_unhomed_print_unavailable_camera_service_remains_optional(self):
        self.homed = "xy"
        self.toolhead.get_position.return_value[2] = 150.
        hooks = self.printer.objects["webhooks"] = mock.Mock()
        hooks.call_remote_method.side_effect = RuntimeError("no listener")
        watch = self.printer.objects["print_watch"] = PrintWatch(
            config_for(self.printer, "print_watch", {}))
        self.home(print_start=True)
        self.assertEqual(hooks.call_remote_method.call_args_list, [
            mock.call("print_watch.bed_rise_start"),
            mock.call("print_watch.bed_rise_end")])
        self.assertFalse(watch.active)
        self.assertIn("Z", self.moves)

    def test_known_z_clearance_is_the_minimum_cutoff(self):
        self.homed = "xyz"
        self.sequence.clearance = 65.
        self.toolhead.get_position.return_value[2] = 65.
        self.home("Z")
        self.z_align.perform_known_z_rise.assert_not_called()
        self.toolhead.get_position.return_value[2] = 66.
        self.home("Z")
        self.z_align.perform_known_z_rise.assert_called_once_with(
            65., center_head=mock.ANY)

    def test_repeat_z_ignores_unsolicited_debris(self):
        self.homed = "xyz"
        self.toolhead.get_position.return_value[2] = 150.
        self.printer.objects["webhooks"] = mock.Mock()
        watch = self.printer.objects["print_watch"] = PrintWatch(
            config_for(self.printer, "print_watch", {}))
        report = mock.Mock()

        def move(target, speed):
            if tuple(target) == (175., 175., None):
                self.assertFalse(watch.active)
                watch._handle_debris(report)

        self.zone.manual_move.side_effect = move
        self.home("Z")
        report.send.assert_called_once_with({"accepted": False})
        self.assertIn("Z", self.moves)

    def test_without_z_align_rehomes_after_wipe(self):
        self.printer.objects.pop("z_align")
        self.home()
        self.assertEqual(self.moves, [
            "Y", (None, 4., None), "X", (340., None, None),
            (175., 175., None), "Z", (None, None, 5.),
            "NOZZLE_CLEAN RETURN=1", "Z", (None, None, 5.)])

    def test_failed_wipe_prevents_contact_home(self):
        self.homed = "xyz"
        self.printer.objects["gcode"].run_script_from_command.side_effect = (
            RuntimeError("wiper blocked"))
        with self.assertRaisesRegex(RuntimeError, "wiper blocked"):
            self.home("Z")
        self.assertNotIn("Z", self.moves)

    def test_explicit_z_establishes_missing_xy_references(self):
        for homed, expected in (("", ["Y", "X", "Z"]),
                                ("y", ["Y", "X", "Z"]),
                                ("x", ["Y", "Z"]),
                                ("xy", ["Z"])):
            with self.subTest(homed=homed):
                self.homed = homed
                self.moves.clear()
                self.native.cmd_G28.reset_mock()
                self.home("Z")
                self.assertEqual(self.native.cmd_G28.call_args_list,
                                 [mock.call({axis: ""}) for axis in expected])

    def test_native_homing_error_stops_before_center_and_z(self):
        def native_home(params):
            if "X" in params:
                raise RuntimeError("X endstop failed")
            self.native_home(params)

        self.native.cmd_G28.side_effect = native_home
        with self.assertRaisesRegex(RuntimeError, "X endstop failed"):
            self.home("XYZ")
        self.assertEqual(self.moves, ["Y", (None, 4., None)])
        self.probe.cmd_HOME_Z_PRECISE.assert_not_called()
        self.toolhead.set_max_velocities.assert_called_with(
            None, 3000., None, None)

    def test_cancel_during_backoff_stops_the_managed_sequence(self):
        self.printer.objects["motor_control"] = mock.Mock()
        self.native._session_active = True

        def check_abort():
            if self.moves == ["Y", (None, 4., None)]:
                raise RuntimeError("Homing cancelled")

        self.native._check_homing_cancelled.side_effect = check_abort
        with self.assertRaisesRegex(RuntimeError, "Homing cancelled"):
            self.home("XY")
        start_session = self.native._start_managed_homing_session
        start_session.assert_called_once_with("yx")
        self.assertEqual(self.moves, ["Y", (None, 4., None)])
        self.native.request_homing_abort.assert_called_once_with(
            "Homing cancelled", keep_z_enabled=False)
        self.native.end_homing_session.assert_called_once()

    def test_restores_acceleration_if_backoff_fails(self):
        self.zone.manual_move.side_effect = RuntimeError("move rejected")
        with self.assertRaisesRegex(RuntimeError, "move rejected"):
            self.home("X")
        self.assertEqual(self.toolhead.set_max_velocities.call_args_list, [
            mock.call(None, 500., None, None),
            mock.call(None, 3000., None, None)])

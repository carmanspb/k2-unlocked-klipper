# Managed K2 homing tests; all moves and controllers are simulated.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
from pathlib import Path
import sys
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "klippy"))
from extras import homing
from extras import motor_control as motor
from extras import force_stop_homing
from test_motor_control import Printer, make_config


class EventPrinter(Printer):
    def send_event(self, name, *args):
        for callback in self.events.get(name, []):
            callback(*args)


class Completion:
    def __init__(self):
        self.result = None

    def complete(self, value):
        self.result = value


class HomingTests(unittest.TestCase):
    def setUp(self):
        self.printer = EventPrinter()
        self.config = make_config(self.printer)
        self.control = motor.MotorControl(self.config)
        self.printer.objects["motor_control"] = self.control
        for callback in self.printer.nozzle.callbacks:
            callback()
        self.control._handle_serial485_ready()
        for _ in range(15):
            when = self.control._startup_handler(100.)
            if when == self.printer.reactor.NEVER:
                break
        self.assertTrue(self.control.is_ready)
        self.phoming = homing.PrinterHoming(self.config)
        self.printer.objects["homing"] = self.phoming
        self.kin = mock.Mock()
        self.toolhead = mock.Mock()
        self.toolhead.get_kinematics.return_value = self.kin
        self.toolhead.get_position.return_value = [0., 0., 0., 0.]
        self.toolhead.get_last_move_time.return_value = 1.
        self.printer.objects["toolhead"] = self.toolhead
        self.printer.objects["stepper_enable"] = mock.Mock()
        self.gcmd = mock.Mock()
        self.gcmd.get.return_value = None

    def modes(self):
        return [(addr, data[0])
                for addr, func, data in self.printer.firmware.requests
                if func == motor.FUNC_STALL_MODE]

    def test_g28_wraps_motion_in_motor_homing_modes(self):
        self.printer.firmware.requests.clear()
        self.phoming.cmd_G28(self.gcmd)
        self.assertEqual(self.modes(),
                         [(0x82, 1), (0x81, 1), (0x82, 2), (0x81, 2)])
        self.kin.home.assert_called_once()
        self.assertFalse(self.phoming.has_active_homing_session())

    def test_failed_home_restores_modes_and_invalidates_positions(self):
        self.kin.home.side_effect = RuntimeError("no trigger")
        with self.assertRaisesRegex(RuntimeError, "no trigger"):
            self.phoming.cmd_G28(self.gcmd)
        self.assertEqual(self.modes()[-2:], [(0x82, 2), (0x81, 2)])
        self.kin.clear_homing_state.assert_called_with("xyz")
        self.printer.objects["stepper_enable"].motor_off.assert_called()
        self.assertFalse(self.phoming.is_homing_abort_in_progress())

    def test_missing_motor_readiness_prevents_motion(self):
        self.control.is_ready = False
        with self.assertRaisesRegex(RuntimeError, "not ready"):
            self.phoming.cmd_G28(self.gcmd)
        self.kin.home.assert_not_called()

    def test_partial_mode_change_is_restored_before_error(self):
        original = self.control.set_homing_stall_mode

        def set_mode(mode):
            if mode == 1:
                raise RuntimeError("Y mode acknowledgment missing")
            return original(mode)

        self.control.set_homing_stall_mode = set_mode
        with self.assertRaisesRegex(RuntimeError, "acknowledgment missing"):
            self.phoming.cmd_G28(self.gcmd)
        self.assertEqual(self.modes()[-2:], [(0x82, 2), (0x81, 2)])
        self.kin.home.assert_not_called()

    def test_failed_mode_restore_shuts_down(self):
        original = self.control.set_homing_stall_mode

        def set_mode(mode):
            if mode == 2:
                raise RuntimeError("lost protection-mode acknowledgment")
            return original(mode)

        self.control.set_homing_stall_mode = set_mode
        with self.assertRaises(RuntimeError):
            self.phoming.cmd_G28(self.gcmd)
        self.assertIsNotNone(self.printer.shutdown)

    def test_nested_session_does_not_steal_ownership(self):
        self.assertTrue(self.phoming.begin_homing_session("XY"))
        self.assertFalse(self.phoming.begin_homing_session("Z", z_align=True))
        self.assertEqual(self.phoming._session_axes, ("X", "Y", "Z"))
        self.assertTrue(self.phoming._session_z_align)
        self.phoming.end_homing_session()

    def test_abort_without_active_move_is_idempotent(self):
        self.phoming._start_managed_homing_session("XY")
        result = self.phoming.request_homing_abort("user stop")
        second = self.phoming.request_homing_abort("another stop")
        self.assertEqual(result, second)
        self.assertFalse(result["cleanup_pending"])
        self.assertEqual(result["reason"], "user stop")

    def make_move(self):
        stepper = mock.Mock()
        stepper.get_name.return_value = "stepper_x"
        stepper.get_mcu_position.return_value = 0
        stepper.mcu_to_commanded_position.return_value = 0.
        stepper.get_past_mcu_position.return_value = 0
        stepper.get_commanded_position.return_value = 0.
        stepper.get_step_dist.return_value = .01
        stepper.calc_position_from_coord.side_effect = lambda pos: pos[0]
        self.kin.get_steppers.return_value = [stepper]
        self.kin.calc_position.side_effect = (
            lambda pos: [pos["stepper_x"], 0, 0])
        endstop = mock.Mock()
        endstop.get_steppers.return_value = [stepper]
        endstop.home_start.return_value = Completion()
        endstop.home_wait.return_value = 1.
        return homing.HomingMove(self.printer, [(endstop, "x")]), endstop

    def test_abort_during_drip_defers_cleanup_until_endstop_release(self):
        self.phoming._start_managed_homing_session("X")
        move, endstop = self.make_move()
        observed = []

        def drip(*args):
            result = self.phoming.request_homing_abort("user stop")
            observed.append(result["cleanup_pending"])
            self.assertEqual(move.drip_completion.result, 1)
            endstop.home_wait.assert_not_called()

        self.toolhead.drip_move.side_effect = drip
        with self.assertRaisesRegex(RuntimeError, "user stop"):
            move.homing_move([1., 0., 0., 0.], 1.)
        self.assertEqual(observed, [True])
        endstop.home_wait.assert_called_once()
        self.assertIsNone(self.phoming.active_hmove)
        self.assertFalse(self.phoming.is_homing_abort_in_progress())
        self.assertEqual(self.control._homing_move_depth, 0)

    def debris_stop(self, triggered=False):
        self.phoming._start_managed_homing_session("Z")
        align = self.printer.objects["z_align"] = mock.Mock()
        align.invalidate_homing_state.side_effect = (
            lambda: self.kin.clear_homing_state("z"))
        self.toolhead.get_position.return_value = [170., 375., 150., 0.]
        move, endstop = self.make_move()
        endstop.home_wait.return_value = 1. if triggered else 0.
        self.toolhead.drip_move.side_effect = lambda *args: (
            self.phoming.request_homing_abort(
                "debris", detail={"source": "bed_inspection"},
                keep_z_enabled=True))
        with self.assertRaisesRegex(RuntimeError, "debris"):
            move.homing_move([170., 375., 30., 0.], 20., check_triggered=False)
        return self.printer.objects["stepper_enable"]

    def test_camera_stop_preserves_energized_xy_and_park(self):
        steppers = self.debris_stop()
        self.kin.clear_homing_state.assert_called_once_with("z")
        steppers.set_motors_enable.assert_not_called()
        steppers.motor_off.assert_not_called()
        self.phoming.end_homing_session()
        self.assertEqual(self.phoming.debris_park, (170., 375., 150., 0.))
        self.phoming.discard_debris_park()
        self.kin.clear_homing_state.assert_called_with("xyz")
        self.assertIsNone(self.phoming.debris_park)

    def test_debris_with_switch_trigger_drops_xy(self):
        steppers = self.debris_stop(triggered=True)
        self.kin.clear_homing_state.assert_called_with("xyz")
        steppers.set_motors_enable.assert_called_once_with(
            ["stepper_x", "stepper_y"], False)
        self.assertIsNone(self.phoming.debris_park)

    def test_debris_with_motor_fault_before_clear_drops_xy(self):
        query = self.phoming._query_kinematic_protection
        fault = {axis: {"active": True} for axis in self.control.kinematic_axes}
        self.phoming._query_kinematic_protection = mock.Mock(
            side_effect=[fault, query()])
        self.debris_stop()
        self.kin.clear_homing_state.assert_called_with("xyz")
        self.assertIsNone(self.phoming.debris_park)

    def test_debris_abort_leaves_z_steppers_enabled(self):
        self.phoming._start_managed_homing_session("XYZ")
        steppers = self.printer.objects["stepper_enable"]
        self.phoming.request_homing_abort(
            "Bed debris detected", keep_z_enabled=True)
        steppers.set_motors_enable.assert_called_once_with(
            ["stepper_x", "stepper_y"], False)
        steppers.motor_off.assert_not_called()
        self.assertFalse(self.phoming.has_active_homing_session())

    def test_failed_endstop_arming_releases_already_started_endstops(self):
        move, first = self.make_move()
        second = mock.Mock()
        second.get_steppers.return_value = first.get_steppers.return_value
        second.home_start.side_effect = RuntimeError("arming failed")
        move.endstops.append((second, "other"))
        with self.assertRaisesRegex(RuntimeError, "arming failed"):
            move.homing_move([1., 0., 0., 0.], 1.)
        first.home_wait.assert_called_once()
        self.toolhead.drip_move.assert_not_called()
        self.assertIsNone(self.phoming.active_hmove)
        self.assertEqual(self.control._homing_move_depth, 0)

    def test_non_k2_g28_does_not_require_motor_control(self):
        del self.printer.objects["motor_control"]
        self.phoming.cmd_G28(self.gcmd)
        self.kin.home.assert_called_once()
        self.assertFalse(self.phoming.has_active_homing_session())

    def test_persistent_preflight_fault_prevents_motion(self):
        self.control.recover_kinematic_faults_for_homing_start = mock.Mock(
            return_value={"persistent_errors": {"x": {
                "active": True, "has_error": True, "error_code": 256,
                "warning_code": 0}}})
        with self.assertRaisesRegex(RuntimeError, "Persistent motor"):
            self.phoming.cmd_G28(self.gcmd)
        self.kin.home.assert_not_called()

    def test_postflight_fault_invalidates_successful_home(self):
        def home(state):
            self.printer.firmware.errors[0x82] = 256

        self.kin.home.side_effect = home
        with self.assertRaisesRegex(RuntimeError, "fault still active"):
            self.phoming.cmd_G28(self.gcmd)
        self.kin.clear_homing_state.assert_called_with("xyz")

    def test_force_stop_endpoint_reports_deferred_cleanup(self):
        self.printer.objects["webhooks"] = mock.Mock()
        endpoint = force_stop_homing.ForceStopHoming(self.config)
        self.phoming._start_managed_homing_session("X")
        move, endstop = self.make_move()
        request = mock.Mock()

        def drip(*args):
            endpoint._handle_force_stop_homing(request)
            result = request.send.call_args.args[0]
            self.assertTrue(result["accepted"])
            self.assertTrue(result["cleanup_pending"])
            self.assertFalse(result["stopped"])
            self.assertTrue(result["drip_active"])
            with self.assertRaisesRegex(RuntimeError, "cleanup pending"):
                self.phoming.begin_homing_session("Y")

        self.toolhead.drip_move.side_effect = drip
        with self.assertRaisesRegex(RuntimeError, "Webhook force-stop"):
            move.homing_move([1., 0., 0., 0.], 1.)
        self.assertFalse(endpoint.get_status(100.)["homing_active"])

    def test_explicit_rehome_starts_a_new_session_after_completed_abort(self):
        self.phoming._start_managed_homing_session("X")
        self.phoming.request_homing_abort("test stop")
        self.printer.firmware.requests.clear()
        self.phoming.cmd_G28(self.gcmd)
        self.assertEqual(self.modes(),
                         [(0x82, 1), (0x81, 1), (0x82, 2), (0x81, 2)])
        self.assertFalse(self.phoming.has_active_homing_session())


if __name__ == "__main__":
    unittest.main()


class CancellationTests(unittest.TestCase):
    setUp = HomingTests.setUp
    make_move = HomingTests.make_move
    modes = HomingTests.modes
    def test_preflight_abort_prevents_kinematic_home(self):
        original = self.control.recover_kinematic_faults_for_homing_start

        def recover(**kwargs):
            result = original(**kwargs)
            self.phoming.request_homing_abort("preflight stop")
            return result

        self.control.recover_kinematic_faults_for_homing_start = recover
        with self.assertRaisesRegex(RuntimeError, "preflight stop"):
            self.phoming.cmd_G28(self.gcmd)
        self.kin.home.assert_not_called()

    def test_abort_during_mode_change_restores_normal_mode(self):
        original = self.control.set_homing_stall_mode

        def set_mode(mode):
            if mode == 1:
                self.phoming.request_homing_abort("mode stop")
            return original(mode)

        self.control.set_homing_stall_mode = set_mode
        with self.assertRaisesRegex(RuntimeError, "mode stop"):
            self.phoming.cmd_G28(self.gcmd)
        self.assertEqual(self.modes()[-2:], [(0x82, 2), (0x81, 2)])
        self.kin.home.assert_not_called()

    def test_postflight_abort_is_reported_as_failure(self):
        original = self.phoming._query_kinematic_protection
        called = False

        def query(**kwargs):
            nonlocal called
            result = original(**kwargs)
            if not called:
                called = True
                self.phoming.request_homing_abort("postflight stop")
            return result

        self.phoming._query_kinematic_protection = query
        with self.assertRaisesRegex(RuntimeError, "postflight stop"):
            self.phoming.cmd_G28(self.gcmd)

    def test_repeated_standalone_moves_get_independent_abort_results(self):
        results = []
        for number in range(2):
            move, endstop = self.make_move()

            def drip(*args):
                result = self.phoming.request_homing_abort("stop %d" % number)
                results.append(result)
                self.assertTrue(move.force_stop_requested)

            self.toolhead.drip_move.side_effect = drip
            with self.assertRaisesRegex(RuntimeError, "stop %d" % number):
                move.homing_move([1., 0., 0., 0.], 1.)
            endstop.home_wait.assert_called_once()
        self.assertEqual([item['reason'] for item in results],
                         ['stop 0', 'stop 1'])

    def test_abort_during_move_end_handler_propagates_to_caller(self):
        move, endstop = self.make_move()

        def move_end(hmove):
            self.phoming.request_homing_abort("move-end stop")

        self.printer.register_event_handler('homing:homing_move_end', move_end)
        with self.assertRaisesRegex(RuntimeError, "move-end stop"):
            move.homing_move([1., 0., 0., 0.], 1.)
        endstop.home_wait.assert_called_once()
        self.assertIsNone(self.phoming.active_hmove)
        self.printer.objects['stepper_enable'].motor_off.assert_called()

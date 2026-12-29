"""Preflight both CoreXY motors before each Y/X homing contact."""
import unittest
from types import SimpleNamespace
from unittest import mock

from extras import motor_control


class XYHomingGuardTest(unittest.TestCase):
    def setUp(self):
        self.control = object.__new__(motor_control.MotorControl)
        self.control.is_ready = True
        self.control.motor_params_init = True
        self.control._homing_move_depth = 0
        self.control._xy_home_pass = {}
        self.control._xy_direction_sample = None
        self.control._xy_direction_timer = mock.sentinel.xy_direction_timer
        self.control._set_homing_move_active = mock.Mock()
        self.control._log_xy_homing_move = mock.Mock()
        self.control._xy_pin_snapshot = mock.Mock(return_value={
            "mcu_pins": {"motor_x_dir": 0, "motor_y_dir": 0},
            "cached_dir_levels": {"stepper_x": 0, "stepper_y": 0}})
        self.control.reactor = mock.Mock()
        self.control.reactor.monotonic.return_value = 1.0
        self.enabled = {"stepper_x": True, "stepper_y": True}
        self.stepper_enable = mock.Mock()
        self.stepper_enable.get_status.side_effect = (
            lambda _time: {"steppers": self.enabled.copy()})
        self.stepper_enable.set_motors_enable.side_effect = (
            lambda names, on: self.enabled.update({name: on for name in names}))
        self.toolhead = mock.Mock()
        self.printer = mock.Mock(command_error=RuntimeError)
        self.printer.lookup_object.side_effect = lambda name: {
            "stepper_enable": self.stepper_enable,
            "toolhead": self.toolhead,
        }[name]
        self.control.printer = self.printer
        self.states = {
            name: {"enable_pin": 0, "controller_enabled": True,
                   "driver_enabled": True}
            for name in ("x", "y")
        }
        self.protection = {
            name: {"frame_status": 0, "has_error": False,
                   "error_code": 0, "warning_code": 0}
            for name in ("x", "y")
        }
        self.targets = {name: mock.Mock() for name in ("x", "y")}
        for name, target in self.targets.items():
            target.control_query.side_effect = (
                lambda name=name, **_kw: self.states[name].copy())
            target.protection.side_effect = (
                lambda name=name, **_kw: self.protection[name].copy())
        self.control.axes = mock.Mock()
        self.control.axes.target.side_effect = self.targets.__getitem__

    def move(self, axis):
        return SimpleNamespace(endstops=[(None, "stepper_" + axis)])

    def test_first_y_enables_both_motors_and_checks_before_motion(self):
        self.enabled.update(stepper_x=False, stepper_y=False)
        self.control._handle_xy_home_rails_begin(
            None, [mock.Mock(get_name=lambda: "stepper_y")])
        with self.assertLogs(level="INFO") as captured:
            self.control._handle_homing_move_begin(self.move("y"))
        self.stepper_enable.set_motors_enable.assert_called_once_with(
            ("stepper_x", "stepper_y"), True)
        self.toolhead.dwell.assert_called_once_with(0.250)
        self.toolhead.wait_moves.assert_called_once_with()
        self.assertEqual(self.control._xy_home_pass["y"], 1)
        self.assertIn("xy homing preflight axis=y pass=1", captured.output[0])
        for target in self.targets.values():
            target.control_query.assert_called_once()
            target.protection.assert_called_once()

    def test_stale_x_stall_blocks_first_x_contact(self):
        self.protection["x"]["frame_status"] = (
            motor_control.FRAME_STATUS_STALL)
        self.control._handle_xy_home_rails_begin(
            None, [mock.Mock(get_name=lambda: "stepper_x")])
        with self.assertRaisesRegex(RuntimeError, "X motor still stalled"):
            self.control._handle_homing_move_begin(self.move("x"))
        self.assertEqual(self.control._homing_move_depth, 0)
        self.assertEqual(self.control._xy_home_pass["x"], 0)

    def test_expected_first_contact_stall_is_allowed_for_second_pass(self):
        self.control._handle_homing_move_begin(self.move("y"))
        self.protection["x"]["frame_status"] = (
            motor_control.FRAME_STATUS_STALL)
        self.protection["y"]["frame_status"] = (
            motor_control.FRAME_STATUS_STALL)
        self.control._handle_homing_move_begin(self.move("y"))
        self.assertEqual(self.control._xy_home_pass["y"], 2)
        self.control._xy_pin_snapshot.assert_called_once_with()

    def test_y_stall_allowed_before_first_x_contact(self):
        self.protection["y"]["frame_status"] = (
            motor_control.FRAME_STATUS_STALL)
        self.control._handle_homing_move_begin(self.move("x"))
        self.assertEqual(self.control._xy_home_pass["x"], 1)

    def test_driver_off_blocks_before_motion(self):
        self.states["x"]["driver_enabled"] = False
        with self.assertRaisesRegex(RuntimeError, "X motor driver is off"):
            self.control._handle_homing_move_begin(self.move("y"))
        self.assertEqual(self.control._homing_move_depth, 0)

    def test_stall_fault_takes_precedence_over_disabled_driver(self):
        for home_axis, prior_pass in (("x", 0), ("y", 1)):
            with self.subTest(home_axis=home_axis, prior_pass=prior_pass):
                self.control._xy_home_pass[home_axis] = prior_pass
                self.states["y"].update(controller_enabled=False,
                                        driver_enabled=False)
                self.protection["y"].update(
                    frame_status=(motor_control.FRAME_STATUS_STALL
                                  | motor_control.FRAME_STATUS_ERROR),
                    has_error=True, error_code=0x0100)
                with self.assertRaises(RuntimeError) as caught:
                    self.control._handle_homing_move_begin(
                        self.move(home_axis))
                message = str(caught.exception)
                self.assertIn("XY homing stopped: Y motor reported a stall",
                              message)
                self.assertIn("excessive position tracking error", message)
                self.assertIn("driver is off", message)
                self.assertIn("before %s homing pass %d"
                              % (home_axis.upper(), prior_pass + 1), message)
                self.assertIn("Check for toolhead obstruction or binding",
                              message)
                self.assertEqual(self.control._homing_move_depth, 0)
                self.assertEqual(self.control._xy_home_pass[home_axis],
                                 prior_pass)

    def test_protection_fault_decodes_without_stall_or_disabled_driver(self):
        self.protection["x"].update(
            frame_status=motor_control.FRAME_STATUS_ERROR,
            has_error=True, error_code=1 << 1)
        with self.assertRaises(RuntimeError) as caught:
            self.control._handle_homing_move_begin(self.move("y"))
        message = str(caught.exception)
        self.assertIn("X motor protection fault: encoder read error", message)
        self.assertNotIn("driver is off", message)
        self.assertNotIn("reported a stall", message)
        self.assertEqual(self.control._homing_move_depth, 0)

    def test_unknown_protection_fault_retains_diagnosis(self):
        self.states["y"]["driver_enabled"] = False
        self.protection["y"].update(
            frame_status=motor_control.FRAME_STATUS_ERROR,
            has_error=True, error_code=1 << 20)
        with self.assertRaises(RuntimeError) as caught:
            self.control._handle_homing_move_begin(self.move("y"))
        message = str(caught.exception)
        self.assertIn("Y motor protection fault: unknown error bit 20",
                      message)
        self.assertIn("driver is off", message)
        self.assertEqual(self.control._homing_move_depth, 0)

    def test_query_failure_is_recoverable_command_error(self):
        class RecoverableError(Exception):
            pass
        self.printer.command_error = RecoverableError
        self.targets["x"].control_query.side_effect = RuntimeError(
            "driver offline")
        with self.assertRaisesRegex(
                RecoverableError, "driver offline"):
            self.control._handle_homing_move_begin(self.move("y"))
        self.assertEqual(self.control._homing_move_depth, 0)

    def test_home_rails_end_resets_pass_tracking(self):
        rail = mock.Mock(get_name=lambda: "stepper_y")
        self.control._handle_xy_home_rails_begin(None, [rail])
        self.control._handle_homing_move_begin(self.move("y"))
        self.control._handle_xy_home_rails_end(None, [rail])
        self.assertNotIn("y", self.control._xy_home_pass)


if __name__ == "__main__":
    unittest.main()

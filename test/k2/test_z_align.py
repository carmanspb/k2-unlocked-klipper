# K2 Z alignment protocol and state regression tests.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import sys
import configparser
from contextlib import ExitStack
import tempfile
from pathlib import Path
from unittest import mock
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
from extras import z_align, probe, z_tilt
from configfile import ConfigWrapper
from pins import PrinterPins
from test_motor_control import Printer, Reactor
import test_managed_homing as managed


class ZAlignTests(unittest.TestCase):
    def setUp(self):
        self.align = align = z_align.ZAlign.__new__(z_align.ZAlign)
        align.printer = Printer()
        align.reactor = Reactor()
        align.gcode = mock.Mock()
        align._toolhead = None
        align._z_tilt = None
        align._ensure_ready = mock.Mock()
        align._homing_session_aborted = lambda: False
        align._step_distance = .01
        align._toggles_per_step = 2
        align._settle_attempt = 1
        align.retries = 2
        align.retry_tolerance = 10
        align.zmax = 350.
        align.rise_end_z = None
        align.rise_distance = 340.
        align._phase_deadline = 130.
        align._state = 'mcu_wait'
        align._z_align_force_stop_cmd = mock.Mock()
        align._oidz = 7
        align._request_homing_abort = mock.Mock()
        align._z_steppers = lambda: [align.printer.steppers[axis]
                                    for axis in ('z', 'z1')]
        align.printer.objects['motor_control'] = mock.Mock(
            kinematic_axes=('x', 'y', 'z', 'z1'))

    def setup_clearance(self, readings):
        a = self.align
        a._state = "idle"
        a._service_drop = None
        a.endstop_pin_z = ["PA15", "PA8"][:len(readings[0])]
        a._bottom_guard = mock.Mock()
        a._bottom_guard.read.side_effect = readings
        a._bottom_guard.get_steppers.return_value = [
            mock.Mock() for _ in a.endstop_pin_z]
        a._is_toolhead_z_homed = lambda: False
        a._z_protection_active = mock.Mock(return_value=False)
        a.printer.objects["homing"] = mock.Mock()
        a.start_prepare = mock.Mock()
        a.wait_prepare_complete = mock.Mock()
        t = a._toolhead = a.printer.objects["toolhead"]
        t.get_position.return_value = [8., 9., 45., 11.]
        t.get_kinematics().max_z_velocity = 10.
        return a

    def test_cancelled_bottom_preparation_requires_fresh_xy_checks(self):
        a = self.setup_clearance([(1, 1), (1, 1)])
        a._state = "prepared"
        a._prepared_zmax = 350.
        a.abort_internal("cancel", cancelled_at_rest=True)
        a._z_align_force_stop_cmd.send.assert_called_once()
        self.assertEqual(a._state, "idle")
        self.assertIsNone(a._prepared_zmax)
        a._toolhead.get_kinematics().clear_homing_state.assert_called_with("z")
        a.prepare_xy_clearance(10., reuse=True)
        self.assertEqual(a._bottom_guard.read.call_count, 2)
        a._toolhead.set_position.assert_not_called()

    def test_fault_and_incomplete_alignment_still_block_xy(self):
        for state, cancelled in (("prepared", False), ("mcu_wait", True),
                                 ("blocking_rise", True), ("error", True)):
            with self.subTest(state=state):
                a = self.setup_clearance([(1, 1), (1, 1)])
                a._state = state
                a._prepared_zmax = 350.
                a.abort_internal("cancel", cancelled_at_rest=cancelled)
                self.assertEqual(a._state, "error")
                with self.assertRaisesRegex(Exception, "Cannot verify bed"):
                    a.prepare_xy_clearance(10.)
                a._bottom_guard.read.assert_not_called()

    def test_all_switches_blocked_skip_descent(self):
        for state in ((1,), (1, 1)):
            a = self.setup_clearance([state, state])
            a.prepare_xy_clearance(10.)
            self.assertEqual(a._bottom_guard.read.call_count, 2)
            a._bottom_guard.reset_steppers.assert_not_called()
            a._toolhead.set_position.assert_not_called()
            a.start_prepare.assert_not_called()
            self.assertEqual(a._state, 'idle')

    def test_cached_clearance_requires_verified_unchanged_counters(self):
        for switches in ((1,), (1, 1)):
            a = self.setup_clearance([switches, switches])
            a.printer.objects["motor_control"].is_ready = True
            for stepper in a._z_steppers():
                stepper.get_mcu_position.return_value = 0
            a.prepare_xy_clearance(10.)
            a._bottom_guard.read.reset_mock()
            a._z_protection_active.reset_mock()
            self.assertTrue(a.verified_service_clearance(10.))
            a._bottom_guard.read.assert_not_called()
            a._z_protection_active.assert_not_called()
            a._z_steppers()[0].get_mcu_position.return_value = 9876
            self.assertFalse(a.verified_service_clearance(10.))
            a._handle_motor_off()
            self.assertFalse(a.verified_service_clearance(10.))

    def test_split_switches_require_alignment_before_xy(self):
        for state in ((0, 1), (1, 0)):
            a = self.setup_clearance([state, state])
            a.prepare_xy_clearance(10.)
            a.start_prepare.assert_called_once_with()
            a.wait_prepare_complete.assert_called_once_with()
            a._bottom_guard.reset_steppers.assert_not_called()

    def test_unstable_switch_or_motor_fault_blocks_xy(self):
        a = self.setup_clearance([(0, 0), (1, 0)])
        with self.assertRaisesRegex(RuntimeError, "Unstable"):
            a.prepare_xy_clearance(10.)
        a._bottom_guard.reset_steppers.assert_not_called()
        a._z_protection_active.return_value = True
        with self.assertRaisesRegex(RuntimeError, "Cannot verify"):
            a.prepare_xy_clearance(10.)
        a.start_prepare.assert_not_called()

    def test_guarded_drop_and_switch_hit_preserve_unhomed_z(self):
        for after in ((0,), (0, 0), (1,), (1, 1), (0, 1), (1, 0)):
            with self.subTest(after=after), mock.patch(
                    "extras.homing.HomingMove") as move:
                a = self.setup_clearance([(0,) * len(after)] * 2 + [after] * 2)
                move.return_value.triggered_endstops = (
                    ("bottom",) if any(after) else ())
                move.return_value.stepper_positions = [
                    mock.Mock(start_pos=7, halt_pos=1207) for _ in after]
                a.prepare_xy_clearance(12.)
                move.return_value.homing_move.assert_called_once_with(
                    [8., 9., 12., 11.], 10., probe_pos=True,
                    check_triggered=False)
                self.assertEqual(
                    a.start_prepare.called, any(after) and not all(after))
                self.assertEqual(
                    a.wait_prepare_complete.called, a.start_prepare.called)
                kin = a._toolhead.get_kinematics()
                kin.clear_homing_state.assert_called_with('z')
                a._toolhead.set_position.assert_called_with([8., 9., 45., 11.])

    def test_service_rechecks_switches_and_reuses_only_unmoved_z(self):
        for event in ("release", "position", "fault"):
            with self.subTest(event=event), mock.patch(
                    "extras.homing.HomingMove") as move:
                a = self.setup_clearance([(0, 0)] * 10)
                move.return_value.triggered_endstops = ()
                move.return_value.stepper_positions = [
                    mock.Mock(start_pos=0, halt_pos=3000) for _ in range(2)]
                a.prepare_xy_clearance(30.)
                a.prepare_xy_clearance(30., reuse=True)
                self.assertEqual(a._bottom_guard.read.call_count, 6)
                self.assertEqual(move.call_count, 1)
                if event == "release":
                    a._z_enable_changed(0., False)
                elif event == "position":
                    a._z_steppers()[1].get_mcu_position.return_value = 8
                else:
                    a._z_protection_active.return_value = True
                    with self.assertRaises(RuntimeError):
                        a.prepare_xy_clearance(30., reuse=True)
                    a._z_protection_active.return_value = False
                a.prepare_xy_clearance(30., reuse=True)
                self.assertEqual(move.call_count, 2)

    def test_short_travel_on_either_motor_prevents_xy(self):
        with mock.patch("extras.homing.HomingMove") as move:
            a = self.setup_clearance([(0, 0)] * 4)
            move.return_value.triggered_endstops = ()
            move.return_value.stepper_positions = [
                mock.Mock(start_pos=0, halt_pos=count) for count in (1000, 900)]
            with self.assertRaisesRegex(RuntimeError, "Incomplete Z"):
                a.prepare_xy_clearance(10.)

    def test_abort_or_lost_switch_does_not_grant_clearance(self):
        for error in (RuntimeError("cancelled"), None):
            with mock.patch("extras.homing.HomingMove") as move:
                a = self.setup_clearance([(0, 0)] * 4)
                move.return_value.homing_move.side_effect = error
                move.return_value.triggered_endstops = ("bottom",)
                with self.assertRaisesRegex(
                        RuntimeError, "cancelled|did not stay"):
                    a.prepare_xy_clearance(10.)
                kin = a._toolhead.get_kinematics()
                kin.clear_homing_state.assert_called_with('z')
                a.start_prepare.assert_not_called()

    def test_success_applies_only_prepared_reference(self):
        align = self.align
        align._z_align_status = {'flag': 1, 'deltaError1': 8}
        self.assertEqual(align._poll_mcu_z_align(100.), align.reactor.NEVER)
        self.assertEqual(align._state, 'prepared')
        self.assertEqual(align._prepared_zmax, 350.)
        self.assertEqual(align._target_z, 10.)
        self.assertEqual(align._last_retry_delta_mm, .04)

    def test_photoelectric_failure_retries_then_fails(self):
        align = self.align
        align._z_align_status = {'flag': 2, 'deltaError1': 0}
        align._poll_mcu_z_align(100.)
        self.assertEqual(align._state, 'mcu_start')
        align._poll_mcu_z_align(100.)
        self.assertEqual(align._state, 'error')
        align._request_homing_abort.assert_called_once()

    def test_timeout_stops_controller_and_aborts(self):
        align = self.align
        align._z_align_status = {}
        align._poll_mcu_z_align(131.)
        align._z_align_force_stop_cmd.send.assert_called_once_with([7])
        self.assertEqual(align._state, 'error')
        align._request_homing_abort.assert_called_once()

    def test_unknown_or_incomplete_status_never_prepares(self):
        for status in ({'flag': 3, 'deltaError1': 0}, {'flag': 1}):
            with self.subTest(status=status):
                self.align._state = 'mcu_wait'
                self.align._z_align_status = status
                self.align._poll_mcu_z_align(100.)
                self.assertEqual(self.align._state, 'error')

    def test_toggle_units_follow_step_mode(self):
        align = self.align
        align._main_mcu = mock.Mock()
        align._main_mcu.get_constant_float.return_value = 1000000.
        for mode in (1, 2):
            align._toggles_per_step = mode
            self.assertEqual(align._calc_distance_steps(10.), 1000 * mode)
            self.assertEqual(align._calc_speed_ticks(10.), 1000 // mode)


class ZHomingIntegrationTests(unittest.TestCase):
    def setUp(self):
        managed.HomingTests.setUp(self)
        self.align = mock.Mock()
        self.printer.objects['z_align'] = self.align
        self.align.needs_prep.return_value = True

    def test_cancelled_print_does_not_reuse_a_prepared_reference(self):
        fixture = ZAlignTests()
        fixture.setUp()
        a = fixture.setup_clearance([(1, 1), (1, 1)])
        self.printer.objects["z_align"] = a
        self.phoming._start_managed_homing_session("XYZ")
        a._state = "prepared"
        a._prepared_zmax = 350.
        result = self.phoming.request_homing_abort(
            "print cancelled", cancelled_print=True)
        self.assertFalse(result["cleanup_pending"])
        self.assertTrue(result["z_align_aborted"])
        self.assertEqual(a._state, "idle")
        self.assertFalse(a.bottom_prepared())
        a._z_protection_active.return_value = True
        with self.assertRaisesRegex(Exception, "Cannot verify bed"):
            a.prepare_xy_clearance(10.)
        a._bottom_guard.read.assert_not_called()
        a._z_protection_active.return_value = False
        a.prepare_xy_clearance(10.)
        self.assertEqual(a._bottom_guard.read.call_count, 2)

    def test_g28_prepares_and_rises_before_final_z_home(self):
        calls = []
        self.align.start_prepare.side_effect = lambda: calls.append('prepare')
        self.align.wait_prepare_complete.side_effect = lambda: calls.append(
            'wait')
        self.align.perform_blocking_rise.side_effect = lambda: calls.append(
            'rise')
        self.kin.home.side_effect = lambda state: calls.append(
            tuple(state.get_axes()))
        self.phoming.cmd_G28(self.gcmd)
        self.assertEqual(calls, ['prepare', (0, 1), 'wait', 'rise', (2,)])

    def test_failed_preparation_prevents_rise_and_final_home(self):
        self.align.wait_prepare_complete.side_effect = RuntimeError('switch')
        with self.assertRaisesRegex(RuntimeError, 'switch'):
            self.phoming.cmd_G28(self.gcmd)
        self.align.perform_blocking_rise.assert_not_called()
        self.assertEqual(self.kin.home.call_count, 1)
        self.align.abort_internal.assert_called_once()

    def test_known_z_keeps_upstream_rehoming_path(self):
        self.align.needs_prep.return_value = False
        self.phoming.cmd_G28(self.gcmd)
        self.align.start_prepare.assert_not_called()
        self.kin.home.assert_called_once()


class ZConfigTests(unittest.TestCase):
    def build(self, directory, single_z=False, **settings):
        printer = Printer()
        printer.config_error = RuntimeError
        printer.get_start_args = lambda: {
            'config_file': str(Path(directory) / 'printer.cfg')}
        parser = configparser.RawConfigParser()
        parser.read_dict({
            'z_align': {'endstop_pin_z': 'PA15'} if single_z else {},
            'printer': {'kinematics': 'corexy'},
            'motor_control': {'motor_axes': 'x, y' if single_z
                              else 'x, y, z, z1'},
            'stepper_z': {'step_pin': 'PA1', 'dir_pin': '!PA2'},
            'stepper_z1': {'step_pin': 'PA3', 'dir_pin': 'PA4'}})
        parser.read_dict({'z_align': settings})
        config = ConfigWrapper(printer, parser, {}, 'z_align')
        mcu = printer.objects['mcu']
        printer.objects['pins'] = PrinterPins()
        printer.objects['pins'].register_chip('mcu', mcu)
        mcu.create_oid.return_value = 7
        mcu.estimated_print_time.side_effect = lambda now: now
        mcu.setup_pin.side_effect = lambda _kind, _params: mock.Mock()
        axes = ('z',) if single_z else ('z', 'z1')
        steppers = [printer.steppers[axis] for axis in axes]
        for stepper in steppers:
            stepper.get_mcu.return_value = mcu
            stepper.get_step_dist.return_value = .01
            stepper.get_pulse_duration.return_value = (.000002, False)
        kin = printer.objects['toolhead'].get_kinematics()
        kin.get_steppers.return_value = steppers
        rail = mock.Mock()
        rail.get_steppers.return_value = steppers
        kin.rails = [None, None, rail]
        printer.objects['motor_control'] = mock.Mock(
            kinematic_axes=('x', 'y') if single_z else ('x', 'y', 'z', 'z1'))
        return z_align.ZAlign(config), printer

    def test_configured_rise_endpoint_and_legacy_distance(self):
        with tempfile.TemporaryDirectory() as directory:
            for height in (350, 300, 260):
                align, _ = self.build(directory, zmax=height, rise_end_z=12)
                self.assertEqual(align.rise_distance, height - 12)
            align, _ = self.build(directory, zmax=300, rise_distance=287)
            self.assertEqual(align.rise_distance, 287)
            with self.assertRaisesRegex(configparser.Error, 'only one'):
                self.build(directory, rise_distance=290, rise_end_z=10)

    def test_bottom_inputs_use_one_dispatch_and_configured_polarity(self):
        with tempfile.TemporaryDirectory() as directory:
            for inactive in (0, 1):
                align, printer = self.build(directory, zes_untrig=inactive)
                align._handle_connect()
                guard = align._bottom_guard
                self.assertEqual(len(guard.get_steppers()), 2)
                dispatch = guard.dispatch
                dispatch.start = mock.Mock()
                dispatch.stop = mock.Mock()
                dispatch.wait_end = mock.Mock()
                main = printer.objects["mcu"]
                main.is_fileoutput.return_value = False
                main.print_time_to_clock.side_effect = lambda t: int(t * 1e6)
                for pin in guard.inputs:
                    pin._home_cmd = mock.Mock()
                    pin._query_cmd = mock.Mock()
                    pin._query_cmd.send.return_value = {"pin_value": inactive}
                self.assertEqual(guard.read(1.), (0, 0))
                guard.inputs[1]._query_cmd.send.return_value = {
                    "pin_value": 1 - inactive}
                self.assertEqual(guard.read(1.), (0, 1))
                guard.home_start(1., .000015, 4, .0001)
                dispatch.start.assert_called_once_with(1.)
                for pin in guard.inputs:
                    args = pin._home_cmd.send.call_args.args[0]
                    self.assertEqual(
                        args[5:7], [1-inactive, dispatch.get_oid()])
                reasons = z_align.mcu.MCU_trsync
                dispatch.stop.return_value = reasons.REASON_ENDSTOP_HIT
                self.assertEqual(guard.home_wait(2.), 2.)
                for pin in guard.inputs:
                    self.assertEqual(pin._home_cmd.send.call_args.args[0][3], 0)
                dispatch.stop.return_value = reasons.REASON_PAST_END_TIME
                self.assertEqual(guard.home_wait(2.), 0.)
                dispatch.stop.return_value = reasons.REASON_COMMS_TIMEOUT
                with self.assertRaisesRegex(RuntimeError, "guard failed"):
                    guard.home_wait(2.)

    def test_pro_xy_clearance_reads_single_active_low_pin(self):
        with tempfile.TemporaryDirectory() as directory:
            a, printer = self.build(directory, single_z=True, zmax=300,
                                    rise_end_z=10, quick_speed=15,
                                    slow_speed=6.2)
            printer.steppers['z'].get_step_dist.return_value = 8 / (3200 * 3.2)
            a._handle_connect()
            guard = a._bottom_guard
            self.assertEqual(guard.get_steppers(), [printer.steppers['z']])
            pin, = guard.inputs
            self.assertEqual(pin._pin, 'PA15')
            printer.objects['mcu'].is_fileoutput.return_value = False
            printer.objects['homing'] = mock.Mock()
            toolhead = printer.objects['toolhead']
            toolhead.get_position.return_value = [150., 150., 0., 0.]
            kin = toolhead.get_kinematics()
            kin.get_status.return_value = {'homed_axes': ''}
            kin.max_z_velocity = 10.
            guard.reset_steppers = mock.Mock()
            a.start_prepare = mock.Mock()
            pin._query_cmd = mock.Mock()
            for levels in ((0, 0), (1, 1, 1, 1), (1, 1, 0, 0)):
                with self.subTest(levels=levels), mock.patch(
                        'extras.homing.HomingMove') as move:
                    pin._query_cmd.send.side_effect = [
                        {'pin_value': level} for level in levels]
                    move.return_value.triggered_endstops = (
                        ('bottom',) if levels[-1] == 0 else ())
                    move.return_value.stepper_positions = [
                        mock.Mock(start_pos=0, halt_pos=38400)]
                    a.prepare_xy_clearance(30.)
                    if levels[0] == 0:
                        move.assert_not_called()
                        guard.reset_steppers.assert_not_called()
                    else:
                        move.return_value.homing_move.assert_called_once_with(
                            [150., 150., 30., 0.], 10., probe_pos=True,
                            check_triggered=False)
                        kin.clear_homing_state.assert_called_with('z')
                    a.start_prepare.assert_not_called()
            motor = printer.objects['motor_control']
            motor.query_kinematic_protection_status.assert_not_called()

    def test_single_z_uses_one_bottom_switch_without_motor_controller_z(self):
        with tempfile.TemporaryDirectory() as directory:
            align, printer = self.build(directory, single_z=True)
            align._build_config()
            commands = [call.args[0] for call in
                        printer.objects['mcu'].add_config_cmd.call_args_list]
            self.assertEqual(len(commands), 2)
            self.assertIn('zes_pin=PA15', commands[1])
            align._handle_connect()
            printer.steppers['z'].get_last_dir_level.return_value = 1
            align._restore_z_stepper_pins()
            motor = printer.objects['motor_control']
            motor.pin_manager._schedule_sequence.assert_not_called()
            step_pin, _ = align._unmanaged_z_pins['step']
            dir_pin, _ = align._unmanaged_z_pins['dir']
            step_pin.set_digital.assert_called_once_with(100.05, 0)
            dir_pin.set_digital.assert_called_once_with(100.053, 0)
            self.assertFalse(align._z_protection_active())
            motor.query_kinematic_protection_status.assert_not_called()

    def test_upstream_subscription_and_reconnect_cleanup(self):
        with tempfile.TemporaryDirectory() as directory:
            align, printer = self.build(directory)
            align._build_config()
            self.assertEqual(
                printer.objects['mcu'].add_config_cmd.call_count, 3)
            align._handle_connect()
            mcu = printer.objects['mcu']
            mcu.register_serial_response.assert_called_with(
                align._handle_z_align_status,
                'z_align_status oid=%c flag=%i deltaError1=%i', 7)
            subscription = align._status_subscription
            align._handle_connect()
            subscription.unregister.assert_called_once()
            self.assertEqual(align._read_toggles_per_step(), 2)
            self.assertIsNone(align._tilt_bias)

    def test_first_learned_zero_bias_is_saved(self):
        with tempfile.TemporaryDirectory() as directory:
            align, printer = self.build(directory)
            configfile = printer.objects['configfile'] = mock.Mock()
            configfile.get_status.return_value = {
                'save_config_pending_items': {}}
            align._save_tilt_bias(0.)
            configfile.set.assert_called_once_with(
                'z_align', 'tilt_bias', '0.000000')

    def test_learned_bias_saves_only_when_changed_without_restart(self):
        with tempfile.TemporaryDirectory() as directory:
            align, printer = self.build(directory)
            configfile = printer.objects['configfile'] = mock.Mock()
            configfile.get_status.return_value = {
                'save_config_pending_items': {}}
            align._save_tilt_bias(.125)
            configfile.set.assert_called_once_with(
                'z_align', 'tilt_bias', '0.125000')
            align.gcode.run_script_from_command.assert_called_once_with(
                'SAVE_CONFIG RESTART=0')
            self.assertEqual(align._tilt_bias, .125)
            align._save_tilt_bias(.1250001)
            self.assertEqual(configfile.set.call_count, 1)

    def test_learned_bias_does_not_save_other_pending_calibration(self):
        with tempfile.TemporaryDirectory() as directory:
            align, printer = self.build(directory)
            configfile = printer.objects['configfile'] = mock.Mock()
            configfile.get_status.return_value = {
                'save_config_pending_items': {'probe': {'z_offset': '1.2'}}}
            align._save_tilt_bias(.125)
            configfile.set.assert_called_once_with(
                'z_align', 'tilt_bias', '0.125000')
            align.gcode.run_script_from_command.assert_not_called()
            self.assertEqual(align._tilt_bias, .125)

    def test_return_to_saved_bias_replaces_staged_bias(self):
        with tempfile.TemporaryDirectory() as directory:
            align, printer = self.build(directory)
            configfile = printer.objects['configfile'] = mock.Mock()
            configfile.get_status.side_effect = [
                {'save_config_pending_items': {
                    'probe': {'z_offset': '1.2'}}},
                {'save_config_pending_items': {
                    'probe': {'z_offset': '1.2'},
                    'z_align': {'tilt_bias': '0.125000'}}},
            ]
            align._save_tilt_bias(.125)
            align._save_tilt_bias(0.)
            self.assertEqual(configfile.set.call_args_list, [
                mock.call('z_align', 'tilt_bias', '0.125000'),
                mock.call('z_align', 'tilt_bias', '0.000000'),
            ])
            align.gcode.run_script_from_command.assert_not_called()
            self.assertEqual(align._tilt_bias, 0.)

    def test_new_bias_after_external_save_is_persisted(self):
        with tempfile.TemporaryDirectory() as directory:
            align, printer = self.build(directory)
            configfile = printer.objects['configfile'] = mock.Mock()
            configfile.get_status.side_effect = [
                {'save_config_pending_items': {
                    'probe': {'z_offset': '1.2'}}},
                # The operator saved the staged bias without a restart.
                {'save_config_pending_items': {}},
            ]
            align._save_tilt_bias(.125)
            align._save_tilt_bias(0.)
            self.assertEqual(configfile.set.call_args_list, [
                mock.call('z_align', 'tilt_bias', '0.125000'),
                mock.call('z_align', 'tilt_bias', '0.000000'),
            ])
            align.gcode.run_script_from_command.assert_called_once_with(
                'SAVE_CONFIG RESTART=0')

    def test_direct_alignment_compensates_each_motor_direction(self):
        with tempfile.TemporaryDirectory() as directory:
            align, printer = self.build(directory)
            align._build_config()
            commands = [call.args[0] for call in
                        printer.objects['mcu'].add_config_cmd.call_args_list]
            self.assertIn('zd_up=0', commands[1])
            self.assertIn('zd_up=1', commands[2])

    def test_restored_pin_levels_only_touch_z_motors(self):
        with tempfile.TemporaryDirectory() as directory:
            align, printer = self.build(directory)
            align._handle_connect()
            printer.steppers['z1'].get_last_dir_level.return_value = 1
            align._restore_z_stepper_pins()
            manager = printer.objects['motor_control'].pin_manager
            manager._schedule_sequence.assert_called_once_with([
                ('motor_z_step', 0), ('motor_z_dir', 0),
                ('motor_z1_step', 0), ('motor_z1_dir', 1)])

    def test_enable_deadline_precedes_immediate_mcu_motion(self):
        with tempfile.TemporaryDirectory() as directory:
            align, printer = self.build(directory)
            align._handle_connect()
            align._toolhead.get_last_move_time.return_value = 100.25
            enable = printer.objects['stepper_enable']
            enable.set_motors_enable.side_effect = None
            enable.set_motors_enable.return_value = True
            self.assertEqual(align._enable_z_align_steppers(), 100.25)
            self.assertEqual(enable.set_motors_enable.call_args_list,
                             [mock.call(['stepper_z'], True),
                              mock.call(['stepper_z1'], True)])

    def test_unmatched_step_distance_rejects_connection(self):
        with tempfile.TemporaryDirectory() as directory:
            align, printer = self.build(directory)
            printer.steppers['z1'].get_step_dist.return_value = .02
            with self.assertRaisesRegex(RuntimeError, 'equal step distance'):
                align._handle_connect()


class ZRiseTests(unittest.TestCase):
    def setUp(self):
        ZAlignTests.setUp(self)
        align = self.align
        align._toolhead = toolhead = mock.Mock()
        toolhead.get_position.return_value = [100., 100., 0., 0.]
        kin = toolhead.get_kinematics()
        rail = mock.Mock()
        rail.get_range.return_value = (0., 352.)
        kin.rails = [None, None, rail]
        kin.max_z_velocity = 20.
        kin.max_z_accel = 50.
        align._is_toolhead_z_homed = lambda: False
        align._ensure_ready = mock.Mock()
        align._homing_session_aborted = lambda: False
        align._z_protection_active = lambda: False
        align._consume_startup_rise_prime = lambda: False
        align._get_z_home_endstops = lambda cleanup: []
        align._record_bottom_anchor = mock.Mock()
        align._apply_tilt_bias = lambda: False
        align._state = 'prepared'
        align._prepared_zmax = 350.
        align.endstop_pin_status = [1, 1]
        align._target_z = 10.
        align.rise_speed = 50.
        align.rise_slow_start_z = 25.
        align.rise_slow_speed = 10.
        align.blow_bed = False
        align.blow_bed_start_z = 60.
        align.temp_rise_max_z_accel = 200.
        align._tilt_bias = 0.
        align._z_tilt = None

    def test_reuse_bottom_until_z_motor_release(self):
        align = self.align
        align._last_retry_delta_steps = 0
        align._last_retry_delta_mm = 0.
        align.printer.objects['homing'] = mock.Mock()
        align.printer.objects['motor_control'].is_ready = True
        align._enable_z_align_steppers = mock.Mock(return_value=12.)
        align._timer = object()
        self.assertFalse(align.start_prepare())
        self.assertEqual(align.wait_prepare_complete()['prepared_zmax'], 350.)
        align._enable_z_align_steppers.assert_not_called()
        align._z_enable_changed(0., False)
        self.assertTrue(align.start_prepare())
        align._enable_z_align_steppers.assert_called_once_with()

    def test_bottom_alignment_invalidates_previously_verified_tilt(self):
        align = self.align
        align._state = 'idle'
        align._z_tilt = mock.Mock()
        align._timer = object()
        align._enable_z_align_steppers = mock.Mock(return_value=12.)
        align.printer.objects['homing'] = mock.Mock(
            has_active_homing_session=mock.Mock(return_value=True))
        align.printer.objects['motor_control'].is_ready = True

        self.assertTrue(align.start_prepare())

        align._z_tilt.z_status.reset.assert_called_once_with()
        self.assertEqual(align._state, 'mcu_start')

    def test_monitored_rise_restores_limits(self):
        move = mock.Mock(triggered_endstops=())
        with mock.patch('extras.homing.HomingMove', return_value=move):
            self.assertTrue(self.align.perform_blocking_rise())
        self.assertEqual(move.homing_move.call_args_list, [
            mock.call([100., 100., 25., 0.], 50., probe_pos=True,
                      triggered=True, check_triggered=False),
            mock.call([100., 100., 10., 0.], 10., probe_pos=True,
                      triggered=True, check_triggered=False),
        ])
        kin = self.align._toolhead.get_kinematics()
        self.assertEqual((kin.max_z_velocity, kin.max_z_accel), (20., 50.))

    def test_monitored_rise_makes_saved_bias_available_for_prints(self):
        align = self.align
        del align._apply_tilt_bias
        status = z_tilt.ZAdjustStatus(align.printer)
        align._z_tilt = mock.Mock(z_status=status)
        align.settle_drop_speed = 10.
        move = mock.Mock(triggered_endstops=())
        for bias in (None, 0., .125):
            with self.subTest(bias=bias):
                align._state = 'prepared'
                status.reset()
                align._tilt_bias = bias
                with mock.patch('extras.homing.HomingMove', return_value=move):
                    self.assertTrue(align.perform_blocking_rise())
                self.assertEqual(status.applied, bias is not None)
        align._z_tilt.z_helper.adjust_steppers.assert_called_once_with(
            [0., .125], 10.)

    def simulate_rise(self, move, abort=False):
        toolhead = self.align._toolhead
        queue = toolhead.motion_queuing
        queue.check_drip_timing.return_value = 10.
        ffi, lib = z_align.chelper.get_ffi()
        trapq = ffi.gc(lib.trapq_alloc(), lib.trapq_free)
        toolhead.get_trapq.return_value = trapq

        def run(target, speed, **kwargs):
            if queue.unregister_flush_callback.called:
                return
            callback, = queue.register_flush_callback.call_args.args
            # Accelerate for one second to 20 mm/s, then brake symmetrically.
            cruise = (350. - target[2]) / 20. - 1.
            lib.trapq_append(trapq, 10., 1., cruise, 1., 100., 100., 350.,
                             0., 0., -1., 0., 20., 20.)
            callback(24.949, 24.95)
            fan = self.align.printer.objects['fan_generic auxiliary_fan'].fan
            fan.set_speed.assert_not_called()
            if abort:
                move.triggered_endstops = ('z',)
                return
            callback(25.019, 25.02)
            callback(11.999 + cruise, 12. + cruise)
        move.homing_move.side_effect = run

    def test_abort_before_blow_height_never_queues_fan(self):
        align = self.align
        align.blow_bed = True
        side = align.printer.objects['fan_generic auxiliary_fan'] = mock.Mock()
        move = mock.Mock(triggered_endstops=())
        self.simulate_rise(move, abort=True)
        with mock.patch('extras.homing.HomingMove', return_value=move):
            with self.assertRaisesRegex(RuntimeError, 'Z prep safety stop'):
                align.perform_blocking_rise()
        side.fan.set_speed.assert_not_called()
        side.fan.set_speed_from_command.assert_not_called()
        queue = align._toolhead.motion_queuing
        queue.unregister_flush_callback.assert_called_once_with(
            *queue.register_flush_callback.call_args.args)

    def test_monitored_rise_blows_side_fan_and_slows_near_bed(self):
        align = self.align
        align.blow_bed = True
        side = align.printer.objects['fan_generic auxiliary_fan'] = mock.Mock()
        side.fan.max_power = .5
        side.fan.get_status.return_value = {'speed': .35}
        move = mock.Mock(triggered_endstops=())
        self.simulate_rise(move)

        align.rise_slow_start_z = None

        def center():
            side.fan.set_speed.assert_called_once_with(1., 25.)
            self.assertEqual(move.homing_move.call_args.args[0][2], 30.)
            align._toolhead.get_position.return_value = [175., 175., 30., 0.]

        with mock.patch('extras.homing.HomingMove', return_value=move):
            self.assertTrue(align.perform_blocking_rise(
                travel_at=(30., center)))
        self.assertEqual(move.homing_move.call_args_list, [
            mock.call([100., 100., 30., 0.], 50., probe_pos=True,
                      triggered=True, check_triggered=False),
            mock.call([175., 175., 10., 0.], 10., probe_pos=True,
                      triggered=True, check_triggered=False),
        ])
        self.assertEqual(side.fan.set_speed_from_command.call_args_list,
                         [mock.call(.7)])

    def test_center_at_blow_height_keeps_remaining_moves_vertical(self):
        align = self.align
        align.blow_bed = False
        align.blow_bed_start_z = 65.
        move = mock.Mock(triggered_endstops=())

        def center():
            self.assertEqual(move.homing_move.call_count, 1)
            self.assertEqual(move.homing_move.call_args.args[0][2], 65.)
            align._toolhead.get_position.return_value = [175., 175., 65., 0.]

        with mock.patch('extras.homing.HomingMove', return_value=move):
            align.perform_blocking_rise(travel_at=(65., center))
        targets = [c.args[0][:3] for c in move.homing_move.call_args_list]
        self.assertEqual(targets,
                         [[100., 100., 65.], [175., 175., 25.],
                          [175., 175., 10.]])

    def test_travel_failure_stops_rise_and_restores_fan(self):
        align = self.align
        align.blow_bed = True
        side = align.printer.objects['fan_generic auxiliary_fan'] = mock.Mock()
        side.fan.max_power = 1.
        side.fan.get_status.return_value = {'speed': .2}
        move = mock.Mock(triggered_endstops=())
        self.simulate_rise(move)

        def blocked():
            side.fan.set_speed.assert_called_once_with(1., 25.5)
            raise RuntimeError("travel blocked")

        with mock.patch('extras.homing.HomingMove', return_value=move):
            with self.assertRaisesRegex(RuntimeError, 'travel blocked'):
                align.perform_blocking_rise(travel_at=(60., blocked))
        move.homing_move.assert_called_once()
        side.fan.set_speed_from_command.assert_called_with(.2)
        kin = align._toolhead.get_kinematics()
        kin.clear_homing_state.assert_called_with('z')

    def test_side_fan_is_restored_when_rise_aborts(self):
        align = self.align
        align.blow_bed = True
        side = align.printer.objects['fan_generic auxiliary_fan'] = mock.Mock()
        side.fan.max_power = 1.
        side.fan.get_status.return_value = {'speed': .2}
        move = mock.Mock(triggered_endstops=())
        self.simulate_rise(move)
        count = [0]
        def abort_after_first_stage():
            count[0] += 1
            return count[0] > 2
        align._homing_session_aborted = abort_after_first_stage
        align._get_homing_abort_reason = lambda: 'debris detected'
        with mock.patch('extras.homing.HomingMove', return_value=move):
            with self.assertRaisesRegex(RuntimeError, 'debris detected'):
                align.perform_blocking_rise()
        self.assertEqual(side.fan.set_speed_from_command.call_args_list,
                         [mock.call(.2)])

    def test_safety_trigger_invalidates_z_and_restores_limits(self):
        move = mock.Mock(triggered_endstops=('probe',))
        with mock.patch('extras.homing.HomingMove', return_value=move):
            with self.assertRaisesRegex(RuntimeError, 'safety stop'):
                self.align.perform_blocking_rise()
        kin = self.align._toolhead.get_kinematics()
        kin.clear_homing_state.assert_called_with('z')
        self.assertEqual((kin.max_z_velocity, kin.max_z_accel), (20., 50.))

    def test_failed_rise_retry_requires_fresh_mcu_bottom_alignment(self):
        for failure in ('debris', 'safety trigger'):
            with self.subTest(failure=failure):
                self.setUp()
                align = self.align
                align._bottom_anchor = [123, 456]
                align._logical_z_applied = True
                align.printer.objects['homing'] = mock.Mock()
                align.printer.objects['motor_control'].is_ready = True
                align._enable_z_align_steppers = mock.Mock(return_value=12.)
                align._timer = object()
                align._main_mcu = mock.Mock()
                align._main_mcu.get_constant_float.return_value = 120000000.
                align.fast_drop_speed = 30.
                align.settle_drop_speed = 10.
                align.mcu_rising_dist = 5.
                align.safe_dist = 40.
                align.mcu_filter_count = 10
                align.timeout = 45.
                align._z_align_query_cmd = mock.Mock()
                align._restore_z_stepper_pins = mock.Mock()
                move = mock.Mock(triggered_endstops=())

                def run(*args, **kwargs):
                    if failure == 'debris':
                        # The managed homing abort arrives during drip motion.
                        align.abort_internal('debris')
                        raise RuntimeError('debris')
                    move.triggered_endstops = ('stepper_z',)

                move.homing_move.side_effect = run
                with mock.patch('extras.homing.HomingMove', return_value=move):
                    with self.assertRaisesRegex(
                            RuntimeError, 'debris|safety stop'):
                        align.perform_blocking_rise()
                # The managed session performs abort cleanup for a real trip.
                align.abort_internal('safety stop')
                kin = align._toolhead.get_kinematics()
                kin.clear_homing_state.assert_called_with('z')
                self.assertIsNone(align._bottom_anchor)
                self.assertIsNone(align._prepared_zmax)
                self.assertIsNone(align._target_z)
                self.assertFalse(align._logical_z_applied)
                self.assertFalse(align.bottom_prepared())
                self.assertTrue(align.start_prepare())
                self.assertEqual(align._state, 'mcu_start')
                align._start_mcu_z_align_attempt()
                align._z_align_query_cmd.send.assert_called_once()
                command, = align._z_align_query_cmd.send.call_args.args
                self.assertEqual(command[:2], [align._oidz, 1])
                self.assertFalse(align.bottom_prepared())
                align._z_align_status = {'flag': 1, 'deltaError1': 0}
                align._poll_mcu_z_align(100.)
                self.assertTrue(align.bottom_prepared())
                reference = align.wait_prepare_complete()
                self.assertEqual(reference['prepared_zmax'], 350.)
                self.assertFalse(reference['z_known'])
                self.assertIsNone(align._bottom_anchor)

    def test_native_rise_monitor_keeps_measured_halt_not_destination(self):
        # Use HomingMove, not a mocked return value: the previous ordinary
        # homing path rewrote a safety-triggered bed rise to its destination.
        from extras.homing import HomingMove
        for sides in (1, 2):
            for triggered in (False, True):
                with self.subTest(sides=sides, triggered=triggered):
                    self.setUp()
                    align = self.align
                    toolhead = align._toolhead
                    kin = toolhead.get_kinematics()
                    start = [100., 100., 350., 0.]
                    target = [100., 100., 30., 0.]
                    halt_z = 240. if triggered else 30.
                    toolhead.get_position.return_value = start
                    toolhead.get_last_move_time.return_value = 20.
                    steppers = []
                    for index in range(sides):
                        stepper = mock.Mock()
                        stepper.get_name.return_value = 'z%d' % index
                        stepper.get_mcu_position.side_effect = [
                            0, int((halt_z - start[2]) / .01), 0]
                        stepper.get_past_mcu_position.return_value = int(
                            (halt_z - start[2]) / .01)
                        stepper.get_commanded_position.return_value = start[2]
                        stepper.mcu_to_commanded_position.return_value = (
                            start[2])
                        stepper.get_step_dist.return_value = .01
                        stepper.calc_position_from_coord.side_effect = (
                            lambda pos: pos[2])
                        steppers.append(stepper)
                    kin.get_steppers.return_value = steppers
                    kin.calc_position.side_effect = (
                        lambda pos: [None, None, min(pos.values())])
                    toolhead.set_position.side_effect = (
                        lambda pos: setattr(toolhead.get_position,
                                            'return_value', list(pos)))
                    align.printer.send_event = mock.Mock()
                    align.printer.objects['homing'] = mock.Mock()
                    endstop = mock.Mock()
                    endstop.get_steppers.return_value = steppers
                    endstop.home_start.return_value = managed.Completion()
                    endstop.home_wait.return_value = 19. if triggered else 0.
                    move = HomingMove(align.printer, [(endstop, 'stepper_z')],
                                      toolhead)
                    if triggered:
                        with self.assertLogs(level='WARNING') as logged:
                            align._rise_move(move, start[2], target, 20.,
                                             True, None)
                        self.assertIn('halt=240.000', '\n'.join(logged.output))
                    else:
                        align._rise_move(move, start[2], target, 20.,
                                         True, None)
                    self.assertEqual(toolhead.get_position()[2], halt_z)
                    self.assertEqual(move.triggered_endstops,
                                     ('stepper_z',) if triggered else ())

    def test_invalid_rise_target_does_not_move(self):
        with mock.patch('extras.homing.HomingMove') as move:
            for target in (-1., 353., float('nan')):
                with self.assertRaisesRegex(RuntimeError, 'Invalid targeted'):
                    self.align.perform_blocking_rise(target_z=target)
            move.assert_not_called()

    def test_known_rise_from_blow_height_starts_fan_with_first_segment(self):
        align = self.align
        align._is_toolhead_z_homed = lambda: True
        toolhead = align._toolhead
        toolhead.get_position.return_value = [100., 370., 60., 0.]
        align.blow_bed = True
        side = align.printer.objects['fan_generic auxiliary_fan'] = mock.Mock()
        side.fan.max_power = 1.
        side.fan.get_status.return_value = {'speed': .3}
        queue = toolhead.motion_queuing
        queue.check_drip_timing.return_value = 10.
        ffi, lib = z_align.chelper.get_ffi()
        trapq = ffi.gc(lib.trapq_alloc(), lib.trapq_free)
        toolhead.get_trapq.return_value = trapq
        lib.trapq_append(trapq, 10., 1., .5, 1., 100., 370., 60.,
                         0., 0., -1., 0., 20., 20.)
        move = mock.Mock(triggered_endstops=())

        def run(target, speed, **kwargs):
            side.fan.set_speed_from_command.assert_not_called()
            if target[2] == 30.:
                callback, = queue.register_flush_callback.call_args.args
                callback(9.999, 10.)
            side.fan.set_speed.assert_called_once_with(1., 10.)

        def center():
            side.fan.set_speed_from_command.assert_not_called()
            self.assertEqual(move.homing_move.call_count, 1)
            toolhead.get_position.return_value = [175., 175., 30., 0.]

        move.homing_move.side_effect = run
        with mock.patch('extras.homing.HomingMove', return_value=move):
            align.perform_known_z_rise(30., center_head=center)
        self.assertEqual(move.homing_move.call_args_list, [
            mock.call([100., 370., 30., 0.], 50., probe_pos=True,
                      triggered=True, check_triggered=False),
            mock.call([175., 175., 10., 0.], 10., probe_pos=True,
                      triggered=True, check_triggered=False)])
        side.fan.set_speed_from_command.assert_called_once_with(.3)

    def test_known_rise_center_abort_restores_fan_without_approach(self):
        align = self.align
        align._is_toolhead_z_homed = lambda: True
        align._toolhead.get_position.return_value = [100., 370., 350., 0.]
        align.blow_bed = True
        side = align.printer.objects['fan_generic auxiliary_fan'] = mock.Mock()
        side.fan.max_power = 1.
        side.fan.get_status.return_value = {'speed': .2}
        move = mock.Mock(triggered_endstops=())
        self.simulate_rise(move)

        def center():
            side.fan.set_speed.assert_called_once_with(1., 25.)
            side.fan.set_speed_from_command.assert_not_called()
            align._z_protection_active = lambda: True

        with mock.patch('extras.homing.HomingMove', return_value=move):
            with self.assertRaisesRegex(RuntimeError, 'aborted during homing'):
                align.perform_known_z_rise(30., center_head=center)
        move.homing_move.assert_called_once()
        side.fan.set_speed_from_command.assert_called_once_with(.2)

    def test_known_z_rise_preserves_reference_and_limits(self):
        align = self.align
        align._is_toolhead_z_homed = lambda: True
        align._toolhead.get_position.return_value = [100., 370., 150., 0.]
        align._apply_tilt_bias = mock.Mock()
        move = mock.Mock(triggered_endstops=())
        ready = mock.Mock()
        with mock.patch('extras.homing.HomingMove', return_value=move):
            self.assertTrue(align.perform_known_z_rise(30., ready))
        ready.assert_called_once_with()
        move.homing_move.assert_called_once_with(
            [100., 370., 30., 0.], 50., probe_pos=True, triggered=True,
            check_triggered=False)
        align._toolhead.set_position.assert_not_called()
        align._record_bottom_anchor.assert_not_called()
        align._apply_tilt_bias.assert_not_called()
        kin = align._toolhead.get_kinematics()
        self.assertEqual((kin.max_z_velocity, kin.max_z_accel), (20., 50.))

    def test_pad_rise_monitors_contact_without_running_blow_off(self):
        align = self.align
        align._is_toolhead_z_homed = lambda: True
        align._toolhead.get_position.return_value = [198., 354., 175., 0.]
        align._rise_fan = mock.Mock()
        move = mock.Mock(triggered_endstops=("probe",))
        with mock.patch("extras.homing.HomingMove", return_value=move):
            with self.assertRaisesRegex(RuntimeError, "endstop triggered"):
                align.perform_known_z_rise(30., blow_off=False)
        align._rise_fan.assert_not_called()
        align._toolhead.get_kinematics().clear_homing_state.assert_called_with(
            "z")

    def test_known_z_rise_rejects_invalid_or_downward_target(self):
        align = self.align
        align._is_toolhead_z_homed = lambda: True
        align._toolhead.get_position.return_value[2] = 150.
        with mock.patch('extras.homing.HomingMove') as move:
            for target in (-1., 150., 160., float('nan')):
                with self.subTest(target=target):
                    with self.assertRaisesRegex(RuntimeError, 'Invalid known'):
                        align.perform_known_z_rise(target)
            move.assert_not_called()

    def test_known_z_rise_safety_trigger_invalidates_reference(self):
        align = self.align
        align._is_toolhead_z_homed = lambda: True
        align._toolhead.get_position.return_value[2] = 150.
        move = mock.Mock(triggered_endstops=('z_safety',))
        with mock.patch('extras.homing.HomingMove', return_value=move):
            with self.assertRaisesRegex(RuntimeError, 'endstop triggered'):
                align.perform_known_z_rise(30.)
        kin = align._toolhead.get_kinematics()
        kin.clear_homing_state.assert_called_with('z')

    def test_known_z_rise_rechecks_interlock_after_monitor_setup(self):
        align = self.align
        align._is_toolhead_z_homed = lambda: True
        align._toolhead.get_position.return_value[2] = 150.
        order = []
        align._get_z_home_endstops = lambda cleanup: order.append('armed') or []

        def blocked():
            self.assertEqual(order, ['armed'])
            raise RuntimeError('debris before movement')

        with mock.patch('extras.homing.HomingMove') as move:
            with self.assertRaisesRegex(RuntimeError, 'debris before'):
                align.perform_known_z_rise(30., blocked)
            move.assert_not_called()

    def test_known_z_rise_refuses_unknown_z_and_protection_fault(self):
        align = self.align
        with mock.patch('extras.homing.HomingMove') as move:
            with self.assertRaisesRegex(RuntimeError, 'requires known Z'):
                align.perform_known_z_rise(30.)
            align._is_toolhead_z_homed = lambda: True
            align._toolhead.get_position.return_value[2] = 150.
            align._z_protection_active = lambda: True
            with self.assertRaisesRegex(RuntimeError, 'Z protection'):
                align.perform_known_z_rise(30.)
            move.assert_not_called()

    def test_known_z_rise_abort_invalidates_reference(self):
        align = self.align
        align._is_toolhead_z_homed = lambda: True
        align._toolhead.get_position.return_value[2] = 150.
        move = mock.Mock(triggered_endstops=())
        move.homing_move.side_effect = RuntimeError('homing cancelled')
        with mock.patch('extras.homing.HomingMove', return_value=move):
            with self.assertRaisesRegex(RuntimeError, 'homing cancelled'):
                align.perform_known_z_rise(30.)
        kin = align._toolhead.get_kinematics()
        kin.clear_homing_state.assert_called_with('z')

    def test_known_z_rise_detects_abort_after_move_returns(self):
        align = self.align
        align._is_toolhead_z_homed = lambda: True
        align._toolhead.get_position.return_value[2] = 150.
        move = mock.Mock(triggered_endstops=())

        def aborted(*args, **kwargs):
            align._homing_session_aborted = lambda: True

        move.homing_move.side_effect = aborted
        with mock.patch('extras.homing.HomingMove', return_value=move):
            with self.assertRaisesRegex(RuntimeError, 'Bed rise aborted'):
                align.perform_known_z_rise(30.)
        kin = align._toolhead.get_kinematics()
        kin.clear_homing_state.assert_called_with('z')

    def test_known_z_rise_rejects_invalid_speed(self):
        align = self.align
        align._is_toolhead_z_homed = lambda: True
        align._toolhead.get_position.return_value[2] = 150.
        with mock.patch('extras.homing.HomingMove') as move:
            for speed in (0., -1., float('nan'), float('inf')):
                with self.subTest(speed=speed):
                    align.rise_speed = speed
                    with self.assertRaisesRegex(RuntimeError, 'target/speed'):
                        align.perform_known_z_rise(30.)
            move.assert_not_called()


class VirtualProbeMonitoringTests(unittest.TestCase):
    def test_virtual_probe_uses_physical_monitor_and_cleans_up(self):
        printer = Printer()
        align = z_align.ZAlign.__new__(z_align.ZAlign)
        align.printer = printer
        align.gcode = printer.gcode
        align._toolhead = printer.objects['toolhead']
        rail = mock.Mock()
        virtual = probe.HomingViaProbeHelper.__new__(probe.HomingViaProbeHelper)
        rail.get_endstops.return_value = [(virtual, 'z')]
        align._toolhead.get_kinematics().rails = [None, None, rail]
        pprobe = probe.PrinterProbe.__new__(probe.PrinterProbe)
        pprobe.mcu_probe = mock.Mock()
        printer.objects['probe'] = pprobe
        hardware_session = pprobe.mcu_probe.start_probe_session.return_value
        with ExitStack() as cleanup:
            endstops = align._get_z_home_endstops(cleanup)
            self.assertEqual(endstops,
                             [(pprobe.mcu_probe.mcu_endstop, 'probe')])
            pprobe.mcu_probe._probe_prepare.assert_called_once()
            pprobe.mcu_probe._probe_finish.assert_not_called()
        pprobe.mcu_probe._probe_finish.assert_called_once()
        hardware_session.end_probe_session.assert_called_once()

    def test_independent_safety_endstop_preserves_primary_probe(self):
        align = z_align.ZAlign.__new__(z_align.ZAlign)
        align._safety_endstop = mock.Mock()
        with ExitStack() as cleanup:
            self.assertEqual(align._get_z_home_endstops(cleanup),
                             [(align._safety_endstop, 'z_safety')])
        align._check_monitor_support()

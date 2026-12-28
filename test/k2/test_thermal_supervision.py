# K2 fan and chamber-power supervision regressions.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import configparser
from pathlib import Path
import sys
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
from configfile import ConfigWrapper
from extras import fan_feedback, ptc_power_limiter
from extras import chamber_heater_circulation_fan as circulation
from extras import temperature_fan_manual_floor as manual_floor
from extras import temperature_fan
from test_managed_homing import EventPrinter
from test_motor_control import prepare_fault_pause


def config_for(printer, name, options=None):
    parser = configparser.RawConfigParser()
    parser.read_dict({name: options or {}})
    return ConfigWrapper(printer, parser, {}, name)


class FanFeedbackTests(unittest.TestCase):
    def setUp(self):
        self.printer = printer = EventPrinter()
        printer.config_error = RuntimeError
        printer.objects['print_stats'] = mock.Mock()
        printer.objects['webhooks'] = mock.Mock()
        self.heater = printer.objects['heater_generic chamber_heater'] = (
            mock.Mock())
        self.fan = printer.objects['heater_fan chamber_heater_fan'] = (
            mock.Mock())
        self.fan.get_status.return_value = {'speed': 1., 'rpm': 0.}
        self.options = {
            'fan_objects': 'heater_fan chamber_heater_fan',
            'fan_names': 'chamber', 'pause_fans': '', 'warn_fans': '',
            'confirm_seconds': '20'}
        self.feedback = fan_feedback.FanFeedback(config_for(
            printer, 'fan_feedback', self.options))
        self.feedback._handle_ready()

    def test_confirmed_stall_disables_heater_without_macro(self):
        feedback = self.feedback
        feedback._poll(100.)
        feedback._poll(119.)
        self.assertIsNone(self.printer.shutdown)
        self.assertEqual(feedback._poll(120.), self.printer.reactor.NEVER)
        self.heater.set_temp.assert_called_once_with(0.)
        self.assertIn('stalled', self.printer.shutdown)
        self.printer.gcode.run_script_from_command.assert_not_called()

    def test_recovery_resets_confirmation_time(self):
        feedback = self.feedback
        feedback._poll(100.)
        self.fan.get_status.return_value['rpm'] = 1000.
        feedback._poll(119.)
        self.fan.get_status.return_value['rpm'] = 0.
        feedback._poll(120.)
        feedback._poll(139.)
        self.assertIsNone(self.printer.shutdown)
        feedback._poll(140.)
        self.assertIsNotNone(self.printer.shutdown)

    def test_missing_feedback_cannot_bypass_protection(self):
        self.fan.get_status.side_effect = RuntimeError('tach unavailable')
        self.feedback._poll(100.)
        self.feedback._poll(120.)
        self.assertIsNotNone(self.printer.shutdown)

    def test_disabled_fan_does_not_accumulate_stall(self):
        self.fan.get_status.return_value['speed'] = 0.
        self.feedback._poll(100.)
        self.feedback._poll(1000.)
        self.assertIsNone(self.printer.shutdown)

    def test_heatbreak_tach_zero_at_partial_power_is_not_a_stall(self):
        self.options.update({
            'fan_objects': 'heater_fan heatbreak_fan',
            'fan_names': 'heatbreak fan',
            'shutdown_fans': '',
            'pause_fans': 'heater_fan heatbreak_fan'})
        fan = self.printer.objects['heater_fan heatbreak_fan'] = mock.Mock()
        fan.get_status.return_value = {'speed': .6, 'rpm': 0.}
        feedback = fan_feedback.FanFeedback(config_for(
            self.printer, 'fan_feedback', self.options))
        feedback._handle_ready()

        feedback._poll(100.)
        feedback._poll(200.)
        self.assertEqual(feedback._stall_ticks['heater_fan heatbreak_fan'], 0.)
        self.printer.gcode.respond_raw.assert_not_called()

        fan.get_status.return_value['speed'] = 1.
        feedback._poll(201.)
        feedback._poll(220.)
        self.printer.gcode.respond_raw.assert_not_called()
        feedback._poll(221.)
        self.printer.gcode.respond_raw.assert_called_once()

    def test_other_fan_still_protected_at_partial_power(self):
        self.fan.get_status.return_value['speed'] = .6
        self.feedback._poll(100.)
        self.assertEqual(self.feedback._poll(120.),
                         self.printer.reactor.NEVER)
        self.assertIsNotNone(self.printer.shutdown)

    def test_idle_warning_does_not_delay_pause_when_print_starts(self):
        feedback = self.feedback
        feedback.shutdown_fans.clear()
        feedback.pause_fans.add('heater_fan chamber_heater_fan')
        stats = self.printer.objects['print_stats']
        stats.get_status.return_value = {'state': 'standby'}
        feedback.pause_resume.pause_command_sent = False
        feedback._poll(100.)
        feedback._poll(120.)
        feedback.pause_resume.request_fault_pause.assert_not_called()
        stats.get_status.return_value['state'] = 'printing'
        feedback._poll(121.)
        feedback.pause_resume.request_fault_pause.assert_called_once()

    def test_fault_pause_does_not_outlive_print(self):
        for transition in ("same_print", "cancel", "replacement"):
            with self.subTest(transition=transition):
                self.setUp()
                feedback = self.feedback
                feedback.shutdown_fans.clear()
                feedback.pause_fans.add('heater_fan chamber_heater_fan')
                pause, stats = prepare_fault_pause(self.printer)
                feedback.pause_resume = pause
                feedback.print_stats = stats
                feedback._poll(100.)
                feedback._poll(120.)
                pause.v_sd.do_pause.assert_called_once()
                callback, = self.printer.reactor.callbacks
                if transition != "same_print":
                    stats.state = "cancelled"
                    stats.print_start_time = None
                    pause.cmd_CANCEL_PRINT(mock.Mock())
                    if transition == "replacement":
                        stats.state = "printing"
                        stats.print_start_time = 200.
                callback(0.)
                self.assertEqual(pause.is_paused, transition == "same_print")
                self.assertEqual(pause.pause_command_sent,
                                 transition == "same_print")
                self.assertIsNone(self.printer.shutdown)

    def test_overlapping_policies_are_rejected(self):
        self.options['pause_fans'] = 'heater_fan chamber_heater_fan'
        with self.assertRaisesRegex(configparser.Error, 'must not overlap'):
            fan_feedback.FanFeedback(config_for(
                self.printer, 'fan_feedback', self.options))


class PowerLimiterTests(unittest.TestCase):
    def setUp(self):
        self.printer = printer = EventPrinter()
        self.bed = printer.objects['heater_bed'] = mock.Mock()
        self.chamber = printer.objects['heater_generic chamber_heater'] = (
            mock.Mock())
        printer.invoke_async_shutdown = printer.invoke_shutdown
        self.output = self.chamber.set_pwm
        self.limiter = ptc_power_limiter.PTCPowerLimiter(config_for(
            printer, 'ptc_power_limiter'))
        self.limiter._handle_ready()

    def test_chamber_output_respects_available_budget(self):
        self.bed.get_status.return_value = {'power': .8}
        self.chamber.set_pwm(101., 1.)
        value = self.output.call_args.args[1]
        self.assertAlmostEqual(.8 + value * .35, 1.)
        self.assertAlmostEqual(value, .2 / .35)

    def test_unverified_bed_power_stops_chamber(self):
        for power in (None, float('nan'), -1., 2.):
            self.bed.get_status.return_value = {'power': power}
            self.chamber.set_pwm(101., 1.)
            self.output.assert_called_with(101., 0.)
            self.assertIsNotNone(self.printer.shutdown)

    def test_small_remaining_budget_is_not_applied(self):
        self.bed.get_status.return_value = {'power': .99}
        self.chamber.set_pwm(101., 1.)
        self.output.assert_called_with(101., 0.)


class CirculationTests(unittest.TestCase):
    def test_preheat_printing_and_heater_off_use_upstream_fan_api(self):
        printer = EventPrinter()
        stats = printer.objects['print_stats'] = mock.Mock()
        heater = mock.Mock()
        printer.objects['heaters'] = mock.Mock()
        printer.objects['heaters'].lookup_heater.return_value = heater
        physical_fan = mock.Mock()
        physical_fan.get_mcu().estimated_print_time.side_effect = lambda t: t
        with mock.patch.object(
                circulation.fan, 'Fan', return_value=physical_fan):
            controller = circulation.ChamberHeaterCirculationFan(config_for(
                printer, 'chamber_heater_circulation_fan chamber'))
        controller._handle_ready()
        heater.get_status.return_value = {'power': .5}
        stats.get_status.return_value = {
            'state': 'printing', 'print_duration': 0}
        controller._callback(100.)
        physical_fan.set_speed.assert_called_with(1., 100.1)
        stats.get_status.return_value['print_duration'] = 1.
        controller._callback(101.)
        physical_fan.set_speed.assert_called_with(.3, 100.1)
        heater.get_status.return_value['power'] = 0.
        controller._callback(102.)
        physical_fan.set_speed.assert_called_with(0., 100.1)


class ManualFloorTests(unittest.TestCase):
    def setUp(self):
        self.printer = printer = EventPrinter()
        self.fan = fan = mock.Mock()
        fan.control = temperature_fan.ControlBangBang(
            fan, config_for(printer, 'temperature_fan chamber_fan'))
        fan.get_max_speed.return_value = 1.
        fan.min_speed = .1
        fan.target_temp = 35.
        fan.next_speed_time = 0.
        fan.speed_delay = .1
        fan.last_speed_value = 0.
        fan.get_temp.return_value = (38., 35.)
        fan.fan.get_mcu().estimated_print_time.side_effect = lambda t: t
        printer.objects['temperature_fan chamber_fan'] = fan
        self.floor = manual_floor.TemperatureFanManualFloor(config_for(
            printer, 'temperature_fan_manual_floor chamber_fan',
            {'manual_fan': 'chamber_exhaust_fan'}))
        self.floor._handle_ready()

    def test_native_command_uses_canonical_chamber_fan(self):
        calls = self.printer.gcode.register_mux_command.call_args_list
        command = next(c.args[3] for c in calls if c.args[:3] ==
                       ('SET_TEMPERATURE_FAN_MANUAL_SPEED',
                        'TEMPERATURE_FAN', 'chamber_fan'))
        gcmd = mock.Mock()
        gcmd.get_float.return_value = .4
        command(gcmd)
        self.assertEqual(self.floor.manual_speed, .4)
        self.assertEqual(self.printer.objects[
            'fan_generic chamber_exhaust_fan'].get_status(100.),
            {'speed': .4})

    def test_dashboard_slider_sets_manual_floor(self):
        alias = self.printer.objects['fan_generic chamber_exhaust_fan']
        self.assertEqual(alias.get_status(100.), {'speed': 0.})
        calls = self.printer.gcode.register_mux_command.call_args_list
        command = next(c.args[3] for c in calls if c.args[:3] ==
                       ('SET_FAN_SPEED', 'FAN', 'chamber_exhaust_fan'))
        gcmd = mock.Mock()
        gcmd.get_float.return_value = .25
        command(gcmd)
        self.assertEqual(alias.get_status(100.), {'speed': .25})
        self.fan.set_tf_speed(100., 1.)
        self.assertEqual(self.floor.last_effective_speed, 1.)

    def test_manual_floor_does_not_reduce_automatic_cooling(self):
        self.floor.manual_speed = .3
        self.fan.set_tf_speed(100., 1.)
        self.assertEqual(self.floor.last_effective_speed, 1.)
        self.fan.fan.set_speed.assert_called_with(1., 100.1)

    def test_manual_cooling_runs_with_automatic_request_off(self):
        self.floor.manual_speed = .5
        self.fan.set_tf_speed(100., 0.)
        self.assertEqual(self.floor.last_effective_speed, .5)
        self.fan.fan.set_speed.assert_called_with(.5, 100.1)

    def test_nan_manual_command_is_rejected(self):
        command = mock.Mock()
        command.get_float.return_value = float('nan')
        command.error = RuntimeError
        with self.assertRaisesRegex(RuntimeError, 'finite'):
            self.floor.cmd_SET_TEMPERATURE_FAN_MANUAL_SPEED(command)
        self.assertEqual(self.floor.manual_speed, 0.)

    def test_non_watermark_controller_is_rejected(self):
        self.fan.control = temperature_fan.ControlPID.__new__(
            temperature_fan.ControlPID)
        self.printer.config_error = RuntimeError
        with self.assertRaisesRegex(RuntimeError, 'watermark'):
            self.floor._handle_ready()

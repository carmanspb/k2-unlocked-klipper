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
from pins import PrinterPins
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


class DualCirculationTests(unittest.TestCase):
    def setUp(self):
        self.printer = printer = EventPrinter()
        printer.config_error = RuntimeError
        printer.objects['print_stats'] = mock.Mock()
        printer.objects['heaters'] = mock.Mock()
        printer.objects['webhooks'] = mock.Mock()
        printer.objects['motion_queuing'] = mock.Mock()
        self.heater = printer.objects['heater_generic chamber_heater'] = (
            mock.Mock())
        self.mcu = mcu = printer.objects['mcu']
        mcu.create_oid.side_effect = iter(range(1, 10))
        mcu.get_query_slot.return_value = 0
        mcu.seconds_to_clock.side_effect = lambda seconds: int(seconds * 1e6)
        mcu.clock32_to_clock64.side_effect = lambda ticks: ticks
        mcu.clock_to_print_time.side_effect = lambda ticks: ticks / 1e6
        mcu.setup_pin.side_effect = (
            lambda *args: mock.Mock(get_mcu=lambda: mcu))
        self.pins = printer.objects['pins'] = PrinterPins()
        self.pins.register_chip('mcu', mcu)
        self.options = {
            'pin': '!PB14', 'enable_pin': 'PB2',
            'tachometer_pins': 'PC6, PC2', 'tachometer_ppr': '2',
            'tachometer_poll_interval': '0.0005', 'kick_start_time': '0'}
        self.counts = [0, 0]

    def configure(self):
        self.controller = circulation.ChamberHeaterCirculationFan(config_for(
            self.printer, 'chamber_heater_circulation_fan chamber_heater_fan',
            self.options))
        for call in self.mcu.register_config_callback.call_args_list:
            call.args[0]()
        self.responses = {
            call.args[2]: call.args[0]
            for call in self.mcu.register_serial_response.call_args_list}
        self.feedback = fan_feedback.FanFeedback(config_for(
            self.printer, 'fan_feedback', {
                'fan_objects': 'heater_fan chamber_heater_fan',
                'fan_names': 'chamber', 'pause_fans': '', 'warn_fans': '',
                'confirm_seconds': '20'}))
        self.feedback._handle_ready()

    def report(self, eventtime, increments):
        self.printer.reactor.now = eventtime
        for index, increment in enumerate(increments):
            if increment is None:
                continue
            self.counts[index] = (self.counts[index] + increment) & 0xffffffff
            self.responses[index + 1]({
                'next_clock': round(eventtime * 1e6) + 500,
                'count': self.counts[index],
                'count_clock': round((eventtime - .1) * 1e6)
                if increment else round((eventtime - 1.1) * 1e6)})

    def status(self):
        return self.controller.get_status(self.printer.reactor.now)

    def test_two_native_counter_oids_and_one_pwm_enable_pair(self):
        self.configure()
        commands = self.mcu.add_config_cmd.call_args_list
        self.assertEqual([call.args[0] for call in commands], [
            'config_counter oid=1 pin=PC6 pull_up=0',
            'query_counter oid=1 clock=0 poll_ticks=500 sample_ticks=1000000',
            'config_counter oid=2 pin=PC2 pull_up=0',
            'query_counter oid=2 clock=0 poll_ticks=500 sample_ticks=1000000'])
        self.assertEqual(set(self.responses), {1, 2})
        self.assertEqual([(call.args[0], call.args[1]['pin'])
                          for call in self.mcu.setup_pin.call_args_list],
                         [('pwm', 'PB14'), ('digital_out', 'PB2')])
        self.report(100., (0, 0))
        self.assertEqual(self.status()['rpm'], 0.)
        self.report(101., (80, 100))
        self.report(102., (80, 100))
        self.assertAlmostEqual(self.status()['rpm'], 1200.)
        self.assertEqual(self.status()['rpm_by_pin'],
                         {'PC6': 1200., 'PC2': 1500.})

    def test_either_channel_stall_at_partial_and_full_power(self):
        for increments in ((80, 0), (0, 80)):
            for duty in (.3, 1.):
                with self.subTest(increments=increments, duty=duty):
                    self.setUp()
                    self.configure()
                    self.controller.fan._apply_speed(100., duty)
                    self.report(100., (0, 0))
                    for t in range(101, 121):
                        self.report(float(t), increments)
                        self.feedback._poll(float(t))
                        self.assertIsNone(self.printer.shutdown)
                        self.assertEqual(self.status()['rpm'], 0.)
                    self.report(121., increments)
                    self.assertEqual(self.feedback._poll(121.),
                                     self.printer.reactor.NEVER)
                    self.heater.set_temp.assert_called_once_with(0.)
                    self.assertIn('stalled', self.printer.shutdown)

    def test_missing_channel_expires_and_needs_two_new_samples(self):
        self.configure()
        self.report(100., (0, 0))
        self.report(101., (80, 80))
        self.report(102., (80, 80))
        self.assertGreater(self.status()['rpm'], 0.)
        self.report(103., (80, None))
        self.report(104., (80, None))
        self.assertGreater(self.status()['rpm'], 0.)
        self.report(105., (80, None))
        self.assertEqual(self.status()['rpm'], 0.)
        self.report(106., (80, 80))
        self.assertEqual(self.status()['rpm'], 0.)
        self.report(107., (80, 80))
        self.assertGreater(self.status()['rpm'], 0.)

    def test_missing_channel_triggers_existing_protection(self):
        self.configure()
        self.controller.fan._apply_speed(100., .3)
        self.report(100., (0, 0))
        self.report(101., (80, 80))
        self.report(102., (80, 80))
        for t in range(103, 125):
            self.report(float(t), (80, None))
            self.feedback._poll(float(t))
            self.assertIsNone(self.printer.shutdown)
        self.report(125., (80, None))
        self.assertEqual(self.feedback._poll(125.),
                         self.printer.reactor.NEVER)
        self.heater.set_temp.assert_called_once_with(0.)

    def test_off_and_recovery_reset_stall_confirmation(self):
        self.configure()
        self.controller.fan._apply_speed(100., .3)
        self.report(100., (0, 0))
        for t in range(101, 120):
            self.report(float(t), (80, 0))
            self.feedback._poll(float(t))
        self.controller.fan._apply_speed(120., 0.)
        self.feedback._poll(120.)
        self.feedback._poll(200.)
        self.assertIsNone(self.printer.shutdown)
        self.controller.fan._apply_speed(201., 1.)
        self.report(201., (80, 0))
        self.feedback._poll(201.)
        self.report(202., (80, 80))
        self.feedback._poll(202.)
        self.assertEqual(self.feedback._stall_ticks[
            'heater_fan chamber_heater_fan'], 0.)
        self.report(203., (80, 0))
        self.feedback._poll(203.)
        self.feedback._poll(222.)
        self.assertIsNone(self.printer.shutdown)

    def test_rollover_duplicate_and_invalid_samples(self):
        self.configure()
        self.counts = [0xfffffff0, 0xfffffff0]
        self.report(100., (0, 0))
        self.report(101., (80, 80))
        self.report(102., (80, 80))
        self.assertAlmostEqual(self.status()['rpm'], 1200.)
        second = self.controller.required_tachometers['PC2']
        second._sample(102., 0, 101.9)
        self.assertEqual(self.status()['rpm'], 0.)
        self.report(103., (80, 80))
        self.assertGreater(self.status()['rpm'], 0.)
        second._sample(float('nan'), 0, 103.)
        self.assertEqual(self.status()['rpm'], 0.)

    def test_single_tachometer_preserves_native_plus_status(self):
        self.options.pop('tachometer_pins')
        self.options['tachometer_pin'] = 'PC6'
        self.configure()
        self.assertEqual(set(self.responses), {1})
        self.report(100., (0, None))
        self.report(101., (80, None))
        self.assertGreater(self.status()['rpm'], 0.)
        self.assertNotIn('rpm_by_pin', self.status())

    def test_sample_profiles_register_model_specific_tachometers(self):
        root = Path(__file__).resolve().parents[2] / 'config/k2'
        for model, expected in (('plus', ('PC6',)),
                                ('pro', ('PC6', 'PC2'))):
            with self.subTest(model=model):
                self.setUp()
                profile = configparser.RawConfigParser(
                    strict=False, inline_comment_prefixes=('#',))
                profile.read(root / ('k2-%s.cfg' % model))
                self.options = dict(profile[
                    'chamber_heater_circulation_fan chamber_heater_fan'])
                self.configure()
                commands = [call.args[0] for call in
                            self.mcu.add_config_cmd.call_args_list
                            if call.args[0].startswith('config_counter ')]
                self.assertEqual(commands, [
                    'config_counter oid=%d pin=%s pull_up=0' % (oid, pin)
                    for oid, pin in enumerate(expected, 1)])
                self.assertEqual(
                    [(call.args[0], call.args[1]['pin'])
                     for call in self.mcu.setup_pin.call_args_list],
                    [('pwm', 'PB14'), ('digital_out', 'PB2')])

    def test_ambiguous_empty_or_duplicate_lists_rejected(self):
        for value in ('', 'PC6', 'PC6,', 'PC6, PC6'):
            with self.subTest(value=value):
                self.setUp()
                self.options['tachometer_pins'] = value
                with self.assertRaises(configparser.Error):
                    self.configure()
        self.setUp()
        self.options['tachometer_pin'] = 'PC6'
        with self.assertRaisesRegex(configparser.Error, 'not both'):
            self.configure()
        self.setUp()
        self.options['tachometer_pins'] = 'PC6, mcu:PC6'
        with self.assertRaisesRegex(Exception, 'used multiple times'):
            self.configure()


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
